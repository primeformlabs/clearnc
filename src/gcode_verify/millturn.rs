//! Multi-Tasking Mill-Turn G-Code Verifier.

use std::collections::{BTreeMap, HashMap};

use serde_json::json;

use crate::diagnostics::Severity;
use crate::expander::{EvalVal, ExpandedProgram};
use crate::motion::{MotionPlan, Move, SetupMotion};
use crate::simulate::{simulate_program_with_resolution, SimResolution};
use crate::units::Dimension;
use crate::CompiledGcode;

use super::lexer::{has_g_code, parse_word_map_5x};
use super::{
    build_pocket_map, eval_machine_range, fmt_modal, parse_setup_key, q_val, validate_mill_arc,
    GcodeProgramSummary, GcodeVerificationReport, GcodeVerifyIssue, ARC_RAD_TOL_MM, POS_TOL_MM,
};

pub fn verify_millturn_gcode(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    resolution: SimResolution,
) -> GcodeVerificationReport {
    let pocket_map = build_pocket_map(plan, tooling_map);
    let pocket_to_tool: HashMap<usize, String> = pocket_map.iter().map(|(k, &v)| (v, k.clone())).collect();
    let b_lim = eval_machine_range(prog, "b_limits", (-30.0, 210.0));
    let c_lim = eval_machine_range(prog, "c_limits", (-360.0, 360.0));
    let stock_dia = q_val(prog.stock.get("dia").or_else(|| prog.stock.get("od")), &[Dimension::Length, Dimension::Diameter])
        .unwrap_or(50.0);

    let nc_map: BTreeMap<String, String> = match gcode {
        CompiledGcode::Setups(m) => m.clone(),
        CompiledGcode::Single(s) => {
            let mut m = BTreeMap::new();
            m.insert("setup_1".into(), s.clone());
            m
        }
    };

    let mut issues: Vec<GcodeVerifyIssue> = Vec::new();
    let mut programs: Vec<GcodeProgramSummary> = Vec::new();
    let mut replayed_setups: Vec<SetupMotion> = Vec::new();
    let mut total_replayed_moves = 0usize;
    let mut global_max_dev = 0.0f64;

    for (prog_key, nc_text) in &nc_map {
        let setup_idx = parse_setup_key(prog_key).unwrap_or(1);
        let setup_plan = plan.setups.iter().find(|s| s.index == setup_idx);
        let exp_setup = prog.setups.get(setup_idx.saturating_sub(1));
        let retract_z = exp_setup
            .and_then(|s| s.safety.get("retract_z"))
            .and_then(EvalVal::as_qty)
            .map(|q| q.value)
            .unwrap_or(30.0);

        let mut modal_errors = 0usize;
        let mut eq_errors = 0usize;
        let mut sim_moves: Vec<Move> = Vec::new();
        let mut replayed_endpoints: Vec<(usize, String, [f64; 3])> = Vec::new();

        let mut in_mill_mode = false;
        let mut cur_spindle = "main".to_string();
        let mut g50_set = false;
        let mut g96_active = false;
        let mut twp_active = false;
        let mut twp_origin = [0.0f64; 3];
        let mut twp_basis = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
        let mut cur_b = 90.0f64;
        let mut cur_c = 0.0f64;
        let mut cur_axis = [1.0, 0.0, 0.0];
        let mut motion_mode = 0i32;
        let mut active_tool: Option<String> = None;
        let mut cur_local = [0.0, 0.0, retract_z];
        let mut cur_dia = stock_dia + 80.0;
        let mut cur_z = 50.0;
        let mut cur_feed = 0.2;
        let mut sync_active = false;
        let mut in_transfer_block = false;
        let mut saw_m30 = false;
        let mut pending_g74_r: Option<f64> = None;

        let to_global = |twp_on: bool,
                         orig: [f64; 3],
                         basis: ([f64; 3], [f64; 3], [f64; 3]),
                         pt: [f64; 3]|
         -> [f64; 3] {
            if twp_on {
                let (u, v, w) = basis;
                [
                    orig[0] + pt[0] * u[0] + pt[1] * v[0] + pt[2] * w[0],
                    orig[1] + pt[0] * u[1] + pt[1] * v[1] + pt[2] * w[1],
                    orig[2] + pt[0] * u[2] + pt[1] * v[2] + pt[2] * w[2],
                ]
            } else {
                pt
            }
        };

        let raw_lines: Vec<&str> = nc_text.lines().collect();
        for (i_ln, raw_line) in raw_lines.iter().enumerate() {
            let ln = i_ln + 1;
            let trim = raw_line.trim();
            if trim.is_empty() || trim == "%" || trim.starts_with('(') || trim.starts_with(';') || trim.starts_with('O') {
                continue;
            }
            let (codes, words) = parse_word_map_5x(trim);

            if has_g_code(&codes, "G28") {
                cur_local[2] = retract_z;
                continue;
            }
            if has_g_code(&codes, "G80") {
                motion_mode = 0;
            }
            if has_g_code(&codes, "G55") {
                cur_spindle = "sub".into();
                in_transfer_block = false;
                continue;
            }
            if has_g_code(&codes, "G54") {
                continue;
            }

            // Mazak mode switches
            if has_g_code(&codes, "M202") {
                if twp_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_twp_uncancelled".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Switched to turning mode (M202) while tilted work plane G68.2 is still active (missing G69).".into(),
                        hint: Some("Cancel tilted work plane with G69 before M202.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                in_mill_mode = false;
                sim_moves.push(Move {
                    kind: "mode_turn".into(),
                    meta: json!({ "spindle": cur_spindle, "mt_mode": "turn" }),
                    source_line: ln,
                    setup_title: prog_key.clone(),
                    step_index: 1,
                    step_title: prog_key.clone(),
                    ..Default::default()
                });
                continue;
            }
            if has_g_code(&codes, "M200") {
                in_mill_mode = true;
                sim_moves.push(Move {
                    kind: "mode_mill".into(),
                    meta: json!({ "spindle": cur_spindle, "mt_mode": "mill" }),
                    source_line: ln,
                    setup_title: prog_key.clone(),
                    step_index: 1,
                    step_title: prog_key.clone(),
                    ..Default::default()
                });
                continue;
            }

            // Live milling spindle interlock
            if has_g_code(&codes, "M203") {
                if !in_mill_mode {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_mill_in_turn_mode".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Live milling spindle M203 commanded while machine is in turning mode (M202).".into(),
                        hint: Some("Switch to Mazak milling mode (M200) before starting the live milling spindle.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                continue;
            }

            // Spindle sync & sub-spindle transfer
            if has_g_code(&codes, "M511") {
                sync_active = true;
                in_transfer_block = true;
                continue;
            }
            if has_g_code(&codes, "M510") {
                sync_active = false;
                continue;
            }
            if has_g_code(&codes, "M306") {
                if !sync_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_transfer_without_sync".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Sub-spindle chuck clamp (M306) commanded without prior spindle phase sync (M511).".into(),
                        hint: Some("Emit M511 before gripping the rotating part with M306.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                continue;
            }

            // G50 / G96 / G97 checks
            if has_g_code(&codes, "G50") {
                if words.get(&'S').is_some_and(|&v| v > 0.0) {
                    g50_set = true;
                }
                continue;
            }
            if has_g_code(&codes, "G96") {
                g96_active = true;
                if !g50_set {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_g96_without_g50".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Constant surface speed G96 activated without prior G50 S<max_rpm> spindle clamp!".into(),
                        hint: Some("Emit G50 S<max_rpm> before G96.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                continue;
            }
            if has_g_code(&codes, "G97") {
                g96_active = false;
                continue;
            }

            // Tool change (M06 in mill mode, or Txxxx in turn mode)
            if has_g_code(&codes, "M06") {
                if twp_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_twp_uncancelled".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Tool change M06 commanded while tilted work plane G68.2 is still active.".into(),
                        hint: Some("Emit G69 before M06.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if let Some(&t_num) = words.get(&'T') {
                    let pk = t_num.round() as usize;
                    active_tool = Some(pocket_to_tool.get(&pk).cloned().unwrap_or_else(|| format!("T{pk:02}")));
                    sim_moves.push(Move {
                        kind: "tool_change".into(),
                        tool_name: active_tool.clone(),
                        source_line: ln,
                        setup_title: prog_key.clone(),
                        step_index: 1,
                        step_title: prog_key.clone(),
                        ..Default::default()
                    });
                }
                continue;
            }
            if !in_mill_mode && words.contains_key(&'T') && !has_g_code(&codes, "M06") {
                let t_raw = words[&'T'].round() as usize;
                let st = if t_raw >= 100 { t_raw / 100 } else { t_raw };
                active_tool = Some(pocket_to_tool.get(&st).cloned().unwrap_or_else(|| format!("T{st:02}")));
                sim_moves.push(Move {
                    kind: "tool_change".into(),
                    tool_name: active_tool.clone(),
                    source_line: ln,
                    setup_title: prog_key.clone(),
                    step_index: 1,
                    step_title: prog_key.clone(),
                    ..Default::default()
                });
                continue;
            }

            // M30 end checks
            if has_g_code(&codes, "M30") {
                saw_m30 = true;
                if twp_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_twp_uncancelled".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Program ended (M30) with tilted work plane G68.2 still active (missing G69).".into(),
                        hint: Some("Emit G69 before M30.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                continue;
            }

            // G68.2 / G69 tilted working plane
            if has_g_code(&codes, "G68.2") {
                if !in_mill_mode {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_mill_in_turn_mode".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Tilted work plane G68.2 activated while in turning mode (M202).".into(),
                        hint: Some("Emit M200 (mill mode) before G68.2.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                let ox = *words.get(&'X').unwrap_or(&0.0);
                let oy = *words.get(&'Y').unwrap_or(&0.0);
                let oz = *words.get(&'Z').unwrap_or(&0.0);
                // I J K are Z-X-Z Euler angles; recover the head's B tilt and C rotation.
                let (a_deg, b_deg, c_deg) = crate::compiler_mill5::abc_from_euler_zxz(
                    *words.get(&'I').unwrap_or(&0.0),
                    *words.get(&'J').unwrap_or(&0.0),
                    *words.get(&'K').unwrap_or(&0.0),
                );
                if a_deg.abs() > 0.01 {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC03".into(),
                        severity: Severity::Error,
                        rule: "gcode_rotary_limit".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: format!("INTEGREX G68.2 plane needs an A rotation of {a_deg:.2}deg, which a B/C head cannot make."),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if b_deg < b_lim.0 - 0.01 || b_deg > b_lim.1 + 0.01 {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC03".into(),
                        severity: Severity::Error,
                        rule: "gcode_rotary_limit".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: format!("INTEGREX B-axis angle B={b_deg:.2}deg exceeds b_limits ({:.1}..{:.1}deg).", b_lim.0, b_lim.1),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if c_deg < c_lim.0 - 0.01 || c_deg > c_lim.1 + 0.01 {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC03".into(),
                        severity: Severity::Error,
                        rule: "gcode_rotary_limit".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: format!("INTEGREX C-axis angle C={c_deg:.2}deg exceeds c_limits ({:.1}..{:.1}deg).", c_lim.0, c_lim.1),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                twp_active = true;
                twp_origin = [ox, oy, oz];
                twp_basis = crate::compiler_millturn::integrex_work_plane_basis(b_deg, c_deg);
                cur_b = b_deg;
                cur_c = c_deg;
                cur_axis = twp_basis.2;
                cur_local = [0.0, 0.0, retract_z];
                sim_moves.push(Move {
                    kind: "work_plane_on".into(),
                    x: Some(ox),
                    y: Some(oy),
                    z: Some(oz),
                    b: Some(b_deg),
                    c: Some(c_deg),
                    tx: Some(cur_axis[0]),
                    ty: Some(cur_axis[1]),
                    tz: Some(cur_axis[2]),
                    meta: json!({
                        "origin": [ox, oy, oz],
                        "tilt_b_deg": b_deg,
                        "rotate_c_deg": c_deg,
                        "axis": cur_axis,
                        "mt_mode": "mill",
                    }),
                    source_line: ln,
                    setup_title: prog_key.clone(),
                    step_index: 1,
                    step_title: prog_key.clone(),
                    ..Default::default()
                });
                continue;
            }
            if has_g_code(&codes, "G69") {
                twp_active = false;
                twp_origin = [0.0, 0.0, 0.0];
                twp_basis = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
                cur_b = 0.0;
                cur_c = 0.0;
                cur_axis = [0.0, 0.0, 1.0];
                sim_moves.push(Move {
                    kind: "work_plane_off".into(),
                    source_line: ln,
                    setup_title: prog_key.clone(),
                    step_index: 1,
                    step_title: prog_key.clone(),
                    ..Default::default()
                });
                continue;
            }
            if has_g_code(&codes, "G53.1") || has_g_code(&codes, "G49") {
                continue;
            }

            // Threading G92
            if has_g_code(&codes, "G92") {
                if g96_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_thread_in_g96".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Threading pass G92 executed in G96 CSS mode instead of G97 constant RPM!".into(),
                        hint: Some("Switch to G97 fixed RPM before threading.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                let pass_dia = *words.get(&'X').unwrap_or(&cur_dia);
                let z_end = *words.get(&'Z').unwrap_or(&cur_z);
                let pitch = *words.get(&'F').unwrap_or(&1.5);
                sim_moves.push(Move {
                    kind: "cycle_thread".into(),
                    dia: Some(pass_dia),
                    x: Some(pass_dia * 0.5),
                    y: Some(0.0),
                    z: Some(z_end),
                    feed: Some(pitch),
                    tool_name: active_tool.clone(),
                    op_kind: "thread".into(),
                    meta: json!({
                        "mt_turn": true,
                        "mt_mode": "turn",
                        "spindle": cur_spindle,
                        "z_start_mm": cur_z,
                        "z_end_mm": z_end,
                        "major_dia_mm": pass_dia + 0.65 * pitch,
                        "pitch_mm": pitch,
                    }),
                    source_line: ln,
                    setup_title: prog_key.clone(),
                    step_index: 1,
                    step_title: prog_key.clone(),
                    ..Default::default()
                });
                continue;
            }

            // Lathe peck drill G74
            if has_g_code(&codes, "G74") {
                if !words.contains_key(&'Z') && words.contains_key(&'R') {
                    pending_g74_r = words.get(&'R').copied();
                    continue;
                }
                let z_end = *words.get(&'Z').unwrap_or(&cur_z);
                let _r = pending_g74_r.take().unwrap_or(2.0);
                sim_moves.push(Move {
                    kind: "cycle_peck".into(),
                    dia: Some(0.0),
                    x: Some(0.0),
                    y: Some(0.0),
                    z: Some(z_end),
                    feed: words.get(&'F').copied().or(Some(cur_feed)),
                    tool_name: active_tool.clone(),
                    op_kind: "drill".into(),
                    meta: json!({
                        "mt_turn": true,
                        "mt_mode": "turn",
                        "spindle": cur_spindle,
                        "depth_mm": (z_end - cur_z).abs(),
                    }),
                    source_line: ln,
                    setup_title: prog_key.clone(),
                    step_index: 1,
                    step_title: prog_key.clone(),
                    ..Default::default()
                });
                continue;
            }

            // Update motion mode & feed
            if has_g_code(&codes, "G00") { motion_mode = 0; }
            else if has_g_code(&codes, "G01") { motion_mode = 1; }
            else if has_g_code(&codes, "G02") { motion_mode = 2; }
            else if has_g_code(&codes, "G03") { motion_mode = 3; }
            else if has_g_code(&codes, "G81") { motion_mode = 81; }
            else if has_g_code(&codes, "G83") { motion_mode = 83; }
            else if has_g_code(&codes, "G84") { motion_mode = 84; }

            if let Some(&f) = words.get(&'F') {
                cur_feed = f;
            }

            // Sub-spindle W-axis positioning
            if words.contains_key(&'W') && !words.contains_key(&'X') && !words.contains_key(&'Z') {
                continue;
            }

            let has_xyz = words.contains_key(&'X') || words.contains_key(&'Y') || words.contains_key(&'Z');
            let has_ij = words.contains_key(&'I') || words.contains_key(&'J');
            if !has_xyz && !has_ij {
                continue;
            }

            // Skip pure G43 H.. Z.. tool length pickup
            if has_g_code(&codes, "G43") {
                let nx = *words.get(&'X').unwrap_or(&cur_local[0]);
                let ny = *words.get(&'Y').unwrap_or(&cur_local[1]);
                let nz = *words.get(&'Z').unwrap_or(&cur_local[2]);
                cur_local = [nx, ny, nz];
                continue;
            }

            if in_mill_mode {
                let nx = *words.get(&'X').unwrap_or(&cur_local[0]);
                let ny = *words.get(&'Y').unwrap_or(&cur_local[1]);
                let nz = *words.get(&'Z').unwrap_or(&cur_local[2]);
                let g = to_global(twp_active, twp_origin, twp_basis, [nx, ny, nz]);
                let kind = match motion_mode {
                    0 => "rapid",
                    1 => "linear",
                    2 => "arc_cw",
                    3 => "arc_ccw",
                    81 => "cycle_drill",
                    83 => "cycle_peck",
                    84 => "cycle_tap",
                    _ => "linear",
                };
                let mut post_lz = nz;
                let mut meta = serde_json::Map::new();
                meta.insert("mt_mode".into(), json!("mill"));
                meta.insert("spindle".into(), json!(cur_spindle));
                if matches!(motion_mode, 81 | 83 | 84) {
                    let r_pl = *words.get(&'R').unwrap_or(&2.0);
                    let entry = to_global(twp_active, twp_origin, twp_basis, [nx, ny, r_pl]);
                    meta.insert("r_plane_mm".into(), json!(r_pl));
                    meta.insert("entry_xyz".into(), json!(entry));
                    meta.insert("r_plane_pt".into(), json!(entry));
                    meta.insert("depth_mm".into(), json!((r_pl - nz).abs()));
                    if let Some(&q) = words.get(&'Q') { meta.insert("peck_mm".into(), json!(q)); }
                    post_lz = r_pl;
                } else if matches!(motion_mode, 2 | 3) {
                    let before = issues.len();
                    validate_mill_arc(
                        ln,
                        prog_key,
                        setup_idx,
                        cur_local[0],
                        cur_local[1],
                        nx,
                        ny,
                        words.get(&'I').copied(),
                        words.get(&'J').copied(),
                        words.get(&'R').copied(),
                        &mut issues,
                    );
                    if issues.len() > before {
                        modal_errors += issues.len() - before;
                    }
                    let ii = *words.get(&'I').unwrap_or(&0.0);
                    let jj = *words.get(&'J').unwrap_or(&0.0);
                    let gc = to_global(twp_active, twp_origin, twp_basis, [cur_local[0] + ii, cur_local[1] + jj, nz]);
                    meta.insert("arc_center".into(), json!(gc));
                    meta.insert("plane_u".into(), json!(twp_basis.0));
                    meta.insert("plane_v".into(), json!(twp_basis.1));
                    meta.insert("plane_w".into(), json!(twp_basis.2));
                }
                sim_moves.push(Move {
                    kind: kind.to_string(),
                    x: Some(g[0]),
                    y: Some(g[1]),
                    z: Some(g[2]),
                    b: Some(cur_b),
                    c: Some(cur_c),
                    tx: Some(cur_axis[0]),
                    ty: Some(cur_axis[1]),
                    tz: Some(cur_axis[2]),
                    i: words.get(&'I').copied(),
                    j: words.get(&'J').copied(),
                    feed: if motion_mode != 0 { Some(cur_feed) } else { None },
                    tool_name: active_tool.clone(),
                    meta: serde_json::Value::Object(meta),
                    setup_title: prog_key.clone(),
                    step_index: 1,
                    step_title: prog_key.clone(),
                    op_kind: kind.to_string(),
                    source_line: ln,
                    ..Default::default()
                });
                if matches!(kind, "linear" | "arc_cw" | "arc_ccw" | "cycle_drill" | "cycle_peck" | "cycle_tap") {
                    replayed_endpoints.push((ln, kind.to_string(), g));
                }
                cur_local = [nx, ny, post_lz];
            } else {
                // Turning mode block
                let next_dia = *words.get(&'X').unwrap_or(&cur_dia);
                let next_z = *words.get(&'Z').unwrap_or(&cur_z);

                if matches!(motion_mode, 2 | 3) {
                    if let Some(&rv) = words.get(&'R') {
                        let dr = (next_dia - cur_dia) * 0.5;
                        let dz = next_z - cur_z;
                        let chord = dr.hypot(dz);
                        if rv.abs() < 1e-4 || 2.0 * rv.abs() + ARC_RAD_TOL_MM < chord {
                            modal_errors += 1;
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC03".into(),
                                severity: Severity::Error,
                                rule: "gcode_invalid_arc".into(),
                                program_key: prog_key.clone(),
                                gcode_line: ln,
                                message: format!("Impossible mill-turn turning arc R{rv:.3}mm for chord {chord:.3}mm."),
                                hint: None,
                                setup_index: Some(setup_idx),
                                source_line: None,
                            });
                        }
                    }
                }

                if in_transfer_block && motion_mode == 1 && next_dia.abs() <= 0.1 {
                    sim_moves.push(Move {
                        kind: "part_transfer".into(),
                        dia: Some(next_dia),
                        x: Some(next_dia * 0.5),
                        y: Some(0.0),
                        z: Some(next_z),
                        tool_name: active_tool.clone(),
                        op_kind: "part_transfer".into(),
                        meta: json!({ "at_z_mm": next_z, "spindle": "sub", "mt_mode": "turn" }),
                        source_line: ln,
                        setup_title: prog_key.clone(),
                        step_index: 1,
                        step_title: prog_key.clone(),
                        ..Default::default()
                    });
                } else {
                    let kind = match motion_mode {
                        0 => "rapid",
                        1 => "linear",
                        2 => "arc_cw",
                        3 => "arc_ccw",
                        _ => "linear",
                    };
                    let tool_type = active_tool
                        .as_deref()
                        .and_then(|n| prog.tools.get(n))
                        .and_then(|tf| tf.get("type"))
                        .and_then(EvalVal::as_str)
                        .unwrap_or("");
                    let op_k = if motion_mode == 0 {
                        "rapid"
                    } else if tool_type == "id_bore" {
                        "bore_finish"
                    } else if tool_type == "od_groove" {
                        "groove"
                    } else if tool_type == "part_off" {
                        "part_off"
                    } else if (next_z - cur_z).abs() < 0.05 && next_dia < cur_dia - 0.1 && next_dia <= 0.5 {
                        if cur_spindle == "sub" { "back_face" } else { "face" }
                    } else {
                        "turn_finish"
                    };
                    let g = [next_dia * 0.5, 0.0, next_z];
                    sim_moves.push(Move {
                        kind: kind.to_string(),
                        dia: Some(next_dia),
                        x: Some(g[0]),
                        y: Some(0.0),
                        z: Some(next_z),
                        r: words.get(&'R').copied(),
                        feed: if motion_mode != 0 { Some(cur_feed) } else { None },
                        tool_name: active_tool.clone(),
                        op_kind: op_k.into(),
                        meta: json!({ "mt_turn": true, "mt_mode": "turn", "spindle": cur_spindle }),
                        source_line: ln,
                        setup_title: prog_key.clone(),
                        step_index: 1,
                        step_title: prog_key.clone(),
                        ..Default::default()
                    });
                    if !in_transfer_block && matches!(kind, "linear" | "arc_cw" | "arc_ccw") {
                        replayed_endpoints.push((ln, kind.to_string(), g));
                    }
                }
                cur_dia = next_dia;
                cur_z = next_z;
            }
        }

        if !saw_m30 {
            modal_errors += 1;
            issues.push(GcodeVerifyIssue {
                code: "CNC-GC01".into(),
                severity: Severity::Error,
                rule: "gcode_missing_m30".into(),
                program_key: prog_key.clone(),
                gcode_line: raw_lines.len().max(1),
                message: "Mill-turn NC program missing M30 program end.".into(),
                hint: None,
                setup_index: Some(setup_idx),
                source_line: None,
            });
        }

        // Compare replayed cutting endpoints against expected MotionPlan cutting endpoints
        let mut prog_max_dev = 0.0f64;
        if let Some(sp) = setup_plan {
            let mut expected: Vec<(usize, &str, [f64; 3])> = Vec::new();
            let mut exp_mill = false;
            let mut emx: Option<String> = None;
            let mut emy: Option<String> = None;
            let mut emz: Option<String> = None;
            for m in &sp.moves {
                match m.kind.as_str() {
                    "mode_turn" => { exp_mill = false; emx = None; emy = None; emz = None; }
                    "mode_mill" => { exp_mill = true; emx = None; emy = None; emz = None; }
                    "tool_change" | "work_plane_on" | "work_plane_off" | "part_transfer" | "cycle_thread" => {
                        emx = None; emy = None; emz = None;
                    }
                    "rapid" => {
                        if exp_mill {
                            if let Some(v) = m.meta["local_x"].as_f64().or(m.x) { emx = Some(fmt_modal(v)); }
                            if let Some(v) = m.meta["local_y"].as_f64().or(m.y) { emy = Some(fmt_modal(v)); }
                            if let Some(v) = m.meta["local_z"].as_f64().or(m.z) { emz = Some(fmt_modal(v)); }
                        } else {
                            if let Some(v) = m.dia { emx = Some(fmt_modal(v)); }
                            if let Some(v) = m.z { emz = Some(fmt_modal(v)); }
                        }
                    }
                    "linear" => {
                        let changed = if exp_mill {
                            let fx = m.meta["local_x"].as_f64().or(m.x).map(fmt_modal);
                            let fy = m.meta["local_y"].as_f64().or(m.y).map(fmt_modal);
                            let fz = m.meta["local_z"].as_f64().or(m.z).map(fmt_modal);
                            let c = fx.as_ref().is_some_and(|s| emx.as_deref() != Some(s.as_str()))
                                || fy.as_ref().is_some_and(|s| emy.as_deref() != Some(s.as_str()))
                                || fz.as_ref().is_some_and(|s| emz.as_deref() != Some(s.as_str()));
                            if c {
                                if let Some(s) = fx { emx = Some(s); }
                                if let Some(s) = fy { emy = Some(s); }
                                if let Some(s) = fz { emz = Some(s); }
                            }
                            c
                        } else {
                            let fx = m.dia.map(fmt_modal);
                            let fz = m.z.map(fmt_modal);
                            let c = fx.as_ref().is_some_and(|s| emx.as_deref() != Some(s.as_str()))
                                || fz.as_ref().is_some_and(|s| emz.as_deref() != Some(s.as_str()));
                            if c {
                                if let Some(s) = fx { emx = Some(s); }
                                if let Some(s) = fz { emz = Some(s); }
                            }
                            c
                        };
                        if changed {
                            if let (Some(x), Some(y), Some(z)) = (m.x, m.y, m.z) {
                                expected.push((m.source_line, m.kind.as_str(), [x, y, z]));
                            }
                        }
                    }
                    "arc_cw" | "arc_ccw" => {
                        if exp_mill {
                            if let Some(v) = m.meta["local_x"].as_f64().or(m.x) { emx = Some(fmt_modal(v)); }
                            if let Some(v) = m.meta["local_y"].as_f64().or(m.y) { emy = Some(fmt_modal(v)); }
                            if let Some(v) = m.meta["local_z"].as_f64().or(m.z) { emz = Some(fmt_modal(v)); }
                        } else {
                            if let Some(v) = m.dia { emx = Some(fmt_modal(v)); }
                            if let Some(v) = m.z { emz = Some(fmt_modal(v)); }
                        }
                        if let (Some(x), Some(y), Some(z)) = (m.x, m.y, m.z) {
                            expected.push((m.source_line, m.kind.as_str(), [x, y, z]));
                        }
                    }
                    "cycle_drill" | "cycle_peck" | "cycle_tap" => {
                        emx = None; emy = None; emz = None;
                        if exp_mill {
                            if let (Some(x), Some(y), Some(z)) = (m.x, m.y, m.z) {
                                expected.push((m.source_line, m.kind.as_str(), [x, y, z]));
                            }
                        }
                    }
                    _ => {}
                }
            }

            let n_cmp = expected.len().min(replayed_endpoints.len());
            let mut reported = 0usize;
            for k in 0..n_cmp {
                let (src_ln, ek, ep) = expected[k];
                let (gc_ln, ref ak, ap) = replayed_endpoints[k];
                if ek != ak {
                    eq_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: prog_key.clone(),
                        gcode_line: gc_ln,
                        message: format!("Mill-turn motion mismatch at cut #{}: G-code '{ak}', expected '{ek}'.", k + 1),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(src_ln),
                    });
                    break;
                }
                let d = ((ep[0] - ap[0]).powi(2) + (ep[1] - ap[1]).powi(2) + (ep[2] - ap[2]).powi(2)).sqrt();
                prog_max_dev = prog_max_dev.max(d);
                if d > POS_TOL_MM && reported < 5 {
                    reported += 1;
                    eq_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: prog_key.clone(),
                        gcode_line: gc_ln,
                        message: format!(
                            "Mill-turn endpoint mismatch ({d:.3}mm): G-code ({:.3}, {:.3}, {:.3}) vs ClearNC ({:.3}, {:.3}, {:.3}).",
                            ap[0], ap[1], ap[2], ep[0], ep[1], ep[2]
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(src_ln),
                    });
                }
            }
            if expected.len() != replayed_endpoints.len() && reported == 0 {
                eq_errors += 1;
                let last_ln = replayed_endpoints.last().map(|x| x.0).unwrap_or(1);
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC04".into(),
                    severity: Severity::Error,
                    rule: "gcode_motion_mismatch".into(),
                    program_key: prog_key.clone(),
                    gcode_line: last_ln,
                    message: format!(
                        "Mill-turn cut move count mismatch: G-code replayed {}, expected {}.",
                        replayed_endpoints.len(),
                        expected.len()
                    ),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
        }

        let replayed_count = sim_moves.len();
        total_replayed_moves += replayed_count;
        global_max_dev = global_max_dev.max(prog_max_dev);

        replayed_setups.push(SetupMotion {
            index: setup_idx,
            title: setup_plan.map(|s| s.title.clone()).unwrap_or_else(|| prog_key.clone()),
            orientation: setup_plan.map(|s| s.orientation.clone()).unwrap_or_else(|| "Z".into()),
            work_offset: setup_plan.map(|s| s.work_offset.clone()).unwrap_or_else(|| "G54".into()),
            moves: sim_moves,
        });

        programs.push(GcodeProgramSummary {
            program_key: prog_key.clone(),
            kind: "mill_turn".into(),
            ok: modal_errors == 0 && eq_errors == 0,
            total_lines: raw_lines.len(),
            replayed_moves: replayed_count,
            modal_errors,
            equivalence_errors: eq_errors,
            sim_collisions: 0,
            part_gouges: 0,
            max_deviation_mm: (prog_max_dev * 10000.0).round() / 10000.0,
        });
    }

    let replay_plan = MotionPlan {
        program_name: plan.program_name.clone(),
        flavor: prog.flavor.clone(),
        material: prog.material.clone(),
        tools_used: plan.tools_used.clone(),
        setups: replayed_setups,
    };
    let gc_sim = simulate_program_with_resolution(prog, &replay_plan, resolution);
    let mut sim_collisions_total = 0usize;
    for col in &gc_sim.collisions {
        sim_collisions_total += 1;
        let pk = format!("setup_{}", col.setup_index);
        if let Some(ps) = programs.iter_mut().find(|p| p.program_key == pk) {
            ps.sim_collisions += 1;
            ps.ok = false;
        }
        issues.push(GcodeVerifyIssue {
            code: "CNC-GC05".into(),
            severity: Severity::Error,
            rule: "gcode_replay_crash".into(),
            program_key: pk,
            gcode_line: col.source_line.max(1),
            message: format!("G-code 3D mill-turn replay collision [{}]: {}", col.code, col.message),
            hint: Some("Inspect highlighted G-code line and chuck/holder clearance.".into()),
            setup_index: Some(col.setup_index),
            source_line: None,
        });
    }

    let error_count = issues.iter().filter(|i| i.severity == Severity::Error).count();
    let warning_count = issues.iter().filter(|i| i.severity == Severity::Warning).count();

    GcodeVerificationReport {
        ok: error_count == 0,
        controller: controller.to_string(),
        flavor: prog.flavor.clone(),
        programs_checked: programs.len(),
        total_replayed_moves,
        max_deviation_mm: (global_max_dev * 10000.0).round() / 10000.0,
        error_count,
        warning_count,
        sim_collisions_total,
        part_gouges_total: 0,
        programs,
        issues,
        gouges: Vec::new(),
        gcode_simulation: Some(gc_sim),
    }
}
