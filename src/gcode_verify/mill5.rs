//! 5-Axis Milling G-Code Replay, Modal Safety, Equivalence & 3D Crash Verification.

use std::collections::{BTreeMap, HashMap};

use serde_json::json;

use crate::diagnostics::Severity;
use crate::expander::{EvalVal, ExpandedProgram};
use crate::motion::{MotionPlan, Move, SetupMotion};
use crate::simulate::{simulate_program_with_resolution, SimResolution};
use crate::CompiledGcode;

use super::lexer::{has_g_code, parse_cycle800_args, parse_word_map_5x};
use super::{
    build_pocket_map, eval_machine_range, fmt_modal, parse_setup_key, validate_mill_arc,
    GcodeProgramSummary, GcodeVerificationReport, GcodeVerifyIssue, POS_TOL_MM,
};

pub fn verify_mill5_gcode(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    resolution: SimResolution,
) -> GcodeVerificationReport {
    let pocket_map = build_pocket_map(plan, tooling_map);
    let pocket_to_tool: HashMap<usize, String> = pocket_map.iter().map(|(k, &v)| (v, k.clone())).collect();
    let a_lim = eval_machine_range(prog, "a_limits", (-120.0, 120.0));
    let b_lim = eval_machine_range(prog, "b_limits", (-120.0, 120.0));
    let c_lim = eval_machine_range(prog, "c_limits", (-360.0, 360.0));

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

        let mut twp_active = false;
        let mut twp_origin = [0.0f64; 3];
        let mut twp_basis = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
        let mut rtcp_active = false;
        let mut g93_active = false;
        let mut safe_retracted = true;
        let mut motion_mode = 0i32; // 0=G00, 1=G01, 2=G02, 3=G03, 81, 83, 84
        let mut active_tool: Option<String> = None;
        let mut cur_local = [0.0, 0.0, retract_z];
        let mut cur_rot = [0.0, 0.0, 0.0];
        let mut cur_axis = [0.0, 0.0, 1.0];
        let mut cur_feed = 600.0;
        let mut saw_m30 = false;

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

        let check_rot_limits = |ln: usize,
                                a: f64,
                                b: f64,
                                c: f64,
                                modal_errors: &mut usize,
                                issues: &mut Vec<GcodeVerifyIssue>| {
            if a < a_lim.0 - 0.01 || a > a_lim.1 + 0.01 {
                *modal_errors += 1;
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC03".into(),
                    severity: Severity::Error,
                    rule: "gcode_rotary_limit".into(),
                    program_key: prog_key.clone(),
                    gcode_line: ln,
                    message: format!("G-code rotary angle A={a:.2}deg exceeds machine A limits ({:.1}..{:.1}deg).", a_lim.0, a_lim.1),
                    hint: Some("Keep all emitted A-axis indexes within machine travel limits.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if b < b_lim.0 - 0.01 || b > b_lim.1 + 0.01 {
                *modal_errors += 1;
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC03".into(),
                    severity: Severity::Error,
                    rule: "gcode_rotary_limit".into(),
                    program_key: prog_key.clone(),
                    gcode_line: ln,
                    message: format!("G-code rotary angle B={b:.2}deg exceeds machine B limits ({:.1}..{:.1}deg).", b_lim.0, b_lim.1),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if c < c_lim.0 - 0.01 || c > c_lim.1 + 0.01 {
                *modal_errors += 1;
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC03".into(),
                    severity: Severity::Error,
                    rule: "gcode_rotary_limit".into(),
                    program_key: prog_key.clone(),
                    gcode_line: ln,
                    message: format!("G-code rotary angle C={c:.2}deg exceeds machine C limits ({:.1}..{:.1}deg).", c_lim.0, c_lim.1),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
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

            if has_g_code(&codes, "G28") || has_g_code(&codes, "SUPA") {
                safe_retracted = true;
                cur_local[2] = retract_z;
                continue;
            }
            if has_g_code(&codes, "G93") {
                g93_active = true;
            }
            if has_g_code(&codes, "G94") {
                g93_active = false;
            }
            if has_g_code(&codes, "G80") {
                motion_mode = 0;
            }

            // Tool change modal safety checks
            if has_g_code(&codes, "M06") {
                if twp_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_twp_active_at_tool_change".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Tool change (M06) commanded while tilted work plane (G68.2/CYCLE800) is still active.".into(),
                        hint: Some("Cancel tilted work plane with G69 / CYCLE800() before tool change.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if rtcp_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_rtcp_active_at_tool_change".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Tool change (M06) commanded while 5-axis RTCP (G43.4/TRAORI) is still active.".into(),
                        hint: Some("Cancel RTCP with G49 / TRAFOOF before tool change.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if g93_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_g93_active_at_tool_change".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Tool change (M06) commanded while G93 inverse-time feed is still active.".into(),
                        hint: Some("Restore G94 feed-per-minute before tool change.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if let Some(&t_num) = words.get(&'T') {
                    let pk = t_num.round() as usize;
                    let tname = pocket_to_tool
                        .get(&pk)
                        .cloned()
                        .unwrap_or_else(|| format!("T{pk:02}"));
                    active_tool = Some(tname.clone());
                    sim_moves.push(Move {
                        kind: "tool_change".into(),
                        tool_name: Some(tname),
                        source_line: ln,
                        setup_title: prog_key.clone(),
                        step_index: 1,
                        step_title: prog_key.clone(),
                        ..Default::default()
                    });
                }
                continue;
            }

            // Program end modal safety checks
            if has_g_code(&codes, "M30") {
                saw_m30 = true;
                if twp_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_twp_uncancelled_at_end".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Program ended (M30) with tilted work plane (G68.2/CYCLE800) still active.".into(),
                        hint: Some("Emit G69 or CYCLE800() before M30.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if rtcp_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_rtcp_uncancelled_at_end".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Program ended (M30) with 5-axis RTCP (G43.4/TRAORI) still active.".into(),
                        hint: Some("Emit G49 or TRAFOOF before M30.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if g93_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_g93_uncancelled_at_end".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Program ended (M30) with G93 inverse-time feed still active.".into(),
                        hint: Some("Emit G94 before M30.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                continue;
            }

            // Tilted work plane ON / OFF
            if has_g_code(&codes, "G68.2") {
                if !safe_retracted {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_index_without_retract".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "G68.2 tilted work plane activated without a prior safe-Z retract (G28 Z0.).".into(),
                        hint: Some("Retract to safe Z before indexing rotary axes.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                let ox = *words.get(&'X').unwrap_or(&0.0);
                let oy = *words.get(&'Y').unwrap_or(&0.0);
                let oz = *words.get(&'Z').unwrap_or(&0.0);
                let c_deg = *words.get(&'I').unwrap_or(&0.0);
                let b_deg = *words.get(&'J').unwrap_or(&0.0);
                let a_deg = *words.get(&'K').unwrap_or(&0.0);
                check_rot_limits(ln, a_deg, b_deg, c_deg, &mut modal_errors, &mut issues);
                twp_active = true;
                twp_origin = [ox, oy, oz];
                twp_basis = crate::compiler_mill5::work_plane_basis(a_deg, b_deg, c_deg);
                cur_rot = [a_deg, b_deg, c_deg];
                cur_axis = twp_basis.2;
                cur_local = [0.0, 0.0, retract_z];
                sim_moves.push(Move {
                    kind: "work_plane_on".into(),
                    x: Some(ox),
                    y: Some(oy),
                    z: Some(oz),
                    a: Some(a_deg),
                    b: Some(b_deg),
                    c: Some(c_deg),
                    tx: Some(cur_axis[0]),
                    ty: Some(cur_axis[1]),
                    tz: Some(cur_axis[2]),
                    meta: json!({
                        "origin": [ox, oy, oz],
                        "tilt_a_deg": a_deg,
                        "tilt_b_deg": b_deg,
                        "rotate_c_deg": c_deg,
                        "axis": cur_axis,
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
                cur_rot = [0.0, 0.0, 0.0];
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
            if codes.iter().any(|c| c.starts_with("CYCLE800")) {
                if let Some((orig, a_deg, b_deg, c_deg)) = parse_cycle800_args(trim) {
                    if !safe_retracted {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_index_without_retract".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "CYCLE800 tilted work plane activated without a prior SUPA G00 Z0. safe retract.".into(),
                            hint: None,
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    check_rot_limits(ln, a_deg, b_deg, c_deg, &mut modal_errors, &mut issues);
                    twp_active = true;
                    twp_origin = orig;
                    twp_basis = crate::compiler_mill5::work_plane_basis(a_deg, b_deg, c_deg);
                    cur_rot = [a_deg, b_deg, c_deg];
                    cur_axis = twp_basis.2;
                    cur_local = [0.0, 0.0, retract_z];
                    sim_moves.push(Move {
                        kind: "work_plane_on".into(),
                        x: Some(orig[0]),
                        y: Some(orig[1]),
                        z: Some(orig[2]),
                        a: Some(a_deg),
                        b: Some(b_deg),
                        c: Some(c_deg),
                        tx: Some(cur_axis[0]),
                        ty: Some(cur_axis[1]),
                        tz: Some(cur_axis[2]),
                        meta: json!({
                            "origin": orig,
                            "tilt_a_deg": a_deg,
                            "tilt_b_deg": b_deg,
                            "rotate_c_deg": c_deg,
                            "axis": cur_axis,
                        }),
                        source_line: ln,
                        setup_title: prog_key.clone(),
                        step_index: 1,
                        step_title: prog_key.clone(),
                        ..Default::default()
                    });
                } else {
                    twp_active = false;
                    twp_origin = [0.0, 0.0, 0.0];
                    twp_basis = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
                    cur_rot = [0.0, 0.0, 0.0];
                    cur_axis = [0.0, 0.0, 1.0];
                    sim_moves.push(Move {
                        kind: "work_plane_off".into(),
                        source_line: ln,
                        setup_title: prog_key.clone(),
                        step_index: 1,
                        step_title: prog_key.clone(),
                        ..Default::default()
                    });
                }
                continue;
            }

            // RTCP ON / OFF
            if has_g_code(&codes, "G43.4") || codes.iter().any(|c| c.starts_with("TRAORI")) {
                rtcp_active = true;
                sim_moves.push(Move {
                    kind: "rtcp_on".into(),
                    tool_name: active_tool.clone(),
                    source_line: ln,
                    setup_title: prog_key.clone(),
                    step_index: 1,
                    step_title: prog_key.clone(),
                    ..Default::default()
                });
                continue;
            }
            if has_g_code(&codes, "G49") || codes.iter().any(|c| c == "TRAFOOF") {
                if rtcp_active {
                    rtcp_active = false;
                    sim_moves.push(Move {
                        kind: "rtcp_off".into(),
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
            if has_g_code(&codes, "G53.1") {
                continue;
            }

            // Update motion mode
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

            // Skip pure G43 H.. Z.. tool-length pickup if it's just rapid Z
            let has_xyz = words.contains_key(&'X') || words.contains_key(&'Y') || words.contains_key(&'Z');
            let has_rot = words.contains_key(&'A') || words.contains_key(&'B') || words.contains_key(&'C');
            let has_ij = words.contains_key(&'I') || words.contains_key(&'J');
            if !has_xyz && !has_rot && !has_ij {
                continue;
            }

            // Pure rotary unwind/home (G00 A0. B0. C0.) outside RTCP
            if has_rot && !has_xyz && !rtcp_active {
                let na = *words.get(&'A').unwrap_or(&cur_rot[0]);
                let nb = *words.get(&'B').unwrap_or(&cur_rot[1]);
                let nc = *words.get(&'C').unwrap_or(&cur_rot[2]);
                check_rot_limits(ln, na, nb, nc, &mut modal_errors, &mut issues);
                cur_rot = [na, nb, nc];
                continue;
            }

            let nx = *words.get(&'X').unwrap_or(&cur_local[0]);
            let ny = *words.get(&'Y').unwrap_or(&cur_local[1]);
            let nz = *words.get(&'Z').unwrap_or(&cur_local[2]);

            if rtcp_active {
                let na = *words.get(&'A').unwrap_or(&cur_rot[0]);
                let nb = *words.get(&'B').unwrap_or(&cur_rot[1]);
                let nc = *words.get(&'C').unwrap_or(&cur_rot[2]);
                check_rot_limits(ln, na, nb, nc, &mut modal_errors, &mut issues);
                cur_rot = [na, nb, nc];
                cur_axis = crate::compiler_mill5::work_plane_basis(na, nb, nc).2;
            }

            let g = if rtcp_active {
                [nx, ny, nz]
            } else {
                to_global(twp_active, twp_origin, twp_basis, [nx, ny, nz])
            };

            // Ignore pure tool-length-pickup G43 Z line if we already know it's safe air
            let is_g43 = has_g_code(&codes, "G43");
            if is_g43 {
                cur_local = [nx, ny, nz];
                safe_retracted = false;
                continue;
            }

            safe_retracted = false;

            if g93_active && matches!(motion_mode, 1 | 2 | 3) && !words.contains_key(&'F') {
                modal_errors += 1;
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_g93_missing_feed".into(),
                    program_key: prog_key.clone(),
                    gcode_line: ln,
                    message: "G93 inverse-time feed cutting move is missing a required non-modal F word.".into(),
                    hint: Some("In G93 mode, every cutting block must include an explicit F word.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }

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

            let mut post_local_z = nz;
            let mut meta = serde_json::Map::new();
            if matches!(motion_mode, 81 | 83 | 84) {
                let r_pl = *words.get(&'R').unwrap_or(&2.0);
                let entry = to_global(twp_active, twp_origin, twp_basis, [nx, ny, r_pl]);
                meta.insert("r_plane_mm".into(), json!(r_pl));
                meta.insert("entry_xyz".into(), json!(entry));
                meta.insert("r_plane_pt".into(), json!(entry));
                meta.insert("depth_mm".into(), json!((r_pl - nz).abs()));
                if let Some(&q) = words.get(&'Q') {
                    meta.insert("peck_mm".into(), json!(q));
                }
                post_local_z = r_pl;
            } else if matches!(motion_mode, 2 | 3) {
                let before_issues = issues.len();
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
                if issues.len() > before_issues {
                    modal_errors += issues.len() - before_issues;
                }
                let ii = *words.get(&'I').unwrap_or(&0.0);
                let jj = *words.get(&'J').unwrap_or(&0.0);
                let gc = to_global(twp_active, twp_origin, twp_basis, [cur_local[0] + ii, cur_local[1] + jj, nz]);
                meta.insert("arc_center".into(), json!(gc));
                meta.insert("plane_u".into(), json!(twp_basis.0));
                meta.insert("plane_v".into(), json!(twp_basis.1));
                meta.insert("plane_w".into(), json!(twp_basis.2));
            }

            let mv = Move {
                kind: kind.to_string(),
                x: Some(g[0]),
                y: Some(g[1]),
                z: Some(g[2]),
                a: Some(cur_rot[0]),
                b: Some(cur_rot[1]),
                c: Some(cur_rot[2]),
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
            };
            sim_moves.push(mv);
            if matches!(kind, "linear" | "arc_cw" | "arc_ccw" | "cycle_drill" | "cycle_peck" | "cycle_tap") {
                replayed_endpoints.push((ln, kind.to_string(), g));
            }
            cur_local = [nx, ny, post_local_z];
        }

        if !saw_m30 {
            modal_errors += 1;
            issues.push(GcodeVerifyIssue {
                code: "CNC-GC01".into(),
                severity: Severity::Error,
                rule: "gcode_missing_m30".into(),
                program_key: prog_key.clone(),
                gcode_line: raw_lines.len().max(1),
                message: "5-axis NC program missing M30 program end.".into(),
                hint: None,
                setup_index: Some(setup_idx),
                source_line: None,
            });
        }

        // Compare replayed cutting endpoints against expected MotionPlan cutting endpoints
        let mut prog_max_dev = 0.0f64;
        if let Some(sp) = setup_plan {
            let mut expected: Vec<(usize, &str, [f64; 3])> = Vec::new();
            let mut exp_rtcp = false;
            let mut emx: Option<String> = None;
            let mut emy: Option<String> = None;
            let mut emz: Option<String> = None;
            let mut ema: Option<String> = None;
            let mut emb: Option<String> = None;
            let mut emc: Option<String> = None;
            for m in &sp.moves {
                match m.kind.as_str() {
                    "tool_change" | "work_plane_on" | "work_plane_off" => {
                        emx = None; emy = None; emz = None; ema = None; emb = None; emc = None;
                    }
                    "rtcp_on" => {
                        exp_rtcp = true;
                        emx = None; emy = None; emz = None; ema = None; emb = None; emc = None;
                    }
                    "rtcp_off" => {
                        exp_rtcp = false;
                        emx = None; emy = None; emz = None; ema = None; emb = None; emc = None;
                    }
                    "rapid" => {
                        let (px, py, pz) = if exp_rtcp {
                            (m.x, m.y, m.z)
                        } else {
                            (
                                m.meta["local_x"].as_f64().or(m.x),
                                m.meta["local_y"].as_f64().or(m.y),
                                m.meta["local_z"].as_f64().or(m.z),
                            )
                        };
                        if let Some(v) = px { emx = Some(fmt_modal(v)); }
                        if let Some(v) = py { emy = Some(fmt_modal(v)); }
                        if let Some(v) = pz { emz = Some(fmt_modal(v)); }
                        if exp_rtcp {
                            if let Some(a) = m.a.filter(|&a| a.abs() > 1e-4 || m.b.map_or(true, |b| b.abs() <= 1e-4) || ema.is_some()) {
                                ema = Some(fmt_modal(a));
                            }
                            if let Some(b) = m.b.filter(|&b| b.abs() > 1e-4 || emb.is_some()) {
                                emb = Some(fmt_modal(b));
                            }
                            if let Some(c) = m.c { emc = Some(fmt_modal(c)); }
                        }
                    }
                    "linear" => {
                        let (px, py, pz) = if exp_rtcp {
                            (m.x, m.y, m.z)
                        } else {
                            (
                                m.meta["local_x"].as_f64().or(m.x),
                                m.meta["local_y"].as_f64().or(m.y),
                                m.meta["local_z"].as_f64().or(m.z),
                            )
                        };
                        let fx = px.map(fmt_modal);
                        let fy = py.map(fmt_modal);
                        let fz = pz.map(fmt_modal);
                        let fa = if exp_rtcp {
                            m.a.filter(|&a| a.abs() > 1e-4 || m.b.map_or(true, |b| b.abs() <= 1e-4) || ema.is_some()).map(fmt_modal)
                        } else { None };
                        let fb = if exp_rtcp {
                            m.b.filter(|&b| b.abs() > 1e-4 || emb.is_some()).map(fmt_modal)
                        } else { None };
                        let fc = if exp_rtcp { m.c.map(fmt_modal) } else { None };
                        let changed = fx.as_ref().is_some_and(|s| emx.as_deref() != Some(s.as_str()))
                            || fy.as_ref().is_some_and(|s| emy.as_deref() != Some(s.as_str()))
                            || fz.as_ref().is_some_and(|s| emz.as_deref() != Some(s.as_str()))
                            || fa.as_ref().is_some_and(|s| ema.as_deref() != Some(s.as_str()))
                            || fb.as_ref().is_some_and(|s| emb.as_deref() != Some(s.as_str()))
                            || fc.as_ref().is_some_and(|s| emc.as_deref() != Some(s.as_str()));
                        if changed {
                            if let Some(s) = fx { emx = Some(s); }
                            if let Some(s) = fy { emy = Some(s); }
                            if let Some(s) = fz { emz = Some(s); }
                            if let Some(s) = fa { ema = Some(s); }
                            if let Some(s) = fb { emb = Some(s); }
                            if let Some(s) = fc { emc = Some(s); }
                            if let (Some(x), Some(y), Some(z)) = (m.x, m.y, m.z) {
                                expected.push((m.source_line, m.kind.as_str(), [x, y, z]));
                            }
                        }
                    }
                    "arc_cw" | "arc_ccw" => {
                        let px = m.meta["local_x"].as_f64().or(m.x);
                        let py = m.meta["local_y"].as_f64().or(m.y);
                        let pz = m.meta["local_z"].as_f64().or(m.z);
                        if let Some(v) = px { emx = Some(fmt_modal(v)); }
                        if let Some(v) = py { emy = Some(fmt_modal(v)); }
                        if let Some(v) = pz { emz = Some(fmt_modal(v)); }
                        if let (Some(x), Some(y), Some(z)) = (m.x, m.y, m.z) {
                            expected.push((m.source_line, m.kind.as_str(), [x, y, z]));
                        }
                    }
                    "cycle_drill" | "cycle_peck" | "cycle_tap" => {
                        emx = None; emy = None; emz = None; ema = None; emb = None; emc = None;
                        if let (Some(x), Some(y), Some(z)) = (m.x, m.y, m.z) {
                            expected.push((m.source_line, m.kind.as_str(), [x, y, z]));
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
                        message: format!("5-axis motion type mismatch at cut #{}: G-code '{}', expected '{}'.", k + 1, ak, ek),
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
                            "5-axis endpoint mismatch ({d:.3}mm): G-code ({:.3}, {:.3}, {:.3}) vs ClearNC ({:.3}, {:.3}, {:.3}).",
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
                        "5-axis cut move count mismatch: G-code replayed {}, expected {}.",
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
            orientation: setup_plan.map(|s| s.orientation.clone()).unwrap_or_else(|| "+Z".into()),
            work_offset: setup_plan.map(|s| s.work_offset.clone()).unwrap_or_else(|| "G54".into()),
            moves: sim_moves,
        });

        programs.push(GcodeProgramSummary {
            program_key: prog_key.clone(),
            kind: "mill_5axis".into(),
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

    // Feed replayed 5-axis G-code directly through 3D volumetric simulate_mill5!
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
            message: format!("G-code 3D 5-axis replay collision [{}]: {}", col.code, col.message),
            hint: Some("Inspect highlighted G-code line and tool/fixture clearance.".into()),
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
