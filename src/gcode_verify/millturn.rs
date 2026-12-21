//! Multi-Tasking Mill-Turn G-Code Verifier.

use std::collections::{BTreeMap, HashMap};

use serde_json::json;

use crate::diagnostics::Severity;
use crate::expander::{EvalVal, ExpandedProgram};
use crate::motion::{MotionPlan, Move, SetupMotion};
use crate::simulate::{simulate_program_with_resolution, SimResolution, SimulationResult};
use crate::CompiledGcode;

use super::lexer::{
    decode_okuma_tool_word, has_g_code, parse_gcode_line_with_syntax, parse_okuma_oo88_args,
    parse_word_map_5x, DialectSyntax,
};
use super::{
    build_compare_summary, build_pocket_map, count_plan_cutting_moves, eval_machine_range,
    fmt_modal, is_cutting_move_kind, is_cutting_seg_kind, parse_raw_step_comment, parse_setup_key,
    prepare_gcode_simulation, r3, validate_mill_arc, GcodeDivergence, GcodeProgramSummary,
    GcodeVerificationReport, GcodeVerifyIssue, ARC_RAD_TOL_MM, COMPARE_TOL_MM,
    MAX_COMPARE_DIVERGENCES, POS_TOL_MM,
};

pub fn verify_millturn_gcode(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    resolution: SimResolution,
) -> GcodeVerificationReport {
    verify_millturn_gcode_with_plan_sim(prog, plan, gcode, controller, tooling_map, resolution, None)
}

pub(crate) fn verify_millturn_gcode_with_plan_sim(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    resolution: SimResolution,
    plan_sim: Option<&SimulationResult>,
) -> GcodeVerificationReport {
    let machine_opt = crate::machines::resolve_machine_with_custom(controller);
    let is_okuma = machine_opt
        .as_ref()
        .is_some_and(|m| m.dialect == crate::machines::ControllerDialect::OkumaOsp);
    let max_machine_rpm = machine_opt
        .as_ref()
        .map(|m| m.kinematics.max_spindle_rpm as f64)
        .unwrap_or(12000.0);

    let pocket_map = build_pocket_map(plan, tooling_map);
    let pocket_to_tool: HashMap<usize, String> = pocket_map.iter().map(|(k, &v)| (v, k.clone())).collect();
    let b_lim = eval_machine_range(prog, "b_limits", (-30.0, 210.0));
    let c_lim = eval_machine_range(prog, "c_limits", (-360.0, 360.0));
    let stock_dia = crate::turning_geom::resolve_turning_stock(&prog.stock, 50.0).envelope_dia_mm;

    let nc_map: BTreeMap<String, String> = match gcode {
        CompiledGcode::Setups(m) => m.clone(),
        CompiledGcode::Single(s) => {
            let mut m = BTreeMap::new();
            m.insert("setup_1".into(), s.clone());
            m
        }
    };

    let mut issues: Vec<GcodeVerifyIssue> = Vec::new();
    let mut all_divergences: Vec<GcodeDivergence> = Vec::new();
    let mut programs: Vec<GcodeProgramSummary> = Vec::new();
    let mut replayed_setups: Vec<SetupMotion> = Vec::new();
    let mut setup_key_by_idx: HashMap<usize, String> = HashMap::new();
    let mut setup_max_dev: HashMap<usize, f64> = HashMap::new();
    let mut setup_eq_errors: HashMap<usize, usize> = HashMap::new();
    let mut total_replayed_moves = 0usize;
    let mut global_max_dev = 0.0f64;

    for (prog_key, nc_text) in &nc_map {
        let setup_idx = parse_setup_key(prog_key).unwrap_or(1);
        setup_key_by_idx.insert(setup_idx, prog_key.clone());
        let setup_plan = plan.setups.iter().find(|s| s.index == setup_idx);
        let exp_setup = prog.setups.get(setup_idx.saturating_sub(1));
        let retract_z = exp_setup
            .and_then(|s| s.safety.get("retract_z"))
            .and_then(EvalVal::as_qty)
            .map(|q| q.value)
            .unwrap_or(30.0);
        let (safe_index_x, safe_index_z) = match exp_setup.and_then(|s| s.safety.get("safe_index")) {
            Some(EvalVal::Tuple(t)) if t.len() >= 2 => {
                let sx = t[0].as_qty().map(|q| q.value).unwrap_or(stock_dia + 20.0);
                let sz = t[1].as_qty().map(|q| q.value).unwrap_or(20.0);
                ((stock_dia + 20.0).min(sx), sz)
            }
            _ => (stock_dia + 20.0, 20.0),
        };
        let sub_safe_index_z = -100.0f64;

        let mut modal_errors = super::append_controller_compliance_issues(
            nc_text,
            machine_opt
                .as_ref()
                .map(|m| m.dialect)
                .unwrap_or(crate::machines::ControllerDialect::MazakEia),
            prog_key,
            Some(setup_idx),
            &mut issues,
        );
        let mut eq_errors = 0usize;
        let mut sim_moves: Vec<Move> = Vec::new();
        let mut replayed_endpoints: Vec<(usize, String, [f64; 3], Option<&'static str>)> = Vec::new();

        let mut in_mill_mode = false;
        let mut active_feed_mode: Option<&'static str> = None;
        let mut cur_spindle = "main".to_string();
        let mut g50_set = false;
        let mut g96_active = false;
        let mut twp_active = false;
        let mut polar_active = false;
        let mut turn_spindle_on = false;
        let mut live_spindle_on = false;
        let mut at_safe_home = true;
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
        let mut cur_step_index = 1usize;
        let mut cur_step_title = prog_key.clone();

        // Okuma OSP-P300SA / P500 MULTUS modal state
        let mut saw_okuma_header = false;
        let mut saw_m02 = false;
        let mut saw_g15_wcs = false;
        let mut h_active = false;
        let mut tnrc_active = false;
        let mut nurbs_active = false;
        let mut c_axis_engaged = false;
        let mut c_axis_clamped = false;
        let mut spindle_mode_g: Option<i32> = None;
        let mut retracted_for_spindle_switch = true;
        let mut okuma_g71_return_z: Option<f64> = None;
        let mut reported_missing_g56 = false;
        let mut reported_missing_g15 = false;
        let mut reported_missing_spindle_mode = false;
        let mut last_emitted_mode_turn = false;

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
            if let Some((si, st)) = parse_raw_step_comment(trim) {
                cur_step_index = si;
                cur_step_title = st;
            }
            if trim.is_empty() || trim == "%" || trim.starts_with('(') || trim.starts_with(';') {
                continue;
            }
            if is_okuma && trim.starts_with('$') {
                if trim.to_ascii_uppercase().ends_with(".MIN%") {
                    saw_okuma_header = true;
                }
                continue;
            }
            if is_okuma {
                let before_lex = issues.len();
                let _pl = parse_gcode_line_with_syntax(
                    ln,
                    trim,
                    prog_key,
                    Some(setup_idx),
                    DialectSyntax::OkumaOsp,
                    &mut issues,
                );
                if issues.len() > before_lex {
                    modal_errors += issues.len() - before_lex;
                }
            }
            if trim.starts_with('O') {
                continue;
            }
            let (codes, words) = parse_word_map_5x(trim);

            // Track modal feed-rate mode across turning & milling dialects
            if is_okuma {
                if has_g_code(&codes, "G95") {
                    active_feed_mode = Some("mm_rev");
                } else if has_g_code(&codes, "G94") {
                    active_feed_mode = Some("mm_min");
                }
            } else if in_mill_mode {
                if has_g_code(&codes, "G94") {
                    active_feed_mode = Some("mm_min");
                } else if has_g_code(&codes, "G95") {
                    active_feed_mode = Some("mm_rev");
                }
            } else if has_g_code(&codes, "G99") {
                active_feed_mode = Some("mm_rev");
            } else if has_g_code(&codes, "G98") || has_g_code(&codes, "G94") {
                active_feed_mode = Some("mm_min");
            } else if has_g_code(&codes, "G95") {
                active_feed_mode = Some("mm_rev");
            }

            // Track TNRC G41/G42/G40 across both dialects
            if has_g_code(&codes, "G41") || has_g_code(&codes, "G42") {
                tnrc_active = true;
            }
            if has_g_code(&codes, "G40") {
                tnrc_active = false;
            }

            // Track turning & live milling spindle running states across both dialects
            if has_g_code(&codes, "M05") || has_g_code(&codes, "M305") {
                turn_spindle_on = false;
            } else if has_g_code(&codes, "M03")
                || has_g_code(&codes, "M04")
                || has_g_code(&codes, "M303")
                || has_g_code(&codes, "M304")
            {
                turn_spindle_on = true;
            }
            if has_g_code(&codes, "M205") || (is_okuma && has_g_code(&codes, "M12")) || has_g_code(&codes, "M06") {
                live_spindle_on = false;
            } else if has_g_code(&codes, "M203")
                || has_g_code(&codes, "M204")
                || (is_okuma && (has_g_code(&codes, "M13") || has_g_code(&codes, "M14")))
            {
                live_spindle_on = true;
            }

            // Polar coordinate interpolation ON (G12.1) / OFF (G13.1)
            if has_g_code(&codes, "G12.1") {
                if !in_mill_mode {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_mill_in_turn_mode".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Polar coordinate interpolation G12.1 activated while in turning mode.".into(),
                        hint: Some("Switch to C-axis milling mode (M200 / M110) before activating G12.1.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                polar_active = true;
            }
            if has_g_code(&codes, "G13.1") {
                polar_active = false;
            }

            if has_g_code(&codes, "G28") {
                cur_local[2] = retract_z;
                retracted_for_spindle_switch = true;
                if !(words.contains_key(&'W') && !words.contains_key(&'X') && !words.contains_key(&'Z')) {
                    at_safe_home = true;
                }
                continue;
            }
            if is_okuma && has_g_code(&codes, "G30") {
                cur_local[2] = retract_z;
                retracted_for_spindle_switch = true;
                at_safe_home = true;
                continue;
            }
            if has_g_code(&codes, "G80") {
                motion_mode = 0;
            }

            // Okuma-specific dialect guards & modal handling
            if is_okuma {
                if has_g_code(&codes, "G131") {
                    nurbs_active = true;
                    continue;
                }
                if has_g_code(&codes, "G130") {
                    nurbs_active = false;
                    continue;
                }
                for bad_wcs in ["G54", "G55", "G57", "G58", "G59"] {
                    if has_g_code(&codes, bad_wcs) {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_fanuc_wcs_on_okuma".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: format!(
                                "Fanuc work offset {bad_wcs} is invalid on Okuma OSP; use G15 H<n>."
                            ),
                            hint: Some("Use G15 H1 / G15 H2 for Okuma OSP work coordinate systems.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                }
                if has_g_code(&codes, "G43") || has_g_code(&codes, "G49") {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_fanuc_tlo_on_okuma".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Fanuc tool length offset G43/G49 is invalid on Okuma OSP; use G56 H<n> and G53.".into(),
                        hint: Some("Replace G43 H.. with G56 H.. and G49 with G53.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if has_g_code(&codes, "M29") {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_m29_on_okuma".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Fanuc M29 rigid-tap prelude is invalid on Okuma OSP; use G284 directly.".into(),
                        hint: Some("Remove M29 and use G71 Z.. with G284 ... M53.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }

                // Okuma WCS G15 H<n>
                if has_g_code(&codes, "G15") {
                    if let Some(&h_val) = words.get(&'H') {
                        if h_val >= 1.0 {
                            saw_g15_wcs = true;
                        }
                    } else {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_g15_missing_h".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma G15 work coordinate selection requires an H<n> offset register.".into(),
                            hint: Some("Emit G15 H1 (main) or G15 H2 (sub).".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    continue;
                }

                // Okuma tool length offset cancel G53
                if has_g_code(&codes, "G53") {
                    h_active = false;
                    continue;
                }

                // Okuma tool length offset activate G56 H<n> [Z..]
                if has_g_code(&codes, "G56") {
                    if words.get(&'H').is_some_and(|&h| h >= 1.0) {
                        h_active = true;
                        reported_missing_g56 = false;
                    } else {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_g56_missing_h".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma G56 tool length offset requires a positive H<n> register.".into(),
                            hint: Some("Emit G56 H01 Z.. on milling approach.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    let nx = *words.get(&'X').unwrap_or(&cur_local[0]);
                    let ny = *words.get(&'Y').unwrap_or(&cur_local[1]);
                    let nz = *words.get(&'Z').unwrap_or(&cur_local[2]);
                    cur_local = [nx, ny, nz];
                    continue;
                }

                // Okuma twin-spindle selection G140 (Main) / G141 (Sub)
                if has_g_code(&codes, "G140") || has_g_code(&codes, "G141") {
                    let target_g = if has_g_code(&codes, "G141") { 141 } else { 140 };
                    if tnrc_active {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_g140_g141_unsafe_switch".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: format!(
                                "Switched spindle mode (G{target_g}) while G41/G42 TNRC is still active (Okuma Alarm-B 2463)."
                            ),
                            hint: Some("Cancel TNRC with G40 and retract safely (G30 P1) before G140/G141.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    if twp_active {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_twp_uncancelled".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: format!(
                                "Switched spindle mode (G{target_g}) while CALL OO88 3D coordinate conversion is still active."
                            ),
                            hint: Some("Cancel 3D coordinate conversion with bare CALL OO88 before G140/G141.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    if spindle_mode_g.is_some_and(|prev| prev != target_g) && !retracted_for_spindle_switch {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_g140_g141_no_retract".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: format!(
                                "Switched spindle mode to G{target_g} without prior safe retract (G30 P1)."
                            ),
                            hint: Some("Emit G30 P1 before switching between G140 and G141.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    spindle_mode_g = Some(target_g);
                    cur_spindle = if target_g == 141 { "sub".into() } else { "main".into() };
                    in_transfer_block = false;
                    continue;
                }

                // Okuma C-axis mode engage (M110) / cancel (M109) & brake (M146 / M147)
                if has_g_code(&codes, "M110") {
                    c_axis_engaged = true;
                    in_mill_mode = true;
                    last_emitted_mode_turn = false;
                    okuma_g71_return_z = None;
                    reported_missing_g56 = false;
                    sim_moves.push(Move {
                        kind: "mode_mill".into(),
                        meta: json!({ "spindle": cur_spindle, "mt_mode": "mill" }),
                        source_line: ln,
                        setup_title: prog_key.clone(),
                        step_index: cur_step_index,
                        step_title: cur_step_title.clone(),
                        ..Default::default()
                    });
                    continue;
                }
                if has_g_code(&codes, "M109") {
                    if polar_active {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_polar_uncancelled".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Exited C-axis milling mode (M109) while polar coordinate interpolation G12.1 is still active (missing G13.1).".into(),
                            hint: Some("Emit G13.1 before M109.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    if twp_active {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_twp_uncancelled".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Exited C-axis milling mode (M109) while CALL OO88 3D plane is still active.".into(),
                            hint: Some("Emit bare CALL OO88 before M109.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    if nurbs_active {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_smoothing_uncancelled".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Exited milling mode (M109) while Super-NURBS G131 is still active (missing G130).".into(),
                            hint: Some("Cancel Super-NURBS with G130 before M109.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    c_axis_engaged = false;
                    in_mill_mode = false;
                    h_active = false;
                    okuma_g71_return_z = None;
                    last_emitted_mode_turn = true;
                    sim_moves.push(Move {
                        kind: "mode_turn".into(),
                        meta: json!({ "spindle": cur_spindle, "mt_mode": "turn" }),
                        source_line: ln,
                        setup_title: prog_key.clone(),
                        step_index: cur_step_index,
                        step_title: cur_step_title.clone(),
                        ..Default::default()
                    });
                    continue;
                }
                if has_g_code(&codes, "M146") {
                    c_axis_clamped = false;
                    continue;
                }
                if has_g_code(&codes, "M147") {
                    c_axis_clamped = true;
                    continue;
                }
                if has_g_code(&codes, "M13") || has_g_code(&codes, "M14") {
                    if !in_mill_mode {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_mill_in_turn_mode".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma live milling spindle (M13/M14) commanded while in turning mode (missing M110).".into(),
                            hint: Some("Engage C-axis milling mode with M110 before starting the live spindle.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    continue;
                }
                if has_g_code(&codes, "M12") {
                    continue;
                }
                if has_g_code(&codes, "G18") && !in_mill_mode && !last_emitted_mode_turn {
                    last_emitted_mode_turn = true;
                    sim_moves.push(Move {
                        kind: "mode_turn".into(),
                        meta: json!({ "spindle": cur_spindle, "mt_mode": "turn" }),
                        source_line: ln,
                        setup_title: prog_key.clone(),
                        step_index: cur_step_index,
                        step_title: cur_step_title.clone(),
                        ..Default::default()
                    });
                    continue;
                }

                // Okuma sub-spindle sync (M151 / M150) & sub-chuck clamp (M248)
                if has_g_code(&codes, "M151") {
                    sync_active = true;
                    in_transfer_block = true;
                    continue;
                }
                if has_g_code(&codes, "M150") {
                    sync_active = false;
                    continue;
                }
                if has_g_code(&codes, "M248") {
                    if !sync_active {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_transfer_without_sync".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma sub-spindle chuck clamp (M248) commanded without prior spindle sync (M151).".into(),
                            hint: Some("Emit M151 before gripping the rotating part with M248.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    continue;
                }

                // Okuma probe / tool-setter macro calls (`CALL OO10`, `CALL OO18`, `CALL OO30`)
                if has_g_code(&codes, "CALL")
                    && (has_g_code(&codes, "OO10")
                        || has_g_code(&codes, "OO18")
                        || has_g_code(&codes, "OO30"))
                {
                    continue;
                }

                // Okuma 3D Coordinate Conversion CALL OO88
                if has_g_code(&codes, "CALL") && has_g_code(&codes, "OO88") {
                    if let Some((orig, _pa, pb, pc, ph)) = parse_okuma_oo88_args(trim) {
                        if twp_active {
                            modal_errors += 1;
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC02".into(),
                                severity: Severity::Error,
                                rule: "gcode_twp_uncancelled".into(),
                                program_key: prog_key.clone(),
                                gcode_line: ln,
                                message: "CALL OO88 3D coordinate conversion activated while a previous CALL OO88 plane is still active.".into(),
                                hint: Some("Cancel the previous 3D plane with bare CALL OO88 before activating a new one.".into()),
                                setup_index: Some(setup_idx),
                                source_line: None,
                            });
                        }
                        if !in_mill_mode {
                            modal_errors += 1;
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC02".into(),
                                severity: Severity::Error,
                                rule: "gcode_mill_in_turn_mode".into(),
                                program_key: prog_key.clone(),
                                gcode_line: ln,
                                message: "CALL OO88 3D coordinate conversion activated while in turning mode (missing M110).".into(),
                                hint: Some("Engage C-axis milling mode (M110) before CALL OO88.".into()),
                                setup_index: Some(setup_idx),
                                source_line: None,
                            });
                        }
                        if ph.is_none_or(|h| h < 1) {
                            modal_errors += 1;
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC02".into(),
                                severity: Severity::Error,
                                rule: "gcode_oo88_missing_ph".into(),
                                program_key: prog_key.clone(),
                                gcode_line: ln,
                                message: "CALL OO88 3D coordinate conversion requires positive PH=<wcs_h>.".into(),
                                hint: Some("Specify PH=1 (main) or PH=2 (sub) on CALL OO88.".into()),
                                setup_index: Some(setup_idx),
                                source_line: None,
                            });
                        }
                        if pb < b_lim.0 - 0.01 || pb > b_lim.1 + 0.01 {
                            modal_errors += 1;
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC03".into(),
                                severity: Severity::Error,
                                rule: "gcode_rotary_limit".into(),
                                program_key: prog_key.clone(),
                                gcode_line: ln,
                                message: format!("Okuma MULTUS B-axis angle PB={pb:.2}deg exceeds b_limits ({:.1}..{:.1}deg).", b_lim.0, b_lim.1),
                                hint: None,
                                setup_index: Some(setup_idx),
                                source_line: None,
                            });
                        }
                        if pc < c_lim.0 - 0.01 || pc > c_lim.1 + 0.01 {
                            modal_errors += 1;
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC03".into(),
                                severity: Severity::Error,
                                rule: "gcode_rotary_limit".into(),
                                program_key: prog_key.clone(),
                                gcode_line: ln,
                                message: format!("Okuma MULTUS C-axis angle PC={pc:.2}deg exceeds c_limits ({:.1}..{:.1}deg).", c_lim.0, c_lim.1),
                                hint: None,
                                setup_index: Some(setup_idx),
                                source_line: None,
                            });
                        }
                        twp_active = true;
                        twp_origin = orig;
                        twp_basis = crate::compiler_millturn::integrex_work_plane_basis(pb, pc);
                        cur_b = pb;
                        cur_c = pc;
                        cur_axis = twp_basis.2;
                        cur_local = [0.0, 0.0, retract_z];
                        okuma_g71_return_z = None;
                        sim_moves.push(Move {
                            kind: "work_plane_on".into(),
                            x: Some(orig[0]),
                            y: Some(orig[1]),
                            z: Some(orig[2]),
                            b: Some(pb),
                            c: Some(pc),
                            tx: Some(cur_axis[0]),
                            ty: Some(cur_axis[1]),
                            tz: Some(cur_axis[2]),
                            meta: json!({
                                "origin": orig,
                                "tilt_b_deg": pb,
                                "rotate_c_deg": pc,
                                "axis": cur_axis,
                                "mt_mode": "mill",
                            }),
                            source_line: ln,
                            setup_title: prog_key.clone(),
                            step_index: cur_step_index,
                            step_title: cur_step_title.clone(),
                            ..Default::default()
                        });
                    } else {
                        twp_active = false;
                        twp_origin = [0.0, 0.0, 0.0];
                        twp_basis = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
                        cur_b = 0.0;
                        cur_c = 0.0;
                        cur_axis = [0.0, 0.0, 1.0];
                        okuma_g71_return_z = None;
                        sim_moves.push(Move {
                            kind: "work_plane_off".into(),
                            source_line: ln,
                            setup_title: prog_key.clone(),
                            step_index: cur_step_index,
                            step_title: cur_step_title.clone(),
                            ..Default::default()
                        });
                    }
                    continue;
                }

                // Okuma M02 program end
                if has_g_code(&codes, "M02") {
                    saw_m02 = true;
                    if twp_active {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_twp_uncancelled".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma program ended (M02) with CALL OO88 3D coordinate conversion still active.".into(),
                            hint: Some("Emit bare CALL OO88 before M02.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    if nurbs_active {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_smoothing_uncancelled".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma program ended (M02) with Super-NURBS G131 still active (missing G130).".into(),
                            hint: Some("Emit G130 before M02.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    if tnrc_active {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_tnrc_uncancelled".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma program ended (M02) with G41/G42 TNRC still active (missing G40).".into(),
                            hint: Some("Emit G40 before M02.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    if h_active {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_g56_uncancelled".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma program ended (M02) with G56 tool length offset still active (missing G53).".into(),
                            hint: Some("Emit G53 before M02.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    if c_axis_engaged {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_c_axis_uncancelled".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma program ended (M02) with C-axis milling mode (M110) still engaged (missing M109).".into(),
                            hint: Some("Cancel C-axis mode with M109 before M02.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    if polar_active {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_polar_uncancelled".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma program ended (M02) with polar coordinate interpolation G12.1 still active (missing G13.1).".into(),
                            hint: Some("Emit G13.1 before M02.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    if matches!(motion_mode, 81 | 83 | 84) {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_canned_cycle_uncancelled".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma program ended (M02) with a canned cycle still active (missing G80).".into(),
                            hint: Some("Emit G80 before M02.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    if turn_spindle_on || live_spindle_on {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_spindle_running_at_end".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma program ended (M02) with turning or live milling spindle still running (missing M05/M12).".into(),
                            hint: Some("Stop spindles with M05 and M12 before M02.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    continue;
                }
            }

            if !is_okuma
                && (has_g_code(&codes, "G55")
                    || has_g_code(&codes, "G56")
                    || has_g_code(&codes, "G57")
                    || has_g_code(&codes, "G58")
                    || has_g_code(&codes, "G59"))
            {
                if in_transfer_block || has_g_code(&codes, "G55") {
                    cur_spindle = "sub".into();
                    in_transfer_block = false;
                }
                continue;
            }
            if !is_okuma && has_g_code(&codes, "G54") {
                continue;
            }
            if !is_okuma && has_g_code(&codes, "G65") {
                continue;
            }
            if has_g_code(&codes, "M00") || has_g_code(&codes, "M01") {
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
                if polar_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_polar_uncancelled".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Switched to turning mode (M202) while polar coordinate interpolation G12.1 is still active (missing G13.1).".into(),
                        hint: Some("Cancel polar mode with G13.1 before M202.".into()),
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
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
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
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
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
                if let Some(&s_val) = words.get(&'S') {
                    if s_val > 0.0 {
                        if is_okuma && s_val > max_machine_rpm + 0.5 {
                            modal_errors += 1;
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC02".into(),
                                severity: Severity::Error,
                                rule: "gcode_spindle_rpm_limit".into(),
                                program_key: prog_key.clone(),
                                gcode_line: ln,
                                message: format!(
                                    "G50 S{s_val:.0} spindle speed clamp exceeds machine limit ({max_machine_rpm:.0} RPM)."
                                ),
                                hint: Some("Reduce G50 S clamp to within machine max_spindle_rpm.".into()),
                                setup_index: Some(setup_idx),
                                source_line: None,
                            });
                        }
                        g50_set = true;
                    }
                }
                continue;
            }
            if has_g_code(&codes, "G96") {
                if in_mill_mode {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_g96_in_mill_mode".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Constant surface speed G96 is forbidden while in C-axis / live-tool milling mode!".into(),
                        hint: Some("Switch back to turning mode (M202 / M109) before commanding G96 CSS.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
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

            // Tool change (M06 in mill mode, or Txxxx / Tttxxoo in turn mode)
            if has_g_code(&codes, "M06") {
                if polar_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_polar_uncancelled".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Tool change M06 commanded while polar coordinate interpolation G12.1 is still active (missing G13.1).".into(),
                        hint: Some("Emit G13.1 before M06.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if twp_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_twp_uncancelled".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: if is_okuma {
                            "Tool change M06 commanded while CALL OO88 3D coordinate conversion is still active.".into()
                        } else {
                            "Tool change M06 commanded while tilted work plane G68.2 is still active.".into()
                        },
                        hint: Some(if is_okuma {
                            "Emit bare CALL OO88 before M06.".into()
                        } else {
                            "Emit G69 before M06.".into()
                        }),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if is_okuma && nurbs_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_smoothing_uncancelled".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Tool change M06 commanded while Super-NURBS G131 is still active (missing G130).".into(),
                        hint: Some("Emit G130 before M06.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if is_okuma && tnrc_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_tnrc_uncancelled".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Tool change M06 commanded while G41/G42 cutter comp is still active (missing G40).".into(),
                        hint: Some("Emit G40 before M06.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if is_okuma {
                    h_active = false;
                    okuma_g71_return_z = None;
                    reported_missing_g56 = false;
                }
                if let Some(&t_num) = words.get(&'T') {
                    let pk = t_num.round() as usize;
                    active_tool = Some(pocket_to_tool.get(&pk).cloned().unwrap_or_else(|| format!("T{pk:02}")));
                    sim_moves.push(Move {
                        kind: "tool_change".into(),
                        tool_name: active_tool.clone(),
                        source_line: ln,
                        setup_title: prog_key.clone(),
                        step_index: cur_step_index,
                        step_title: cur_step_title.clone(),
                        ..Default::default()
                    });
                }
                continue;
            }
            if !in_mill_mode && words.contains_key(&'T') && !has_g_code(&codes, "M06") {
                let safe_env = at_safe_home
                    || cur_dia >= safe_index_x - 0.5
                    || (cur_spindle == "main" && cur_z >= safe_index_z - 0.5)
                    || (cur_spindle == "sub" && cur_z <= sub_safe_index_z + 0.5);
                if !safe_env {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_turret_index".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: format!(
                            "Turning turret tool change commanded inside unsafe envelope (X={cur_dia:.2}mm, Z={cur_z:.2}mm; safe_index X>={safe_index_x:.1}mm or Z>={safe_index_z:.1}mm)."
                        ),
                        hint: Some("Retract to safe_index or machine home (G28 / G30 P1) before indexing turning tools.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if polar_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_polar_uncancelled".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Turning tool change commanded while polar coordinate interpolation G12.1 is still active (missing G13.1).".into(),
                        hint: Some("Emit G13.1 before calling the next turning tool.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if is_okuma {
                    if tnrc_active {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_tnrc_uncancelled".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma turning tool change commanded while G41/G42 TNRC is still active (missing G40).".into(),
                            hint: Some("Emit G40 before calling the next turning tool.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    let t_raw = words[&'T'].round() as i64;
                    let (tnrc_opt, st, off) = decode_okuma_tool_word(t_raw);
                    if tnrc_opt.is_none_or(|tn| tn == 0) || st == 0 || off == 0 {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_invalid_okuma_tool".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: format!(
                                "Okuma turning tool call must use valid 6-digit T<TNRC><Station><Offset> (e.g. T010101), got T{t_raw}."
                            ),
                            hint: Some("Emit 6-digit Okuma turning tool word T010101..T999999.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    active_tool = Some(pocket_to_tool.get(&st).cloned().unwrap_or_else(|| format!("T{st:02}")));
                } else {
                    if tnrc_active {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_tnrc_uncancelled".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Turning tool change commanded while G41/G42 TNRC is still active (missing G40).".into(),
                            hint: Some("Emit G40 before calling the next turning tool.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    let t_raw = words[&'T'].round() as usize;
                    let st = if t_raw >= 100 { t_raw / 100 } else { t_raw };
                    active_tool = Some(pocket_to_tool.get(&st).cloned().unwrap_or_else(|| format!("T{st:02}")));
                }
                sim_moves.push(Move {
                    kind: "tool_change".into(),
                    tool_name: active_tool.clone(),
                    source_line: ln,
                    setup_title: prog_key.clone(),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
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
                if polar_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_polar_uncancelled".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Program ended (M30) with polar coordinate interpolation G12.1 still active (missing G13.1).".into(),
                        hint: Some("Emit G13.1 before M30.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if matches!(motion_mode, 81 | 83 | 84) {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_canned_cycle_uncancelled".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Program ended (M30) with a canned cycle still active (missing G80).".into(),
                        hint: Some("Emit G80 before M30.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if tnrc_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_tnrc_uncancelled".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Program ended (M30) with G41/G42 cutter/nose radius comp still active (missing G40).".into(),
                        hint: Some("Emit G40 before M30.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if turn_spindle_on || live_spindle_on {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_spindle_running_at_end".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Program ended (M30) with turning or live milling spindle still running (missing M05/M305/M205).".into(),
                        hint: Some("Stop all spindles (M05, M305, M205) before M30.".into()),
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
                let ei = *words.get(&'I').unwrap_or(&0.0);
                let ej = *words.get(&'J').unwrap_or(&0.0);
                let ek = *words.get(&'K').unwrap_or(&0.0);
                let (a_deg, b_deg, c_deg) = crate::compiler_mill5::abc_from_euler_zxz(ei, ej, ek);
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
                twp_basis = crate::compiler_mill5::basis_from_euler_zxz(ei, ej, ek);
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
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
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
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    ..Default::default()
                });
                continue;
            }
            if has_g_code(&codes, "G53.1") || has_g_code(&codes, "G49") {
                continue;
            }

            // Threading G92
            if has_g_code(&codes, "G92") {
                if active_feed_mode == Some("mm_min") {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_feed_mode_mismatch".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Threading pass G92 executed in feed-per-minute mode (G98) instead of feed-per-rev (G99).".into(),
                        hint: Some("Restore G99 before threading.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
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
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    ..Default::default()
                });
                continue;
            }

            // Okuma G71: milling return plane (`G71 Z..`) OR turning compound threading (`G71 X.. Z.. H.. F..`)
            if is_okuma && has_g_code(&codes, "G71") {
                if in_mill_mode {
                    if let Some(&ret_z) = words.get(&'Z') {
                        okuma_g71_return_z = Some(ret_z);
                    } else {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_okuma_missing_g71_return".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma milling G71 return-plane block is missing Z<level>.".into(),
                            hint: Some("Emit G71 Z<return_height> before milling canned cycles.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    continue;
                }
                if words.contains_key(&'P') || words.contains_key(&'Q') {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_fanuc_g71_on_okuma".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Fanuc G71 P/Q roughing cycle emitted on Okuma OSP! On Okuma, G71 is compound threading and will crash the machine.".into(),
                        hint: Some("Use explicit turning passes or Okuma LAP G85/G87 for roughing; reserve G71 for threading.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                    continue;
                }
                if active_feed_mode == Some("mm_min") {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_feed_mode_mismatch".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Okuma G71 threading cycle executed in feed-per-minute mode (G94) instead of feed-per-rev (G95).".into(),
                        hint: Some("Restore G95 before Okuma G71 threading.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if g96_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_thread_in_g96".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Okuma G71 threading cycle executed in G96 CSS mode instead of G97 constant RPM!".into(),
                        hint: Some("Switch to G97 fixed RPM before Okuma G71 threading.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                let h_val = words.get(&'H').copied().unwrap_or(0.0);
                let f_val = words.get(&'F').copied().unwrap_or(0.0);
                if h_val <= 0.0 || f_val <= 0.0 {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_invalid_okuma_g71_thread".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Okuma G71 threading block requires positive H (thread height) and F (pitch/lead).".into(),
                        hint: Some("Emit G71 X.. Z.. B60. D.. U.. H.. F.. M32 M73.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                let pass_dia = *words.get(&'X').unwrap_or(&cur_dia);
                let z_end = *words.get(&'Z').unwrap_or(&cur_z);
                let pitch = if f_val > 0.0 { f_val } else { 1.5 };
                retracted_for_spindle_switch = false;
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
                        "major_dia_mm": pass_dia + h_val.max(0.65 * pitch),
                        "pitch_mm": pitch,
                    }),
                    source_line: ln,
                    setup_title: prog_key.clone(),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    ..Default::default()
                });
                continue;
            }

            // Lathe peck drill G74
            if has_g_code(&codes, "G74") {
                if is_okuma {
                    if (!words.contains_key(&'Z') && words.contains_key(&'R')) || words.contains_key(&'Q') {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_fanuc_g74_on_okuma".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Fanuc 2-line G74 R../Q<microns> syntax is invalid on Okuma OSP; use 1-line G74 X0. Z.. D.. L.. F..".into(),
                            hint: Some("Emit single-line Okuma G74 X0. Z<depth> D<peck> L<peck> F<feed>.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                        continue;
                    }
                    let z_end = *words.get(&'Z').unwrap_or(&cur_z);
                    retracted_for_spindle_switch = false;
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
                        step_index: cur_step_index,
                        step_title: cur_step_title.clone(),
                        ..Default::default()
                    });
                    continue;
                }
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
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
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
            else if has_g_code(&codes, "G84") || (is_okuma && (has_g_code(&codes, "G284") || has_g_code(&codes, "G274"))) {
                motion_mode = 84;
            }

            if let Some(&f) = words.get(&'F') {
                cur_feed = f;
            }

            // Okuma B/C rotary brake & limit checks on positioning blocks (`G00 B.. C..`)
            if is_okuma {
                if words.contains_key(&'C') && c_axis_clamped {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_rotary_move_while_clamped".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "C-axis rotary motion commanded while C-axis brake (M147) is clamped (missing M146).".into(),
                        hint: Some("Unclamp C-axis brake with M146 before commanding C-axis rotation.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if let Some(&b_deg) = words.get(&'B') {
                    if b_deg < b_lim.0 - 0.01 || b_deg > b_lim.1 + 0.01 {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC03".into(),
                            severity: Severity::Error,
                            rule: "gcode_rotary_limit".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: format!("Okuma MULTUS B-axis angle B={b_deg:.2}deg exceeds b_limits ({:.1}..{:.1}deg).", b_lim.0, b_lim.1),
                            hint: None,
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    cur_b = b_deg;
                }
                if let Some(&c_deg) = words.get(&'C') {
                    if c_deg < c_lim.0 - 0.01 || c_deg > c_lim.1 + 0.01 {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC03".into(),
                            severity: Severity::Error,
                            rule: "gcode_rotary_limit".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: format!("Okuma MULTUS C-axis angle C={c_deg:.2}deg exceeds c_limits ({:.1}..{:.1}deg).", c_lim.0, c_lim.1),
                            hint: None,
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    cur_c = c_deg;
                }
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

            // Skip pure G43 H.. Z.. tool length pickup (Mazak)
            if has_g_code(&codes, "G43") {
                let nx = *words.get(&'X').unwrap_or(&cur_local[0]);
                let ny = *words.get(&'Y').unwrap_or(&cur_local[1]);
                let nz = *words.get(&'Z').unwrap_or(&cur_local[2]);
                cur_local = [nx, ny, nz];
                continue;
            }

            if in_mill_mode {
                if is_okuma && motion_mode != 0 {
                    retracted_for_spindle_switch = false;
                    if !saw_g15_wcs && !reported_missing_g15 {
                        reported_missing_g15 = true;
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_missing_g15_wcs".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma milling cut executed without prior G15 H<n> work coordinate system.".into(),
                            hint: Some("Emit G15 H1 (main) or G15 H2 (sub) before milling.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    if !h_active && !reported_missing_g56 {
                        reported_missing_g56 = true;
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_missing_g56".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma milling cut executed without active G56 H<n> tool length offset.".into(),
                            hint: Some("Activate tool length offset with G56 H<n> Z.. before cutting.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    if matches!(motion_mode, 81 | 83 | 84) {
                        if okuma_g71_return_z.is_none() {
                            modal_errors += 1;
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC02".into(),
                                severity: Severity::Error,
                                rule: "gcode_okuma_missing_g71_return".into(),
                                program_key: prog_key.clone(),
                                gcode_line: ln,
                                message: "Okuma milling canned cycle executed without prior G71 Z<level> return plane.".into(),
                                hint: Some("Emit G71 Z<return_height> before G81/G83/G284.".into()),
                                setup_index: Some(setup_idx),
                                source_line: None,
                            });
                        }
                        if nurbs_active {
                            modal_errors += 1;
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC02".into(),
                                severity: Severity::Error,
                                rule: "gcode_smoothing_uncancelled".into(),
                                program_key: prog_key.clone(),
                                gcode_line: ln,
                                message: "Okuma canned cycle executed while Super-NURBS G131 is active (missing G130).".into(),
                                hint: Some("Cancel Super-NURBS with G130 before canned cycles.".into()),
                                setup_index: Some(setup_idx),
                                source_line: None,
                            });
                        }
                        if motion_mode == 84 && cur_feed <= 0.0 {
                            modal_errors += 1;
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC02".into(),
                                severity: Severity::Error,
                                rule: "gcode_invalid_tap_feed".into(),
                                program_key: prog_key.clone(),
                                gcode_line: ln,
                                message: "Okuma G284 synchronized tapping requires positive F feed rate.".into(),
                                hint: None,
                                setup_index: Some(setup_idx),
                                source_line: None,
                            });
                        }
                    }
                }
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
                    let gc_local = if words.contains_key(&'I') || words.contains_key(&'J') {
                        let ii = *words.get(&'I').unwrap_or(&0.0);
                        let jj = *words.get(&'J').unwrap_or(&0.0);
                        Some([cur_local[0] + ii, cur_local[1] + jj, cur_local[2]])
                    } else if let Some(&r_raw) = words.get(&'R') {
                        let dx = nx - cur_local[0];
                        let dy = ny - cur_local[1];
                        let chord = dx.hypot(dy);
                        if chord > 1e-5 {
                            let r_eff = r_raw.abs().max(chord * 0.5);
                            let h = (r_eff * r_eff - 0.25 * chord * chord).max(0.0).sqrt();
                            let cw = motion_mode == 2;
                            let left_c = (!cw && r_raw > 0.0) || (cw && r_raw < 0.0);
                            let sign = if left_c { 1.0 } else { -1.0 };
                            let cx_a = 0.5 * (cur_local[0] + nx) - sign * (dy / chord) * h;
                            let cy_a = 0.5 * (cur_local[1] + ny) + sign * (dx / chord) * h;
                            Some([cx_a, cy_a, cur_local[2]])
                        } else {
                            None
                        }
                    } else {
                        None
                    };
                    if let Some(lc) = gc_local {
                        let gc = to_global(twp_active, twp_origin, twp_basis, lc);
                        meta.insert("arc_center".into(), json!(gc));
                    }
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
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    op_kind: kind.to_string(),
                    source_line: ln,
                    ..Default::default()
                });
                if matches!(kind, "linear" | "arc_cw" | "arc_ccw" | "cycle_drill" | "cycle_peck" | "cycle_tap") {
                    replayed_endpoints.push((ln, kind.to_string(), g, active_feed_mode));
                }
                cur_local = [nx, ny, post_lz];
                at_safe_home = false;
            } else {
                // Turning mode block
                if motion_mode != 0 && active_feed_mode == Some("mm_rev") && cur_feed > 10.0 {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_feed_mode_mismatch".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: format!(
                            "Mill-turn turning cut commands F{cur_feed:.3} while feed-per-rev ({}) is active!",
                            if is_okuma { "G95" } else { "G99" }
                        ),
                        hint: Some("Emit G98 (Mazak) or G94 (Okuma) for mm/min turning feeds, then restore G99/G95.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if is_okuma && motion_mode != 0 {
                    retracted_for_spindle_switch = false;
                    if spindle_mode_g.is_none() && !reported_missing_spindle_mode {
                        reported_missing_spindle_mode = true;
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_missing_spindle_mode".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma turning cut executed before G140/G141 spindle mode selection.".into(),
                            hint: Some("Emit G140 (main spindle) or G141 (sub-spindle) before turning.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    if motion_mode == 84 && g96_active {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_tap_in_g96".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma centerline tapping (G284/G84) executed in G96 CSS mode instead of G97 constant RPM.".into(),
                            hint: Some("Switch to G97 fixed RPM before tapping.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                }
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
                        step_index: cur_step_index,
                        step_title: cur_step_title.clone(),
                        ..Default::default()
                    });
                } else {
                    let kind = match motion_mode {
                        0 => "rapid",
                        1 => "linear",
                        2 => "arc_cw",
                        3 => "arc_ccw",
                        84 => "cycle_tap",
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
                    } else if motion_mode == 84 {
                        "tap"
                    } else if tool_type == "bar_stop" {
                        "bar_stop"
                    } else if tool_type == "id_bore" {
                        "bore_finish"
                    } else if matches!(tool_type, "od_groove" | "id_groove" | "face_groove") {
                        "groove"
                    } else if tool_type == "part_off" {
                        "part_off"
                    } else if (next_z - cur_z).abs() < 0.05 && next_dia < cur_dia - 0.1 && next_dia <= 0.5 {
                        if cur_spindle == "sub" { "back_face" } else { "face" }
                    } else {
                        "turn_finish"
                    };
                    let g = [next_dia * 0.5, 0.0, next_z];
                    let mut mv_meta = json!({ "mt_turn": true, "mt_mode": "turn", "spindle": cur_spindle });
                    if tool_type == "bar_stop" {
                        mv_meta["bar_stop"] = json!(true);
                    }
                    if tnrc_active {
                        mv_meta["comp_mode"] = json!("controller");
                    }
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
                        meta: mv_meta,
                        source_line: ln,
                        setup_title: prog_key.clone(),
                        step_index: cur_step_index,
                        step_title: cur_step_title.clone(),
                        ..Default::default()
                    });
                    if !in_transfer_block && matches!(kind, "linear" | "arc_cw" | "arc_ccw" | "cycle_tap") {
                        replayed_endpoints.push((ln, kind.to_string(), g, active_feed_mode));
                    }
                }
                cur_dia = next_dia;
                cur_z = next_z;
                at_safe_home = false;
            }
        }

        if is_okuma {
            if !saw_okuma_header {
                modal_errors += 1;
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC01".into(),
                    severity: Severity::Error,
                    rule: "gcode_missing_okuma_header".into(),
                    program_key: prog_key.clone(),
                    gcode_line: 1,
                    message: "Okuma OSP mill-turn NC program missing $<NAME>.MIN% header.".into(),
                    hint: Some("Start Okuma OSP .MIN programs with $<NAME>.MIN%.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if !saw_m02 {
                modal_errors += 1;
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC01".into(),
                    severity: Severity::Error,
                    rule: "gcode_missing_m02".into(),
                    program_key: prog_key.clone(),
                    gcode_line: raw_lines.len().max(1),
                    message: "Okuma OSP mill-turn NC program missing M02 program end.".into(),
                    hint: Some("End Okuma OSP programs with M02 followed by %.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
        } else if !saw_m30 {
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
            let mut expected: Vec<(usize, &str, [f64; 3], Option<&'static str>)> = Vec::new();
            let mut exp_mill = false;
            let mut emx: Option<String> = None;
            let mut emy: Option<String> = None;
            let mut emz: Option<String> = None;
            for m in &sp.moves {
                match m.kind.as_str() {
                    "mode_turn" => { exp_mill = false; emx = None; emy = None; emz = None; }
                    "mode_mill" => { exp_mill = true; emx = None; emy = None; emz = None; }
                    "tool_change" | "work_plane_on" | "work_plane_off" | "part_transfer" | "cycle_thread"
                    | "pause" | "operator_stop" | "optional_stop" | "probe_datum_z" | "probe_datum_c"
                    | "check_tool" => {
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
                        let has_comp_word = m.meta.get("tnrc").and_then(|v| v.as_str()).is_some()
                            || m.meta.get("crc").and_then(|v| v.as_str()).is_some();
                        let changed = if exp_mill {
                            let fx = m.meta["local_x"].as_f64().or(m.x).map(fmt_modal);
                            let fy = m.meta["local_y"].as_f64().or(m.y).map(fmt_modal);
                            let fz = m.meta["local_z"].as_f64().or(m.z).map(fmt_modal);
                            let c = has_comp_word
                                || fx.as_ref().is_some_and(|s| emx.as_deref() != Some(s.as_str()))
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
                            let c = has_comp_word
                                || fx.as_ref().is_some_and(|s| emx.as_deref() != Some(s.as_str()))
                                || fz.as_ref().is_some_and(|s| emz.as_deref() != Some(s.as_str()));
                            if c {
                                if let Some(s) = fx { emx = Some(s); }
                                if let Some(s) = fz { emz = Some(s); }
                            }
                            c
                        };
                        if changed {
                            if let (Some(x), Some(y), Some(z)) = (m.x, m.y, m.z) {
                                let exp_fm = match m.feed_mode.as_deref() {
                                    Some("mm_min") => Some("mm_min"),
                                    Some("mm_rev") => Some("mm_rev"),
                                    _ => None,
                                };
                                expected.push((m.source_line, m.kind.as_str(), [x, y, z], exp_fm));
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
                            let exp_fm = match m.feed_mode.as_deref() {
                                Some("mm_min") => Some("mm_min"),
                                Some("mm_rev") => Some("mm_rev"),
                                _ => None,
                            };
                            expected.push((m.source_line, m.kind.as_str(), [x, y, z], exp_fm));
                        }
                    }
                    "cycle_drill" | "cycle_peck" | "cycle_tap" => {
                        emx = None; emy = None; emz = None;
                        if exp_mill {
                            if let (Some(x), Some(y), Some(z)) = (m.x, m.y, m.z) {
                                expected.push((m.source_line, m.kind.as_str(), [x, y, z], Some("mm_min")));
                            }
                        } else if m.kind == "cycle_tap" {
                            if let (Some(x), Some(y), Some(z)) = (m.x, m.y, m.z) {
                                expected.push((m.source_line, "cycle_tap", [x, y, z], Some("mm_rev")));
                            }
                        } else if m.kind == "cycle_drill" && m.meta["peck_mm"].as_f64().unwrap_or(0.0) <= 0.0 {
                            // Centerline non-peck turning drill emits G01 Z.. F.. + G00 Z..
                            if let (Some(x), Some(y), Some(z)) = (m.x, m.y, m.z) {
                                let exp_fm = match m.feed_mode.as_deref() {
                                    Some("mm_min") => Some("mm_min"),
                                    Some("mm_rev") => Some("mm_rev"),
                                    _ => None,
                                };
                                expected.push((m.source_line, "linear", [x, y, z], exp_fm));
                            }
                        }
                    }
                    _ => {}
                }
            }

            let n_cmp = expected.len().min(replayed_endpoints.len());
            let mut reported = 0usize;
            for k in 0..n_cmp {
                let (src_ln, ek, ep, efm) = expected[k];
                let (gc_ln, ref ak, ap, afm) = replayed_endpoints[k];
                if let (Some(e), Some(a)) = (efm, afm) {
                    if e != a && reported < 5 {
                        reported += 1;
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_feed_mode_mismatch".into(),
                            program_key: prog_key.clone(),
                            gcode_line: gc_ln,
                            message: format!(
                                "Mill-turn feed mode mismatch at cut #{}: G-code active mode is '{a}', expected '{e}'.",
                                k + 1
                            ),
                            hint: Some("Ensure G98/G99 (Mazak) or G94/G95 (Okuma) matches programmed feed units.".into()),
                            setup_index: Some(setup_idx),
                            source_line: Some(src_ln),
                        });
                    }
                }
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
                if d > COMPARE_TOL_MM && all_divergences.len() < MAX_COMPARE_DIVERGENCES {
                    all_divergences.push(GcodeDivergence {
                        setup_index: setup_idx,
                        program_key: prog_key.clone(),
                        gcode_line: gc_ln,
                        position_xyz: [r3(ap[0]), r3(ap[1]), r3(ap[2])],
                        deviation_mm: r3(d),
                        reason: format!("Mill-turn endpoint diverged by {:.3}mm", d),
                    });
                }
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

        for mv in &mut sim_moves {
            if mv.gcode_line.is_none() && mv.source_line > 0 {
                mv.gcode_line = Some(mv.source_line);
            }
        }
        let replayed_count = sim_moves.len();
        let plan_cutting_segments = setup_plan.map(count_plan_cutting_moves).unwrap_or(0);
        let gcode_cutting_segments = sim_moves
            .iter()
            .filter(|m| is_cutting_move_kind(&m.kind))
            .count();
        total_replayed_moves += replayed_count;
        global_max_dev = global_max_dev.max(prog_max_dev);
        setup_max_dev
            .entry(setup_idx)
            .and_modify(|v| *v = v.max(prog_max_dev))
            .or_insert(prog_max_dev);
        *setup_eq_errors.entry(setup_idx).or_insert(0) += eq_errors;

        replayed_setups.push(SetupMotion {
            index: setup_idx,
            title: setup_plan.map(|s| s.title.clone()).unwrap_or_else(|| prog_key.clone()),
            orientation: setup_plan.map(|s| s.orientation.clone()).unwrap_or_else(|| "Z".into()),
            work_offset: setup_plan.map(|s| s.work_offset.clone()).unwrap_or_else(|| "G54".into()),
            work_offsets: Vec::new(),
            station_order: None,
            g52_shift: None,
            datum_comments: Vec::new(),
            soft_jaw: None,
            flipped: false,
            setup_pause: None,
            engagement_opt: None,
            moves: sim_moves,
        });

        let setup_has_divs = all_divergences.iter().any(|d| d.setup_index == setup_idx);
        programs.push(GcodeProgramSummary {
            program_key: prog_key.clone(),
            kind: "mill_turn".into(),
            setup_index: Some(setup_idx),
            ok: modal_errors == 0 && eq_errors == 0,
            total_lines: raw_lines.len(),
            replayed_moves: replayed_count,
            modal_errors,
            equivalence_errors: eq_errors,
            sim_collisions: 0,
            part_gouges: 0,
            max_deviation_mm: (prog_max_dev * 10000.0).round() / 10000.0,
            plan_cutting_segments,
            gcode_cutting_segments,
            matched: eq_errors == 0 && prog_max_dev <= COMPARE_TOL_MM && !setup_has_divs,
        });
    }

    let replay_plan = MotionPlan {
        program_name: plan.program_name.clone(),
        flavor: prog.flavor.clone(),
        material: prog.material.clone(),
        tools_used: plan.tools_used.clone(),
        tools_declared: plan.tools_declared.clone(),
        tool_declared_slots: plan.tool_declared_slots.clone(),
        setups: replayed_setups,
    };
    let mut gc_sim = plan_sim
        .and_then(|ps| {
            super::fast_sim::try_build_fast_millturn_gcode_simulation(
                prog,
                plan,
                &replay_plan,
                ps,
                gcode,
                resolution,
                &programs,
                &issues,
                &all_divergences,
                global_max_dev,
                false,
                false,
            )
        })
        .unwrap_or_else(|| simulate_program_with_resolution(prog, &replay_plan, resolution));
    prepare_gcode_simulation(&mut gc_sim, gcode, &setup_key_by_idx);
    for s in &gc_sim.setups {
        let gc_cuts = s.segments.iter().filter(|seg| is_cutting_seg_kind(&seg.kind)).count();
        let pk = setup_key_by_idx
            .get(&s.setup_index)
            .cloned()
            .unwrap_or_else(|| format!("setup_{}", s.setup_index));
        if let Some(ps) = programs.iter_mut().find(|p| p.program_key == pk) {
            ps.gcode_cutting_segments = gc_cuts;
        }
    }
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

    let compare = Some(build_compare_summary(
        plan,
        Some(&gc_sim),
        &setup_key_by_idx,
        &setup_max_dev,
        &setup_eq_errors,
        all_divergences,
    ));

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
        unchecked_explicit_steps: 0,
        programs,
        issues,
        gouges: Vec::new(),
        compare,
        gcode_simulation: Some(gc_sim),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::machines::{
        resolve_machine, validate_machine_profile, CertificationTier, ControllerDialect,
    };
    use crate::{compile_program_full, validate_source};
    use std::path::PathBuf;

    fn read_drive_hub_example() -> String {
        let p = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("examples")
            .join("drive_hub_integrex_i200st.cnc");
        std::fs::read_to_string(p).expect("read drive_hub_integrex_i200st.cnc")
    }

    #[test]
    fn okuma_multus_u3000_profile_specs_and_drive_hub_end_to_end_verified() {
        let profile = resolve_machine("okuma_multus_u3000")
            .expect("okuma_multus_u3000 must be registered in built-in catalog");
        assert!(
            validate_machine_profile(&profile).is_ok(),
            "okuma_multus_u3000 failed profile validation: {:?}",
            validate_machine_profile(&profile)
        );
        assert_eq!(profile.dialect, ControllerDialect::OkumaOsp);
        assert_eq!(profile.file_extension(), ".min");
        assert_eq!(profile.flavor, "mill_turn");
        assert_eq!(profile.kinematics.archetype, "mill_turn_bc");
        assert_eq!(profile.certification, CertificationTier::ControllerVerified);
        assert_eq!(profile.kinematics.x_travel_mm, 645.0);
        assert_eq!(profile.kinematics.y_travel_mm, 250.0);
        assert_eq!(profile.kinematics.z_travel_mm, 1100.0);
        assert_eq!(profile.kinematics.b_limits_deg, Some([-30.0, 210.0]));
        assert_eq!(profile.kinematics.c_limits_deg, Some([-360.0, 360.0]));
        assert!(profile.kinematics.has_sub_spindle);

        let src = read_drive_hub_example();
        let res = compile_program_full(
            &src,
            Some("okuma_multus_u3000"),
            None,
            None,
            Some(true),
            Some("standard"),
        );
        assert!(
            res.ok,
            "drive_hub_integrex_i200st.cnc failed on okuma_multus_u3000:\n{}",
            res.validation.format_human()
        );
        let sim = res.simulation.as_ref().expect("simulation missing");
        assert_eq!(
            sim.collision_count, 0,
            "okuma_multus_u3000 simulation had collisions: {:?}",
            sim.collisions
        );
        let gcv = res
            .gcode_verification
            .as_ref()
            .expect("gcode_verification missing");
        assert!(
            gcv.ok,
            "okuma_multus_u3000 gcode_verification failed: {:?}",
            gcv.issues
        );
        assert_eq!(gcv.error_count, 0);
        assert_eq!(gcv.sim_collisions_total, 0);
        assert_eq!(gcv.part_gouges_total, 0);
        assert!(gcv.total_replayed_moves > 100);
        assert!(
            gcv.max_deviation_mm <= 0.005,
            "max deviation too large: {}",
            gcv.max_deviation_mm
        );

        let nc = match res.gcode.as_ref().expect("gcode missing") {
            CompiledGcode::Setups(m) => m.get("setup_1").expect("setup_1 missing").clone(),
            CompiledGcode::Single(s) => s.clone(),
        };

        // Verify authentic Okuma OSP-P300SA / P500 mill-turn dialect idioms
        let first_line = nc.lines().next().unwrap_or("");
        assert!(
            first_line.starts_with('$') && first_line.ends_with(".MIN%"),
            "Expected $...MIN% Okuma header, got: {first_line}"
        );
        assert!(nc.contains("G140"), "Missing G140 main spindle selection");
        assert!(nc.contains("G141"), "Missing G141 sub-spindle selection");
        assert!(nc.contains("T010101"), "Missing 6-digit Okuma turning tool T010101");
        assert!(nc.contains("G15 H1"), "Missing Okuma WCS G15 H1");
        assert!(nc.contains("G15 H2"), "Missing Okuma sub-spindle WCS G15 H2");
        assert!(nc.contains("G56 H"), "Missing Okuma Z tool length offset G56 H..");
        assert!(nc.contains("G53"), "Missing Okuma G53 tool length cancel");
        assert!(nc.contains("G50 S3000"), "Missing G50 speed clamp");
        assert!(nc.contains("G96 S"), "Missing G96 CSS");
        assert!(nc.contains("G97 S"), "Missing G97 constant RPM");
        assert!(
            nc.contains("G71 X") && nc.contains("B60.") && nc.contains("M32 M73"),
            "Missing Okuma G71 compound threading cycle"
        );
        assert!(nc.contains("M110"), "Missing M110 C-axis engage");
        assert!(nc.contains("M146") && nc.contains("M147"), "Missing C-axis clamp/unclamp M146/M147");
        assert!(nc.contains("G00 B90. C0."), "Missing B/C rotary tilt index");
        assert!(
            nc.contains("CALL OO88 PX=") && nc.contains("PB=90.") && nc.contains("PC=0."),
            "Missing CALL OO88 3D coordinate conversion"
        );
        assert!(nc.contains("M109"), "Missing M109 C-axis cancel");
        assert!(nc.contains("G71 Z"), "Missing Okuma G71 Z return plane for milling canned cycles");
        assert!(nc.contains("\nM02\n"), "Missing Okuma M02 program end");

        // Ensure zero Fanuc/Mazak leaks
        assert!(!nc.contains("\nM30\n"), "Unexpected M30 in Okuma OSP output");
        assert!(!nc.contains("G43 "), "Unexpected Fanuc G43 in Okuma OSP output");
        assert!(!nc.contains("\nG49\n"), "Unexpected Fanuc G49 in Okuma OSP output");
        assert!(!nc.contains("\nG54\n"), "Unexpected Fanuc G54 in Okuma OSP output");
        assert!(!nc.contains("G68.2"), "Unexpected Mazak/Fanuc G68.2 in Okuma OSP output");
        assert!(!nc.contains("M29 "), "Unexpected Fanuc M29 in Okuma OSP output");
    }

    #[test]
    fn okuma_multus_u3000_defect_injection_catches_all_modal_and_safety_violations() {
        let src = read_drive_hub_example();
        let (_, exp_opt) = validate_source(&src);
        let exp = exp_opt.expect("expand drive hub");
        let (opt_prog, _) = crate::optimizer::optimize_program(&exp, Some(true));
        let plan = crate::compiler_millturn::compile_millturn(&opt_prog);
        let (nc_map, _) =
            crate::post_millturn::post_millturn(&plan, "okuma_multus_u3000", None, 1001)
                .expect("post okuma_multus_u3000");
        let base_nc = nc_map.get("setup_1").expect("setup_1").clone();

        let verify_mutated = |mutated: String| {
            let mut m = BTreeMap::new();
            m.insert("setup_1".into(), mutated);
            verify_millturn_gcode(
                &opt_prog,
                &plan,
                &CompiledGcode::Setups(m),
                "okuma_multus_u3000",
                None,
                SimResolution::Standard,
            )
        };

        // 1. Missing $...MIN% header -> CNC-GC01
        let no_hdr = base_nc
            .lines()
            .skip(1)
            .collect::<Vec<_>>()
            .join("\n")
            + "\n";
        let rep = verify_mutated(no_hdr);
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC01" && i.rule == "gcode_missing_okuma_header"),
            "Expected missing Okuma header error, got: {:?}",
            rep.issues
        );

        // 2. Missing M02 footer -> CNC-GC01
        let no_m02 = base_nc.replace("\nM02\n", "\n");
        let rep = verify_mutated(no_m02);
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC01" && i.rule == "gcode_missing_m02"),
            "Expected missing M02 error, got: {:?}",
            rep.issues
        );

        // 3. G96 CSS without prior G50 S clamp -> CNC-GC02
        let no_g50 = base_nc.replace("G50 S3000\n", "");
        let rep = verify_mutated(no_g50);
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_g96_without_g50"),
            "Expected G96 without G50 error, got: {:?}",
            rep.issues
        );

        // 4. Okuma G71 threading executed in G96 CSS instead of G97 -> CNC-GC02
        let g71_in_g96 = base_nc.replacen("G97 S900 M03", "G96 S180 M03", 1);
        let rep = verify_mutated(g71_in_g96);
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_thread_in_g96"),
            "Expected G71 in G96 error, got: {:?}",
            rep.issues
        );

        // 5. Fanuc G71 P/Q roughing syntax leaked onto Okuma -> CNC-GC02
        let fanuc_g71 = base_nc.replacen("G18 G95 (OKUMA TURNING MODE)\n", "G18 G95 (OKUMA TURNING MODE)\nG71 P100 Q200 U0.4 W0.1 D2. F0.25\n", 1);
        let rep = verify_mutated(fanuc_g71);
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_fanuc_g71_on_okuma"),
            "Expected Fanuc G71 P/Q error on Okuma, got: {:?}",
            rep.issues
        );

        // 6. G141 sub-spindle switch while G42 TNRC active -> CNC-GC02
        let g141_with_g42 = base_nc.replacen("G40\nG141", "G42\nG141", 1);
        let rep = verify_mutated(g141_with_g42);
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_g140_g141_unsafe_switch"),
            "Expected G141 with G42 active error, got: {:?}",
            rep.issues
        );

        // 7. Invalid non-6-digit turning tool word (T01 instead of T010101) -> CNC-GC02
        let bad_tool = base_nc.replacen("T010101", "T01", 1);
        let rep = verify_mutated(bad_tool);
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_invalid_okuma_tool"),
            "Expected invalid 6-digit Okuma tool error, got: {:?}",
            rep.issues
        );

        // 8. Missing G56 H.. before milling cut -> CNC-GC02
        let no_g56 = base_nc.replacen("G56 H06 Z25.\n", "", 1);
        let rep = verify_mutated(no_g56);
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_missing_g56"),
            "Expected missing G56 H error, got: {:?}",
            rep.issues
        );

        // 9. Missing G15 H.. WCS -> CNC-GC02
        let no_g15 = base_nc
            .replace("G15 H1 (OKUMA WORK COORDINATE SYSTEM 1)\n", "")
            .replace("G15 H1\n", "")
            .replace("G15 H2 (SUB-SPINDLE WORK COORDINATE SYSTEM 2)\n", "")
            .replace("G15 H2\n", "");
        let rep = verify_mutated(no_g15);
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_missing_g15_wcs"),
            "Expected missing G15 H WCS error, got: {:?}",
            rep.issues
        );

        // 10. Fanuc G54 WCS or G43 TLO leaked onto Okuma -> CNC-GC02
        let fanuc_leak = base_nc.replacen("G15 H1 (OKUMA WORK COORDINATE SYSTEM 1)\n", "G54\nG43 H01\nG15 H1\n", 1);
        let rep = verify_mutated(fanuc_leak);
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_fanuc_wcs_on_okuma"),
            "Expected Fanuc G54 WCS error on Okuma, got: {:?}",
            rep.issues
        );
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_fanuc_tlo_on_okuma"),
            "Expected Fanuc G43 TLO error on Okuma, got: {:?}",
            rep.issues
        );

        // 11. Uncancelled CALL OO88 at M06 -> CNC-GC02
        let uncancelled_oo88 = base_nc.replacen("CALL OO88 (CANCEL 3D COORDINATE CONVERSION)\n", "", 1);
        let rep = verify_mutated(uncancelled_oo88);
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_twp_uncancelled"),
            "Expected uncancelled CALL OO88 error, got: {:?}",
            rep.issues
        );

        // 12. C-axis motion while M147 brake clamped -> CNC-GC02
        let c_clamped = base_nc.replacen("M147 (CLAMP C-AXIS BRAKE)\n", "M147 (CLAMP C-AXIS BRAKE)\nG00 C90.\n", 1);
        let rep = verify_mutated(c_clamped);
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_rotary_move_while_clamped"),
            "Expected C-axis clamped move error, got: {:?}",
            rep.issues
        );

        // 13. B-axis rotary limit violation -> CNC-GC03
        let bad_b = base_nc.replacen("PB=90.", "PB=250.", 1);
        let rep = verify_mutated(bad_b);
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC03" && i.rule == "gcode_rotary_limit"),
            "Expected B-axis rotary limit error, got: {:?}",
            rep.issues
        );

        // 14. Milling canned cycle without prior G71 Z return plane -> CNC-GC02
        let no_g71_ret = base_nc.replacen("G71 Z12. (OKUMA RETURN PLANE)\n", "", 1);
        let rep = verify_mutated(no_g71_ret);
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_okuma_missing_g71_return"),
            "Expected missing G71 Z return plane error, got: {:?}",
            rep.issues
        );

        // 15. Sub-spindle clamp M248 without prior M151 sync -> CNC-GC02
        let no_sync = base_nc.replace("M151 (SYNCHRONIZE MAIN AND SUB-SPINDLE PHASE/SPEED)\n", "");
        let rep = verify_mutated(no_sync);
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_transfer_without_sync"),
            "Expected M248 without M151 sync error, got: {:?}",
            rep.issues
        );

        // 16. G141 sub-spindle switch without prior G30 P1 safe retract -> CNC-GC02
        let no_retract_switch = base_nc.replace("G30 P1 (SAFE RETRACT BEFORE G141 SPINDLE SWITCH)\n", "");
        let rep = verify_mutated(no_retract_switch);
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_g140_g141_no_retract"),
            "Expected G141 without G30 P1 retract error, got: {:?}",
            rep.issues
        );

        // 17. Fanuc M29 injected or Super-NURBS G131 left active at M02 -> CNC-GC02
        let m29_and_nurbs = base_nc
            .replacen("G83 X", "M29 S600\nG83 X", 1)
            .replacen("G130 (SUPER-NURBS OFF)\n", "G131 E0.01\n", 1);
        let rep = verify_mutated(m29_and_nurbs);
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_m29_on_okuma"),
            "Expected M29 forbidden on Okuma error, got: {:?}",
            rep.issues
        );
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_smoothing_uncancelled"),
            "Expected uncancelled G131 Super-NURBS error, got: {:?}",
            rep.issues
        );
    }

    #[test]
    fn okuma_multus_u3000_rigid_tap_g284_and_mazak_i300s_preserved() {
        // Verify Mazak INTEGREX i-300S SmoothX remains 100% clean and verified
        let hub_src = read_drive_hub_example();
        let m_res = compile_program_full(
            &hub_src,
            Some("mazak_integrex_i300s_smoothx"),
            None,
            None,
            Some(true),
            Some("standard"),
        );
        assert!(m_res.ok, "mazak_integrex_i300s_smoothx failed: {}", m_res.validation.format_human());
        let m_gcv = m_res.gcode_verification.as_ref().expect("gcv");
        assert!(m_gcv.ok && m_gcv.sim_collisions_total == 0 && m_gcv.part_gouges_total == 0);

        // Verify Okuma MULTUS U3000 B0 milling rigid tapping emits G71 Z.. + G284 ... M53 + G80 (no M29)
        let tap_src = r#"clearnc v1
program "Okuma_MULTUS_Tap_Check" {
  flavor:   mill_turn
  units:    metric
  material: "6061-T6 Aluminum"
}
machine {
  kinematics:           integrex_mill_turn_bc
  b_limits:             -30deg..210deg
  c_limits:             -360deg..360deg
  has_sub_spindle:      true
  clearance_sphere_rad: 180mm
}
stock { form: round_bar, dia: 50mm, stick_out: 80mm }
tools {
  tool od_rough { type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm, hand: right }
  tool d5       { type: twist_drill, dia: 5mm, flute_len: 25mm, reach: 38mm, max_depth: 28mm, holder_dia: 26mm, holder_len: 36mm }
  tool tap_m6   { type: rigid_tap, spec: "M6x1.0", lead_threads: 2.5, flute_len: 22mm, reach: 38mm, max_depth: 22mm, holder_dia: 26mm, holder_len: 36mm }
}
setup "Op 1 Front Tap" {
  workholding { main_chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -70mm, sub_spindle: true, sub_jaw_face_z: 120mm }
  datum { work_offset: G54 }
  safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, retract_z: 25mm, max_spindle: 3000 rpm, jaw_margin: 3mm, cut_direction: climb }
  step "Face" {
    face { tool: od_rough, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 200 m/min, feed: 0.2 mm/rev, coolant: flood }
  }
  step "B0 Drill and Tap" {
    work_plane "Front_B0" (tilt_b: 0deg, rotate_c: 0deg, origin: (0mm, 0mm, 0mm)) {
      drill { tool: d5, at: [(10mm, 0mm)], z_top: 0mm, depth: 14mm, peck: 4mm, speed: 3500 rpm, feed: 300 mm/min, coolant: flood }
      tap   { tool: tap_m6, at: [(10mm, 0mm)], z_top: 0mm, depth: 10mm, speed: 600 rpm, coolant: flood }
    }
  }
}
"#;
        let res = compile_program_full(
            tap_src,
            Some("okuma_multus_u3000"),
            None,
            None,
            Some(true),
            Some("standard"),
        );
        assert!(res.ok, "Okuma MULTUS tap check failed:\n{}", res.validation.format_human());
        let gcv = res.gcode_verification.as_ref().expect("gcv");
        assert!(gcv.ok, "Okuma MULTUS tap gcode_verify failed: {:?}", gcv.issues);
        assert_eq!(gcv.sim_collisions_total, 0);
        assert_eq!(gcv.part_gouges_total, 0);
        let nc = match res.gcode.as_ref().expect("gcode") {
            CompiledGcode::Setups(m) => m.get("setup_1").expect("setup_1").clone(),
            CompiledGcode::Single(s) => s.clone(),
        };
        assert!(nc.contains("G71 Z"), "Expected G71 Z return plane before G284");
        assert!(nc.contains("G284 X10. Y0. Z-10."), "Expected Okuma G284 rigid tap cycle");
        assert!(!nc.contains("M29"), "Must not emit Fanuc M29 on Okuma OSP");
    }

    #[test]
    fn defect_millturn_g96_in_mill_mode_polar_turret_and_m30_cleanliness_rejected() {
        let src = read_drive_hub_example();
        let res = compile_program_full(
            &src,
            Some("mazak_integrex_i200st"),
            None,
            None,
            Some(true),
            Some("standard"),
        );
        assert!(res.ok, "drive_hub compile failed");
        let (_, exp_opt) = crate::validate_source_for_controller(&src, Some("mazak_integrex_i200st"));
        let exp = exp_opt.expect("expanded");
        let plan = res.motion_plan.as_ref().expect("plan");
        let base_nc = match res.gcode.as_ref().expect("gcode") {
            CompiledGcode::Setups(m) => m.get("setup_1").expect("setup_1").clone(),
            CompiledGcode::Single(s) => s.clone(),
        };

        let verify_nc = |nc: String| {
            let mut map = BTreeMap::new();
            map.insert("setup_1".to_string(), nc);
            verify_millturn_gcode(
                &exp,
                plan,
                &CompiledGcode::Setups(map),
                "mazak_integrex_i200st",
                None,
                SimResolution::Standard,
            )
        };

        // 1. G96 CSS injected during C-axis / live-tool milling mode (M200)
        let rep_g96 = verify_nc(base_nc.replacen(
            "M203 S4200 (LIVE TOOL SPINDLE)",
            "M203 S4200 (LIVE TOOL SPINDLE)\nG96 S180",
            1,
        ));
        assert!(!rep_g96.ok);
        assert!(
            rep_g96.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_g96_in_mill_mode"),
            "expected gcode_g96_in_mill_mode, got: {:?}",
            rep_g96.issues
        );

        // 2. Polar G12.1 left active across M202 and into M30
        let rep_polar = verify_nc(base_nc.replacen(
            "M205 (STOP LIVE MILLING SPINDLE)",
            "G12.1\nM205 (STOP LIVE MILLING SPINDLE)",
            1,
        ));
        assert!(!rep_polar.ok);
        assert!(
            rep_polar.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_polar_uncancelled"),
            "expected gcode_polar_uncancelled, got: {:?}",
            rep_polar.issues
        );

        // 3. Turning tool call T0202 inside unsafe workpiece envelope (without safe_index retract)
        let rep_turret = verify_nc(base_nc.replacen("X150. Z50.\nT0202", "G00 X30. Z-10.\nT0202", 1));
        assert!(!rep_turret.ok);
        assert!(
            rep_turret.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_unsafe_turret_index"),
            "expected gcode_unsafe_turret_index, got: {:?}",
            rep_turret.issues
        );

        // 4. M30 program end with spindle still running and TNRC uncancelled
        let rep_end = verify_nc(
            base_nc
                .replacen("M305\nM09\nM05\nM205\nM305\nG91 G28 X0. Z0.\nG90\nM30", "G41\nG91 G28 X0. Z0.\nG90\nM30", 1),
        );
        assert!(!rep_end.ok);
        assert!(
            rep_end.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_spindle_running_at_end"),
            "expected gcode_spindle_running_at_end, got: {:?}",
            rep_end.issues
        );
        assert!(
            rep_end.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_tnrc_uncancelled"),
            "expected gcode_tnrc_uncancelled at M30, got: {:?}",
            rep_end.issues
        );
    }
}
