//! 5-Axis Milling G-Code Replay, Modal Safety, Equivalence & 3D Crash Verification.

use std::collections::{BTreeMap, HashMap};

use serde_json::json;

use crate::diagnostics::Severity;
use crate::expander::{EvalVal, ExpandedProgram};
use crate::machines::ControllerDialect;
use crate::motion::{MotionPlan, Move, SetupMotion};
use crate::simulate::{simulate_program_with_resolution, SimResolution, SimulationResult};
use crate::CompiledGcode;

use super::lexer::{
    has_g_code, parse_cycle800_args, parse_okuma_oo88_args, parse_word_map_5x, siemens_call_args,
};
use super::{
    build_compare_summary, build_pocket_map, count_plan_cutting_moves, eval_machine_range,
    fmt_modal, is_cutting_move_kind, is_cutting_seg_kind, parse_raw_step_comment, parse_setup_key,
    prepare_gcode_simulation, r3, validate_mill_arc, GcodeDivergence, GcodeProgramSummary,
    GcodeVerificationReport, GcodeVerifyIssue, COMPARE_TOL_MM, MAX_COMPARE_DIVERGENCES,
    POS_TOL_MM,
};

pub fn verify_mill5_gcode(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    resolution: SimResolution,
) -> GcodeVerificationReport {
    verify_mill5_gcode_with_plan_sim(prog, plan, gcode, controller, tooling_map, resolution, None)
}

pub(crate) fn verify_mill5_gcode_with_plan_sim(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    resolution: SimResolution,
    plan_sim: Option<&SimulationResult>,
) -> GcodeVerificationReport {
    let machine_profile = crate::machines::resolve_machine_with_custom(controller);
    let dialect = machine_profile.as_ref().map(|m| m.dialect);
    let is_haas = dialect == Some(ControllerDialect::HaasNgc);
    let is_okuma = dialect == Some(ControllerDialect::OkumaOsp);
    let is_siemens = dialect == Some(ControllerDialect::Siemens840d);
    let prefer_bc = machine_profile
        .as_ref()
        .is_some_and(|m| matches!(m.kinematics.archetype.as_str(), "trunnion_bc" | "head_table_bc"));
    let is_trunnion_ab = machine_profile
        .as_ref()
        .is_some_and(|m| m.kinematics.archetype == "trunnion_ab");
    let has_c_brake = machine_profile
        .as_ref()
        .is_some_and(|m| m.options.c_axis_clamp_mcode.is_some());
    // Gate machine-profile rotary limits strictly behind `trunnion_bc || trunnion_ab || remap_rotary_to_limits`
    // so legacy `trunnion_ac` machines continue using `eval_machine_range(prog, ...)`.
    let use_machine_rot_limits = machine_profile.as_ref().is_some_and(|m| {
        matches!(m.kinematics.archetype.as_str(), "trunnion_bc" | "trunnion_ab")
            || m.options.remap_rotary_to_limits
    });

    let pocket_map = build_pocket_map(plan, tooling_map);
    let pocket_to_tool: HashMap<usize, String> = pocket_map.iter().map(|(k, &v)| (v, k.clone())).collect();
    let (a_lim, b_lim, c_lim) = if use_machine_rot_limits {
        let k = &machine_profile.as_ref().unwrap().kinematics;
        (
            k.a_limits_deg.map(|[lo, hi]| (lo, hi)).unwrap_or((0.0, 0.0)),
            k.b_limits_deg.map(|[lo, hi]| (lo, hi)).unwrap_or((0.0, 0.0)),
            k.c_limits_deg
                .map(|[lo, hi]| (lo, hi))
                .unwrap_or(if is_trunnion_ab { (0.0, 0.0) } else { (-360.0, 360.0) }),
        )
    } else {
        (
            eval_machine_range(prog, "a_limits", (-120.0, 120.0)),
            eval_machine_range(prog, "b_limits", (-120.0, 120.0)),
            eval_machine_range(prog, "c_limits", (-360.0, 360.0)),
        )
    };

    let clr_sphere = prog
        .machine
        .get("clearance_sphere_rad")
        .and_then(EvalVal::as_qty)
        .map(|q| q.value)
        .or_else(|| {
            machine_profile
                .as_ref()
                .and_then(|m| m.kinematics.clearance_sphere_rad_mm)
        })
        .unwrap_or(140.0);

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
        let safe_home_z = clr_sphere.max(retract_z + 100.0);

        let mut modal_errors = super::append_controller_compliance_issues(
            nc_text,
            dialect.unwrap_or(ControllerDialect::FanucIso),
            prog_key,
            Some(setup_idx),
            &mut issues,
        );
        let mut eq_errors = 0usize;
        let mut sim_moves: Vec<Move> = Vec::new();
        let mut replayed_endpoints: Vec<(usize, String, [f64; 3])> = Vec::new();

        let mut twp_active = false;
        let mut twp_origin = [0.0f64; 3];
        let mut twp_basis = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
        let mut rtcp_active = false;
        let mut h_active = false;
        let mut g93_active = false;
        let mut g91_active = false;
        let mut crc_active = false;
        let mut g187_active = false;
        let mut haas_air_active = false;
        let mut fanuc_smooth_active = false;
        let mut okuma_nurbs_active = false;
        let mut okuma_wcs_active = false;
        let mut okuma_g71_z: Option<f64> = None;
        let mut reported_okuma_missing_g15 = false;
        let mut b_brake_clamped = true;
        let mut c_brake_clamped = has_c_brake;
        let mut active_s = 0.0f64;
        let mut spindle_on = false;
        let mut reported_spindle_stop = false;
        let mut reported_zero_spindle = false;
        let mut safe_retracted = true;
        let mut motion_mode = 0i32; // 0=G00, 1=G01, 2=G02, 3=G03, 81, 83, 84
        let mut active_tool: Option<String> = None;
        let mut active_pocket: Option<usize> = None;
        let mut cur_local = [0.0, 0.0, retract_z];
        let mut cur_rot = [0.0, 0.0, 0.0];
        let mut cur_axis = [0.0, 0.0, 1.0];
        let mut cur_feed = 600.0;
        let mut saw_m30 = false;
        let mut cur_step_index = 1usize;
        let mut cur_step_title = prog_key.clone();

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
            if let Some((si, st)) = parse_raw_step_comment(trim) {
                cur_step_index = si;
                cur_step_title = st;
            }
            if trim.is_empty()
                || trim == "%"
                || trim.starts_with('$')
                || trim.starts_with('(')
                || trim.starts_with(';')
                || trim.starts_with('O')
            {
                continue;
            }
            let (codes, words) = parse_word_map_5x(trim);

            // Track incremental/absolute and CRC modal states before any early continue
            if has_g_code(&codes, "G91") {
                g91_active = true;
            }
            if has_g_code(&codes, "G90") {
                g91_active = false;
            }
            if has_g_code(&codes, "G41") || has_g_code(&codes, "G42") {
                crc_active = true;
            }
            if has_g_code(&codes, "G40") {
                crc_active = false;
            }

            // Track spindle speed / state, M29 rigid-tap speed sync, and Haas M88/M89 spindle-stop interlock
            if has_g_code(&codes, "M29") && !is_haas && !is_okuma {
                if let Some(&m29_s) = words.get(&'S') {
                    if m29_s <= 0.0 {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_m29_speed_mismatch".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: format!(
                                "Rigid tapping sync block M29 S{m29_s:.0} commands a non-positive spindle speed."
                            ),
                            hint: Some("Command positive M29 S<rpm> matching the active spindle speed.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    } else if active_s > 0.0 && (m29_s - active_s).abs() > 1.0 {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_m29_speed_mismatch".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: format!(
                                "Rigid tapping sync speed M29 S{m29_s:.0} does not match active spindle speed S{active_s:.0}."
                            ),
                            hint: Some(format!(
                                "Match M29 S{active_s:.0} to the programmed tapping spindle RPM so pitch synchronization is preserved."
                            )),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                }
            } else if let Some(&s) = words.get(&'S') {
                active_s = s;
            }
            if has_g_code(&codes, "M03") || has_g_code(&codes, "M04") {
                if active_s > 0.0 {
                    spindle_on = true;
                    reported_spindle_stop = false;
                }
            }
            if has_g_code(&codes, "M05") {
                spindle_on = false;
            }
            if is_haas && (has_g_code(&codes, "M88") || has_g_code(&codes, "M89")) {
                // CRITICAL Haas NGC interlock: BOTH M88 and M89 stop the spindle!
                spindle_on = false;
                reported_spindle_stop = false;
            }
            if is_haas && has_g_code(&codes, "M83") {
                haas_air_active = true;
            }
            if is_haas && has_g_code(&codes, "M84") {
                haas_air_active = false;
            }

            // Track rotary brake clamp/unclamp M-codes
            if has_g_code(&codes, "M11") {
                b_brake_clamped = false;
            }
            if has_g_code(&codes, "M10") {
                b_brake_clamped = true;
            }
            if has_g_code(&codes, "M13") {
                c_brake_clamped = false;
            }
            if has_g_code(&codes, "M12") {
                c_brake_clamped = true;
            }

            // Track Haas G187 smoothing & Fanuc/Syntec G05.1 / G05 smoothing
            if has_g_code(&codes, "G187") {
                if let Some(&p_val) = words.get(&'P') {
                    let p_int = p_val.round() as i32;
                    if !matches!(p_int, 1 | 2 | 3) || (p_val - p_int as f64).abs() > 1e-4 {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_haas_g187_invalid_p".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: format!("Haas G187 smoothing P{p_val} is invalid (must be P1 rough, P2 medium, or P3 finish)."),
                            hint: Some("Use G187 P1 (rough), G187 P2 (medium), G187 P3 (finish), or bare G187 (reset).".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                }
                if let Some(&e_val) = words.get(&'E') {
                    if e_val <= 0.0 {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_haas_g187_invalid_e".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Haas G187 E corner-rounding tolerance must be strictly positive.".into(),
                            hint: Some("Specify a positive tolerance such as E0.01 or omit E.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                }
                if words.contains_key(&'P') || words.contains_key(&'E') {
                    g187_active = true;
                } else {
                    g187_active = false;
                }
                continue;
            }
            if has_g_code(&codes, "G05.1") || has_g_code(&codes, "G5.1") {
                if let Some(&q) = words.get(&'Q') {
                    fanuc_smooth_active = q > 0.0;
                }
                continue;
            }
            if has_g_code(&codes, "G05") {
                if let Some(&p) = words.get(&'P') {
                    fanuc_smooth_active = p > 0.0;
                }
                continue;
            }

            // CRITICAL Haas NGC safety check: G52 is FORBIDDEN while G254 DWO is active!
            if is_haas && has_g_code(&codes, "G52") && twp_active {
                modal_errors += 1;
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_haas_g52_under_g254".into(),
                    program_key: prog_key.clone(),
                    gcode_line: ln,
                    message: "G52 work coordinate shift is forbidden while Haas G254 DWO is active (corrupts MRZP kinematics).".into(),
                    hint: Some("Bake the rotated work-plane origin directly into posted (X, Y, Z, R) coordinates instead of emitting G52 under G254.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
                continue;
            }

            // G52 local-coordinate shift. ClearNC's 5-axis post emits a bare
            // `G52 X0. Y0. Z0.` reset in M80 headers and safe-restart blocks; it is a
            // modal offset command, not a motion block, so it must never be replayed
            // as a rapid/cut move to the origin.
            if has_g_code(&codes, "G52") {
                continue;
            }

            // Forbid M29 before G84 on Haas NGC
            if is_haas && has_g_code(&codes, "M29") {
                modal_errors += 1;
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_haas_m29_forbidden".into(),
                    program_key: prog_key.clone(),
                    gcode_line: ln,
                    message: "M29 rigid-tap sync code must NOT be emitted on Haas NGC (Haas G84 is natively synchronous).".into(),
                    hint: Some("Remove M29 and command native G99 G84 directly.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
                continue;
            }

            // Okuma OSP-M 5-axis native dialect checks & modal state
            if is_okuma {
                if has_g_code(&codes, "G15") {
                    okuma_wcs_active = words.get(&'H').copied().unwrap_or(0.0) >= 0.5;
                    continue;
                }
                if has_g_code(&codes, "G54")
                    || has_g_code(&codes, "G55")
                    || has_g_code(&codes, "G57")
                    || has_g_code(&codes, "G58")
                    || has_g_code(&codes, "G59")
                {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_okuma_fanuc_wcs_leak".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Fanuc WCS code (G54-G59) leaked into Okuma OSP-M program (use G15 H<n>; on Okuma G54/G55/G56 are X/Y/Z tool length offsets).".into(),
                        hint: Some("Replace G54-G59 with Okuma native G15 H1..H20.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                    continue;
                }
                if has_g_code(&codes, "G43") || has_g_code(&codes, "G49") {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_okuma_fanuc_tlo_leak".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Fanuc tool length offset code (G43/G49) leaked into Okuma OSP-M program (use G56 H<n> and G53).".into(),
                        hint: Some("Use Okuma native G56 H<n> to activate Z tool length offset and G53 to cancel.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                    continue;
                }
                if has_g_code(&codes, "M29") {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_okuma_m29_forbidden".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Fanuc M29 rigid-tap sync code must NOT be emitted on Okuma OSP-M (G284 is natively synchronized).".into(),
                        hint: Some("Remove M29 and command G71 Z.. + G284 ... M53 directly.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                    continue;
                }
                if has_g_code(&codes, "G84") {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_okuma_g84_instead_of_g284".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Legacy floating G84 emitted on Okuma OSP-M synchronized rigid-tap profile (use G284).".into(),
                        hint: Some("Use G71 Z.. + G284 ... M53 for Okuma synchronized rigid tapping.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if has_g_code(&codes, "G131") {
                    okuma_nurbs_active = true;
                    continue;
                }
                if has_g_code(&codes, "G130") {
                    okuma_nurbs_active = false;
                    continue;
                }
                if has_g_code(&codes, "G53") {
                    // On Okuma OSP-M, G53 cancels tool length offset (NOT machine coordinate home!).
                    h_active = false;
                    continue;
                }
                if has_g_code(&codes, "G30") {
                    safe_retracted = true;
                    cur_local[2] = retract_z;
                    continue;
                }
                if has_g_code(&codes, "G71") {
                    if let Some(&z_ret) = words.get(&'Z') {
                        okuma_g71_z = Some(z_ret);
                    }
                    continue;
                }
                if codes.iter().any(|c| c == "CALL") && codes.iter().any(|c| c == "OO88") {
                    if let Some((orig, a_deg, b_deg, c_deg, _ph)) = parse_okuma_oo88_args(trim) {
                        if rtcp_active {
                            modal_errors += 1;
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC02".into(),
                                severity: Severity::Error,
                                rule: "gcode_okuma_oo88_g169_conflict".into(),
                                program_key: prog_key.clone(),
                                gcode_line: ln,
                                message: "Okuma CALL OO88 3D coordinate conversion activated while G169 5-axis TCP is still active.".into(),
                                hint: Some("Cancel G169 TCP with G170 before calling OO88.".into()),
                                setup_index: Some(setup_idx),
                                source_line: None,
                            });
                        }
                        if !safe_retracted {
                            modal_errors += 1;
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC02".into(),
                                severity: Severity::Error,
                                rule: "gcode_index_without_retract".into(),
                                program_key: prog_key.clone(),
                                gcode_line: ln,
                                message: "Okuma CALL OO88 tilted work plane activated without a prior G30 P1 safe retract.".into(),
                                hint: Some("Emit G30 P1 before CALL OO88 rotary indexing.".into()),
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
                        okuma_g71_z = None;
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
                            step_index: cur_step_index,
                            step_title: cur_step_title.clone(),
                            ..Default::default()
                        });
                    } else {
                        let was_active = twp_active;
                        twp_active = false;
                        twp_origin = [0.0, 0.0, 0.0];
                        twp_basis = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
                        cur_rot = [0.0, 0.0, 0.0];
                        cur_axis = [0.0, 0.0, 1.0];
                        okuma_g71_z = None;
                        if was_active {
                            sim_moves.push(Move {
                                kind: "work_plane_off".into(),
                                source_line: ln,
                                setup_title: prog_key.clone(),
                                step_index: 1,
                                step_title: prog_key.clone(),
                                ..Default::default()
                            });
                        }
                    }
                    continue;
                }
                if has_g_code(&codes, "G169") {
                    if twp_active {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_okuma_oo88_g169_conflict".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma G169 5-axis TCP commanded while CALL OO88 tilted work plane is still active.".into(),
                            hint: Some("Cancel CALL OO88 before enabling G169 5-axis TCP.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    let h_val = words.get(&'H').copied().unwrap_or(0.0);
                    if h_val < 0.5 {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_okuma_g169_missing_h".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma G169 5-axis TCP block is missing a mandatory positive H<n> tool-length offset word.".into(),
                            hint: Some("Specify H<n> on the G169 block (e.g., G169 H1).".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    rtcp_active = true;
                    h_active = true;
                    okuma_g71_z = None;
                    sim_moves.push(Move {
                        kind: "rtcp_on".into(),
                        tool_name: active_tool.clone(),
                        source_line: ln,
                        setup_title: prog_key.clone(),
                        step_index: cur_step_index,
                        step_title: cur_step_title.clone(),
                        ..Default::default()
                    });
                    let has_motion = words.contains_key(&'X')
                        || words.contains_key(&'Y')
                        || words.contains_key(&'Z')
                        || words.contains_key(&'A')
                        || words.contains_key(&'B')
                        || words.contains_key(&'C');
                    if !has_motion {
                        continue;
                    }
                }
                if has_g_code(&codes, "G170") {
                    if rtcp_active {
                        rtcp_active = false;
                        sim_moves.push(Move {
                            kind: "rtcp_off".into(),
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
            }

            // Machine-home / safe retract moves (G28 / G53 / SUPA)
            if has_g_code(&codes, "G28") || has_g_code(&codes, "G53") || has_g_code(&codes, "SUPA") {
                if is_haas && twp_active && (has_g_code(&codes, "G53") || has_g_code(&codes, "G28")) {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_haas_dwo_active_at_home".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Machine-home move (G53/G28) commanded while Haas G254 DWO is still active.".into(),
                        hint: Some("Emit G255 to cancel Haas DWO before G53/G28 machine-home retract.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if words.contains_key(&'Z') || has_g_code(&codes, "G28") || has_g_code(&codes, "SUPA") {
                    safe_retracted = true;
                    cur_local[2] = if is_haas { safe_home_z } else { retract_z };
                }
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

            // Program pause smoothing checks (M00)
            if has_g_code(&codes, "M00") {
                if is_haas && g187_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_haas_g187_active".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Haas G187 smoothing override left active across M00 program pause.".into(),
                        hint: Some("Emit bare G187 before M00.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if fanuc_smooth_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_smoothing_active".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "High-speed smoothing (G05.1/G05) left active across M00 program pause.".into(),
                        hint: Some("Cancel smoothing with G05.1 Q0 / G05 P0 before M00.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if is_okuma && okuma_nurbs_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_okuma_g131_active".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Okuma G131 Super-NURBS left active across M00 program pause.".into(),
                        hint: Some("Emit G130 before M00.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                continue;
            }

            // Optional stop M01, tool-setter & tilted-plane probe macros (G65, CALL OO30/OO10, CYCLE982/977/978)
            if has_g_code(&codes, "M01")
                || has_g_code(&codes, "G65")
                || (codes.iter().any(|c| c == "CALL")
                    && codes.iter().any(|c| matches!(c.as_str(), "OO30" | "OO10")))
                || codes.iter().any(|c| {
                    c.starts_with("CYCLE982")
                        || c.starts_with("CYCLE971")
                        || c.starts_with("CYCLE977")
                        || c.starts_with("CYCLE978")
                })
            {
                continue;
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
                        message: "Tool change (M06) commanded while tilted work plane (G68.2/CYCLE800/G254) is still active.".into(),
                        hint: Some("Cancel tilted work plane with G69 / CYCLE800() / G255 before tool change.".into()),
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
                        message: "Tool change (M06) commanded while 5-axis RTCP/TCPC (G43.4/TRAORI/G234) is still active.".into(),
                        hint: Some("Cancel RTCP/TCPC with G49 / TRAFOOF before tool change.".into()),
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
                if is_haas && haas_air_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_haas_air_active".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Tool change (M06) commanded while Haas M83 Auto Air Gun is still active (missing M84).".into(),
                        hint: Some("Emit M84 to shut off Haas Auto Air Gun before M06.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if is_haas && g187_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_haas_g187_active".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Tool change (M06) commanded while Haas G187 smoothing override is still active.".into(),
                        hint: Some("Emit bare G187 to reset smoothing before M06.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if fanuc_smooth_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_smoothing_active".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Tool change (M06) commanded while high-speed smoothing (G05.1/G05) is still active.".into(),
                        hint: Some("Emit G05.1 Q0 / G05 P0 before M06.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if is_okuma && okuma_nurbs_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_okuma_g131_active".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Tool change (M06) commanded while Okuma G131 Super-NURBS is still active.".into(),
                        hint: Some("Emit G130 before M06.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if is_okuma {
                    okuma_g71_z = None;
                }
                if matches!(motion_mode, 81 | 83 | 84) {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_canned_cycle_uncancelled".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Tool change (M06) commanded while canned cycle (G81/G83/G84) is still active.".into(),
                        hint: Some("Emit G80 before M06.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if is_haas {
                    spindle_on = false;
                    reported_spindle_stop = false;
                }
                active_s = 0.0;
                reported_zero_spindle = false;
                if let Some(&t_num) = words.get(&'T') {
                    let pk = t_num.round() as usize;
                    active_pocket = Some(pk);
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
                        step_index: cur_step_index,
                        step_title: cur_step_title.clone(),
                        ..Default::default()
                    });
                }
                continue;
            }

            // Program end modal safety checks (M30, or M02 on Okuma OSP)
            if has_g_code(&codes, "M30") || (is_okuma && has_g_code(&codes, "M02")) {
                saw_m30 = true;
                if is_haas && haas_air_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_haas_air_active".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Program ended (M30) while Haas M83 Auto Air Gun was still active (missing M84).".into(),
                        hint: Some("Emit M84 to shut off Haas Auto Air Gun before M30.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if twp_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_twp_uncancelled_at_end".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Program ended with tilted work plane (G68.2/CYCLE800/G254/CALL OO88) still active.".into(),
                        hint: Some("Emit G69, CYCLE800(), G255, or CALL OO88 cancel before program end.".into()),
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
                        message: "Program ended with 5-axis RTCP/TCPC (G43.4/TRAORI/G234/G169) still active.".into(),
                        hint: Some("Emit G49, TRAFOOF, or G170 before program end.".into()),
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
                        message: "Program ended with G93 inverse-time feed still active.".into(),
                        hint: Some("Emit G94 before program end.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if is_haas && g187_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_haas_g187_active".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Program ended (M30) with Haas G187 smoothing override still active.".into(),
                        hint: Some("Emit bare G187 before M30.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if fanuc_smooth_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_smoothing_active".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Program ended (M30) with high-speed smoothing (G05.1/G05) still active.".into(),
                        hint: Some("Emit G05.1 Q0 / G05 P0 before M30.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if is_okuma && okuma_nurbs_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_okuma_g131_active".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Program ended (M02/M30) with Okuma G131 Super-NURBS still active.".into(),
                        hint: Some("Emit G130 before M02.".into()),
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
                        message: "Program ended (M30) with canned cycle (G81/G83/G84) still active.".into(),
                        hint: Some("Emit G80 before M30.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                continue;
            }

            // Haas NGC 5-Axis DWO ON (G254) / OFF (G255)
            if has_g_code(&codes, "G254") {
                if rtcp_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_haas_g234_g254_conflict".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Haas G254 DWO cannot be activated while G234 TCPC is active (mutually exclusive).".into(),
                        hint: Some("Cancel G234 TCPC with G49 before activating G254 DWO.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if h_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_haas_g254_with_h_active".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Haas G254 DWO activated while tool length offset (G43/G234) is still active.".into(),
                        hint: Some("Cancel tool length offset with G49 before G254.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if !safe_retracted {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_index_without_retract".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Haas G254 DWO activated without a prior G53 G00 Z0. safe retract.".into(),
                        hint: Some("Retract to machine Z home (G53 G00 Z0.) before indexing and activating G254.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                check_rot_limits(ln, cur_rot[0], cur_rot[1], cur_rot[2], &mut modal_errors, &mut issues);
                twp_active = true;
                twp_origin = [0.0, 0.0, 0.0];
                let (eff_a, eff_b, eff_c) = if is_trunnion_ab {
                    (cur_rot[0], 0.0, cur_rot[1])
                } else {
                    (cur_rot[0], cur_rot[1], cur_rot[2])
                };
                twp_basis = crate::compiler_mill5::work_plane_basis(eff_a, eff_b, eff_c);
                cur_axis = twp_basis.2;
                cur_local = [0.0, 0.0, safe_home_z];
                sim_moves.push(Move {
                    kind: "work_plane_on".into(),
                    x: Some(0.0),
                    y: Some(0.0),
                    z: Some(0.0),
                    a: Some(eff_a),
                    b: Some(eff_b),
                    c: Some(eff_c),
                    tx: Some(cur_axis[0]),
                    ty: Some(cur_axis[1]),
                    tz: Some(cur_axis[2]),
                    meta: json!({
                        "origin": [0.0, 0.0, 0.0],
                        "tilt_a_deg": eff_a,
                        "tilt_b_deg": eff_b,
                        "rotate_c_deg": eff_c,
                        "axis": cur_axis,
                    }),
                    source_line: ln,
                    setup_title: prog_key.clone(),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    ..Default::default()
                });
                continue;
            }
            if has_g_code(&codes, "G255") {
                let was_active = twp_active;
                twp_active = false;
                twp_origin = [0.0, 0.0, 0.0];
                twp_basis = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
                cur_axis = [0.0, 0.0, 1.0];
                if was_active {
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

            // Tilted work plane ON / OFF (Fanuc G68.2 / G69)
            if has_g_code(&codes, "G68.2") {
                if rtcp_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_twp_with_rtcp".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "G68.2 tilted work plane activated while 5-axis RTCP (G43.4/G43.5) is still active (mutually exclusive).".into(),
                        hint: Some("Cancel RTCP with G49 before activating G68.2 tilted work plane.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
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
                // I J K are Z-X-Z Euler angles: R = Rz(I) * Rx(J) * Rz(K).
                let ei = *words.get(&'I').unwrap_or(&0.0);
                let ej = *words.get(&'J').unwrap_or(&0.0);
                let ek = *words.get(&'K').unwrap_or(&0.0);
                let (a_deg, b_deg, c_deg) = crate::compiler_mill5::abc_from_euler_zxz(ei, ej, ek);
                check_rot_limits(ln, a_deg, b_deg, c_deg, &mut modal_errors, &mut issues);
                twp_active = true;
                twp_origin = [ox, oy, oz];
                twp_basis = crate::compiler_mill5::basis_from_euler_zxz(ei, ej, ek);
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
                cur_rot = [0.0, 0.0, 0.0];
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
            if codes.iter().any(|c| c.starts_with("CYCLE800")) {
                let parsed = match parse_cycle800_args(trim) {
                    Some(Err(mode)) => {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_cycle800_mode".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: format!("CYCLE800 _MODE {mode} is not an axis-by-axis rotation the verifier can replay."),
                            hint: Some("Use an axis-by-axis _MODE such as 27 (Z, Y, X).".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                        continue;
                    }
                    Some(Ok(plane)) => Some(plane),
                    None => None,
                };
                if let Some((orig, plane_basis)) = parsed {
                    let (a_deg, b_deg, c_deg) = crate::compiler_mill5::abc_from_basis(plane_basis, prefer_bc);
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
                    twp_basis = plane_basis;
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
                        step_index: cur_step_index,
                        step_title: cur_step_title.clone(),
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
                        step_index: cur_step_index,
                        step_title: cur_step_title.clone(),
                        ..Default::default()
                    });
                }
                continue;
            }

            // Haas NGC 5-Axis TCPC ON (G234 H..)
            if has_g_code(&codes, "G234") {
                if twp_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_haas_g234_g254_conflict".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Haas G234 TCPC commanded while G254 DWO is still active (mutually exclusive).".into(),
                        hint: Some("Emit G255 to cancel Haas DWO before enabling G234 TCPC.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                let h_val = words.get(&'H').copied().unwrap_or(0.0);
                if h_val < 0.5 {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_haas_g234_missing_h".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Haas G234 TCPC block is missing a mandatory positive H<n> tool-length offset word on the same line.".into(),
                        hint: Some("Specify matching H<n> on the G234 block (e.g., G234 H01).".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                } else if let Some(pk) = active_pocket {
                    if (h_val.round() as usize) != pk {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_haas_g234_h_mismatch".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: format!(
                                "Haas G234 H{} does not match active tool pocket T{pk:02}.",
                                h_val.round() as usize
                            ),
                            hint: Some(format!("Use G234 H{pk:02} matching active tool T{pk:02}.")),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                }
                if cur_rot[0].abs() > 0.01 || cur_rot[1].abs() > 0.01 || cur_rot[2].abs() > 0.01 {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_haas_g234_nonzero_rotary".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: format!(
                            "Haas G234 TCPC activated while rotary axes are non-zero (A={:.2}, B={:.2}, C={:.2}).",
                            cur_rot[0], cur_rot[1], cur_rot[2]
                        ),
                        hint: Some("Zero rotary axes (G00 B0. C0.) before activating G234 TCPC.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if b_brake_clamped || c_brake_clamped {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_haas_g234_brake_clamped".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Haas G234 TCPC activated while rotary brake(s) (M10/M12) are still clamped.".into(),
                        hint: Some("Unclamp rotary brakes (M11 / M13) before enabling G234 TCPC.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                rtcp_active = true;
                h_active = true;
                sim_moves.push(Move {
                    kind: "rtcp_on".into(),
                    tool_name: active_tool.clone(),
                    source_line: ln,
                    setup_title: prog_key.clone(),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    ..Default::default()
                });
                let has_motion = words.contains_key(&'X')
                    || words.contains_key(&'Y')
                    || words.contains_key(&'Z')
                    || words.contains_key(&'A')
                    || words.contains_key(&'B')
                    || words.contains_key(&'C');
                if !has_motion {
                    continue;
                }
            }

            // RTCP ON / OFF (Fanuc G43.4 / G43.5, Siemens TRAORI)
            let is_fanuc_rtcp = has_g_code(&codes, "G43.4") || has_g_code(&codes, "G43.5");
            if is_fanuc_rtcp || codes.iter().any(|c| c.starts_with("TRAORI")) {
                if is_fanuc_rtcp && g91_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_rtcp_in_g91".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "5-axis RTCP (G43.4/G43.5) commanded while G91 incremental mode is active.".into(),
                        hint: Some("Switch to G90 absolute mode before activating G43.4/G43.5.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if is_fanuc_rtcp && crc_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_rtcp_with_crc".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "5-axis RTCP (G43.4/G43.5) commanded while cutter radius compensation (G41/G42) is active.".into(),
                        hint: Some("Cancel cutter radius compensation with G40 before activating G43.4/G43.5.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if is_fanuc_rtcp && twp_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_rtcp_with_twp".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "5-axis RTCP (G43.4/G43.5) commanded while tilted work plane (G68.2) is still active.".into(),
                        hint: Some("Cancel tilted work plane with G69 before activating G43.4/G43.5.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                rtcp_active = true;
                if is_fanuc_rtcp {
                    h_active = true;
                }
                sim_moves.push(Move {
                    kind: "rtcp_on".into(),
                    tool_name: active_tool.clone(),
                    source_line: ln,
                    setup_title: prog_key.clone(),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    ..Default::default()
                });
                continue;
            }
            if has_g_code(&codes, "G49") || codes.iter().any(|c| c == "TRAFOOF") {
                if has_g_code(&codes, "G49") {
                    h_active = false;
                }
                if rtcp_active {
                    rtcp_active = false;
                    sim_moves.push(Move {
                        kind: "rtcp_off".into(),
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
            if has_g_code(&codes, "G53.1") {
                continue;
            }

            // Update motion mode
            if has_g_code(&codes, "G00") { motion_mode = 0; }
            else if has_g_code(&codes, "G01") { motion_mode = 1; }
            else if has_g_code(&codes, "G02") { motion_mode = 2; }
            else if has_g_code(&codes, "G03") { motion_mode = 3; }
            else if has_g_code(&codes, "G81") {
                motion_mode = 81;
                if is_okuma {
                    if okuma_g71_z.is_none() {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_okuma_missing_g71_return".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma G81 canned cycle executed without a prior G71 Z<return> plane definition.".into(),
                            hint: Some("Emit G71 Z<return_height> before Okuma canned cycles.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    if okuma_nurbs_active {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_okuma_g131_active".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma G131 Super-NURBS left active into G81 drilling cycle.".into(),
                            hint: Some("Emit G130 before G81.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                }
            } else if has_g_code(&codes, "G83") {
                motion_mode = 83;
                if is_okuma {
                    if okuma_g71_z.is_none() {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_okuma_missing_g71_return".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma G83 peck drilling cycle executed without a prior G71 Z<return> plane definition.".into(),
                            hint: Some("Emit G71 Z<return_height> before Okuma canned cycles.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    if okuma_nurbs_active {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_okuma_g131_active".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma G131 Super-NURBS left active into G83 peck drilling cycle.".into(),
                            hint: Some("Emit G130 before G83.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                }
            } else if has_g_code(&codes, "G284") || has_g_code(&codes, "G274") {
                motion_mode = 84;
                if is_okuma {
                    if okuma_g71_z.is_none() {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_okuma_missing_g71_return".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma G284/G274 synchronized tapping cycle executed without a prior G71 Z<return> plane definition.".into(),
                            hint: Some("Emit G71 Z<return_height> before G284.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    if okuma_nurbs_active {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_okuma_g131_active".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma G131 Super-NURBS left active into G284 synchronized tapping cycle.".into(),
                            hint: Some("Emit G130 before G284.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    let tap_f = words.get(&'F').copied().unwrap_or(0.0);
                    if tap_f <= 0.0 {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_okuma_g284_missing_feed".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "Okuma G284 synchronized tapping block is missing a positive F feed word.".into(),
                            hint: Some("Specify F<rpm*pitch> on G284.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                }
            } else if has_g_code(&codes, "G84") {
                motion_mode = 84;
                if is_haas && g187_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_haas_g187_active".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Haas G187 smoothing override left active into G84 rigid tapping cycle.".into(),
                        hint: Some("Emit bare G187 before G84 rigid tap.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if fanuc_smooth_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_smoothing_active".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "High-speed smoothing (G05.1/G05) left active into G84 rigid tapping cycle.".into(),
                        hint: Some("Cancel smoothing with G05.1 Q0 / G05 P0 before G84.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
            }

            if is_siemens && ["G81", "G83", "G84"].iter().any(|g| has_g_code(&codes, g)) {
                modal_errors += 1;
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_iso_cycle_on_siemens".into(),
                    program_key: prog_key.clone(),
                    gcode_line: ln,
                    message: "ISO canned cycle G81/G83/G84 in a native Siemens SINUMERIK program.".into(),
                    hint: Some("Use CYCLE81, CYCLE83 or CYCLE84 on Siemens SINUMERIK.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }

            if let Some(&f) = words.get(&'F') {
                cur_feed = f;
            }

            // Native Siemens hole cycle, called once at the current position:
            // CYCLE81/83/84(RTP, RFP, SDIS, DP, ...) feeds from RFP + SDIS down to DP and returns to RTP.
            if let Some(cname) = ["CYCLE81", "CYCLE83", "CYCLE84"].into_iter().find(|n| codes.iter().any(|c| c == n)) {
                let args = siemens_call_args(trim, cname).unwrap_or_default();
                let arg = |i: usize| args.get(i).and_then(|s| s.parse::<f64>().ok());
                let rtp = arg(0).unwrap_or(2.0);
                let dp = arg(3).unwrap_or_else(|| arg(1).unwrap_or(0.0));
                if cname == "CYCLE84" {
                    if let Some(sst) = arg(10) {
                        if sst <= 0.0 || (active_s > 0.0 && (sst - active_s).abs() > 1.0) {
                            modal_errors += 1;
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC02".into(),
                                severity: Severity::Error,
                                rule: "gcode_tap_speed_mismatch".into(),
                                program_key: prog_key.clone(),
                                gcode_line: ln,
                                message: format!(
                                    "Siemens CYCLE84 tapping speed SST={sst:.0} does not match active spindle speed S{active_s:.0}."
                                ),
                                hint: Some("Match CYCLE84 SST/SST1 to the programmed tapping spindle RPM.".into()),
                                setup_index: Some(setup_idx),
                                source_line: None,
                            });
                        }
                    }
                }
                let kind = match cname {
                    "CYCLE81" => "cycle_drill",
                    "CYCLE83" => "cycle_peck",
                    _ => "cycle_tap",
                };
                let [nx, ny, _] = cur_local;
                let g = to_global(twp_active, twp_origin, twp_basis, [nx, ny, dp]);
                let entry = to_global(twp_active, twp_origin, twp_basis, [nx, ny, rtp]);
                let mut meta = serde_json::Map::new();
                meta.insert("r_plane_mm".into(), json!(rtp));
                meta.insert("entry_xyz".into(), json!(entry));
                meta.insert("r_plane_pt".into(), json!(entry));
                meta.insert("depth_mm".into(), json!((rtp - dp).abs()));
                if let Some(q) = arg(6).filter(|_| cname == "CYCLE83") {
                    meta.insert("peck_mm".into(), json!(q));
                }
                safe_retracted = false;
                sim_moves.push(Move {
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
                    feed: Some(cur_feed),
                    tool_name: active_tool.clone(),
                    meta: serde_json::Value::Object(meta),
                    setup_title: prog_key.clone(),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    op_kind: kind.to_string(),
                    source_line: ln,
                    ..Default::default()
                });
                replayed_endpoints.push((ln, kind.to_string(), g));
                cur_local = [nx, ny, rtp];
                continue;
            }

            // Skip pure G43 H.. Z.. tool-length pickup if it's just rapid Z
            let has_xyz = words.contains_key(&'X') || words.contains_key(&'Y') || words.contains_key(&'Z');
            let has_rot = words.contains_key(&'A') || words.contains_key(&'B') || words.contains_key(&'C');
            let has_ij = words.contains_key(&'I') || words.contains_key(&'J');
            if !has_xyz && !has_rot && !has_ij {
                continue;
            }

            // Haas rotary brake & DWO exclusion checks whenever a rotary axis word is commanded
            if is_haas && has_rot {
                if twp_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_haas_rotary_while_dwo".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Rotary axis motion commanded while Haas G254 DWO is active.".into(),
                        hint: Some("Emit G255 to cancel DWO before commanding rotary A/B/C motion.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                let (primary_cmd, secondary_cmd) = if is_trunnion_ab {
                    (words.contains_key(&'A'), words.contains_key(&'B'))
                } else {
                    (words.contains_key(&'A') || words.contains_key(&'B'), words.contains_key(&'C'))
                };
                if (primary_cmd && b_brake_clamped) || (secondary_cmd && c_brake_clamped) {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_haas_rotary_brake_clamped".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Rotary axis motion commanded while Haas rotary brake (M10/M12) is clamped.".into(),
                        hint: Some(if is_trunnion_ab {
                            "Unclamp rotary brakes with M11 (A-axis) and M13 (B-axis) before indexing.".into()
                        } else {
                            "Unclamp rotary brakes with M11 (B-axis) and M13 (C-axis) before indexing.".into()
                        }),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
            }

            // Pure rotary unwind/home (G00 A0. B0. C0. or G00 B90. C-90.) outside RTCP
            if has_rot && !has_xyz && !rtcp_active {
                if !safe_retracted {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_index_without_retract".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Rotary axis indexing (A/B/C) commanded outside RTCP without a prior safe-Z retract.".into(),
                        hint: Some("Retract to safe Z home (G91 G28 Z0. / G53 G00 Z0. / SUPA G00 Z0. / G30 P1) before indexing rotary axes.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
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
                cur_axis = if is_trunnion_ab {
                    crate::compiler_mill5::work_plane_basis(na, 0.0, nb).2
                } else {
                    crate::compiler_mill5::work_plane_basis(na, nb, nc).2
                };
            }

            let g = if rtcp_active {
                [nx, ny, nz]
            } else {
                to_global(twp_active, twp_origin, twp_basis, [nx, ny, nz])
            };

            // Ignore pure tool-length-pickup G43 Z (or Okuma G56 H.. Z..) line if we already know it's safe air
            let is_g43 = has_g_code(&codes, "G43");
            let is_okuma_g56 = is_okuma && has_g_code(&codes, "G56");
            if is_okuma_g56 {
                let h_val = words.get(&'H').copied().unwrap_or(0.0);
                if h_val < 0.5 {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_okuma_g56_missing_h".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Okuma G56 tool length offset block is missing a positive H<n> register.".into(),
                        hint: Some("Specify H<n> on G56 (e.g., G56 H1 Z30.).".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                h_active = true;
                cur_local = [nx, ny, nz];
                safe_retracted = false;
                continue;
            }
            if is_g43 {
                h_active = true;
                cur_local = [nx, ny, nz];
                safe_retracted = false;
                continue;
            }

            safe_retracted = false;

            if is_okuma && motion_mode != 0 && !okuma_wcs_active && !reported_okuma_missing_g15 {
                reported_okuma_missing_g15 = true;
                modal_errors += 1;
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_okuma_missing_g15".into(),
                    program_key: prog_key.clone(),
                    gcode_line: ln,
                    message: "Cutting motion commanded on Okuma OSP-M without an active G15 H<n> work coordinate system.".into(),
                    hint: Some("Activate work offset with G15 H1 before cutting.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }

            // Universal 5-axis spindle speed guard (catches S0 or negative S on cutting moves)
            if motion_mode != 0 && active_s <= 0.0 && !reported_zero_spindle {
                reported_zero_spindle = true;
                modal_errors += 1;
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_zero_spindle_speed".into(),
                    program_key: prog_key.clone(),
                    gcode_line: ln,
                    message: format!(
                        "Cutting motion commanded with non-positive spindle speed S{active_s:.0}."
                    ),
                    hint: Some("Command a positive spindle speed (S > 0 M03/M04) before cutting.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }

            // Haas NGC spindle-running guard (catches cutting after M88/M89 without S.. M03/M04 restart)
            if is_haas && motion_mode != 0 && !spindle_on && !reported_spindle_stop {
                reported_spindle_stop = true;
                modal_errors += 1;
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_haas_spindle_stopped_after_tsc".into(),
                    program_key: prog_key.clone(),
                    gcode_line: ln,
                    message: "Cutting motion commanded while Haas spindle is stopped (M88/M89 stops the spindle and requires a fresh S.. M03/M04 restart).".into(),
                    hint: Some("Emit M88 before S.. M03, and re-issue S.. M03 after M89 before resuming cutting.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }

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
                step_index: cur_step_index,
                step_title: cur_step_title.clone(),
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
                if d > COMPARE_TOL_MM && all_divergences.len() < MAX_COMPARE_DIVERGENCES {
                    all_divergences.push(GcodeDivergence {
                        setup_index: setup_idx,
                        program_key: prog_key.clone(),
                        gcode_line: gc_ln,
                        position_xyz: [r3(ap[0]), r3(ap[1]), r3(ap[2])],
                        deviation_mm: r3(d),
                        reason: format!("5-axis endpoint diverged by {:.3}mm", d),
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
            orientation: setup_plan.map(|s| s.orientation.clone()).unwrap_or_else(|| "+Z".into()),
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
            kind: "mill_5axis".into(),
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

    // Feed replayed 5-axis G-code directly through 3D volumetric simulate_mill5!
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
            super::fast_sim::try_build_fast_mill5_gcode_simulation(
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
            message: format!("G-code 3D 5-axis replay collision [{}]: {}", col.code, col.message),
            hint: Some("Inspect highlighted G-code line and tool/fixture clearance.".into()),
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
    use crate::machines::mill5::machines as mill5_machines;
    use crate::{compile_program_full, validate_machine_profile, validate_source};

    fn load_example(name: &str) -> String {
        let p = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("examples")
            .join(name);
        std::fs::read_to_string(&p).unwrap_or_else(|e| panic!("failed reading {name}: {e}"))
    }

    fn flatten_nc(gc: &CompiledGcode) -> String {
        match gc {
            CompiledGcode::Single(s) => s.clone(),
            CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
        }
    }

    fn verify_mutated(
        example_file: &str,
        controller: &str,
        mutate: impl FnOnce(&str) -> String,
    ) -> GcodeVerificationReport {
        let src = load_example(example_file);
        let (_, prog_opt) = validate_source(&src);
        let prog = prog_opt.expect("parse example");
        let res = compile_program_full(&src, Some(controller), None, None, Some(false), Some("standard"));
        assert!(res.ok, "base compile failed on {controller}");
        let plan = res.motion_plan.expect("motion plan");
        let mut map = match res.gcode.expect("gcode") {
            CompiledGcode::Setups(m) => m,
            CompiledGcode::Single(s) => {
                let mut m = BTreeMap::new();
                m.insert("setup_1".into(), s);
                m
            }
        };
        let s1 = map.get("setup_1").expect("setup_1").clone();
        map.insert("setup_1".into(), mutate(&s1));
        verify_mill5_gcode(
            &prog,
            &plan,
            &CompiledGcode::Setups(map),
            controller,
            None,
            SimResolution::Standard,
        )
    }

    #[test]
    fn all_wave1_mill5_machines_validate_and_pass_manifold_impeller_and_rib() {
        let machines = mill5_machines();
        assert_eq!(machines.len(), 18, "Expected 6 legacy + 8 Wave 1 + 1 Wave 2 + 3 Haas NGC 5-axis = 18 5-axis machines");

        let manifold_src = load_example("manifold_5sided_mill5.cnc");
        let impeller_src = load_example("impeller_hub_tube_mill5.cnc");
        let rib_src = load_example("aerospace_rib_head_table_mill5.cnc");

        for m in &machines {
            validate_machine_profile(m)
                .unwrap_or_else(|e| panic!("{} failed validate_machine_profile: {:?}", m.id, e));

            // Every registered 5-axis machine must compile, simulate & verify cleanly on manifold_5sided_mill5.cnc
            let res = compile_program_full(&manifold_src, Some(&m.id), None, None, Some(true), Some("standard"));
            assert!(res.ok, "{} failed manifold compile: {}", m.id, res.validation.format_human());
            let sim = res.simulation.as_ref().expect("sim");
            assert_eq!(sim.collision_count, 0, "{} manifold sim collisions: {:?}", m.id, sim.collisions);
            let gcv = res.gcode_verification.as_ref().expect("gcv");
            assert!(
                gcv.ok && gcv.sim_collisions_total == 0,
                "{} manifold gcode_verify failed: {:?}",
                m.id,
                gcv.issues
            );
            assert!(
                gcv.max_deviation_mm <= 0.01,
                "{} manifold max_deviation_mm too high: {}",
                m.id,
                gcv.max_deviation_mm
            );

            let nc = flatten_nc(res.gcode.as_ref().expect("gcode"));
            if m.dialect == ControllerDialect::HaasNgc {
                assert!(nc.contains("G254 (ENABLE HAAS DWO)"), "{} missing G254", m.id);
                assert!(nc.contains("G255 (CANCEL HAAS DWO)"), "{} missing G255", m.id);
                assert!(!nc.contains("G52"), "{} MUST NEVER emit G52 under Haas G254 DWO!", m.id);
                assert!(nc.contains("G187 P2"), "{} missing G187 P2 smoothing", m.id);
                assert!(nc.contains("G187 (RESET HAAS SMOOTHING)"), "{} missing bare G187 reset", m.id);
                assert!(nc.contains("G53 G00 Z0."), "{} missing Haas G53 Z0 safe home", m.id);
                assert!(nc.contains("M11") && nc.contains("M10"), "{} missing B-axis brakes M11/M10", m.id);
                assert!(nc.contains("M13") && nc.contains("M12"), "{} missing C-axis brakes M13/M12", m.id);
                assert!(nc.contains("G99 G84"), "{} missing native G84 rigid tap", m.id);
                assert!(!nc.contains("M29"), "{} must NOT emit Fanuc M29", m.id);
            }
            if m.dialect == ControllerDialect::OkumaOsp {
                assert!(nc.contains(".MIN%"), "{} missing $...MIN% header", m.id);
                assert!(nc.contains("G15 H1"), "{} missing Okuma G15 H1 WCS", m.id);
                assert!(nc.contains("G56 H"), "{} missing Okuma G56 H tool length offset", m.id);
                assert!(nc.contains("G53 (CANCEL TOOL LENGTH OFFSET)"), "{} missing Okuma G53 TLO cancel", m.id);
                assert!(nc.contains("CALL OO88 PX="), "{} missing Okuma CALL OO88 tilted work plane", m.id);
                assert!(nc.contains("G131 "), "{} missing Okuma G131 Super-NURBS ON", m.id);
                assert!(nc.contains("G130 "), "{} missing Okuma G130 Super-NURBS OFF", m.id);
                assert!(nc.contains("G71 Z"), "{} missing Okuma G71 Z return level", m.id);
                assert!(nc.contains("G284 "), "{} missing Okuma G284 synchronized rigid tap", m.id);
                assert!(nc.contains("G30 P1"), "{} missing Okuma G30 P1 safe home", m.id);
                assert!(nc.contains("\nM02\n"), "{} missing Okuma M02 program end", m.id);
                assert!(!nc.contains("G54"), "{} must NOT emit Fanuc G54 WCS", m.id);
                assert!(!nc.contains("G43"), "{} must NOT emit Fanuc G43 TLO", m.id);
                assert!(!nc.contains("G49"), "{} must NOT emit Fanuc G49 TLO cancel", m.id);
                assert!(!nc.contains("M29"), "{} must NOT emit Fanuc M29 before G284", m.id);
            }
            if m.id == "matsuura_mx520" {
                // Asymmetric A [-125, +10] must flip A=+90 into A=-90!
                // G68.2 is Z-X-Z, so an AC plane's A tilt is J (with K0.).
                assert!(nc.contains("J-90. K0."), "Matsuura MX-520 must remap A=+90 to A=-90");
                assert!(!nc.contains("J90. K0."), "Matsuura MX-520 must not emit out-of-limit A=+90");
                assert!(nc.contains("G05.1 Q1"), "Matsuura MX-520 must emit AICC II G05.1 Q1");
            }
            if matches!(m.id.as_str(), "dn_solutions_dvf5000" | "makino_d200z") {
                // A BC plane (0, B, C) is Z-X-Z (C + 90, B, -90).
                assert!(nc.contains("G68.2") && nc.contains("J90. K-90."), "{} must solve trunnion_bc B=90", m.id);
                assert!(nc.contains("G05.1 Q1") && nc.contains("G05.1 Q0"), "{} must emit G05.1 smoothing", m.id);
            }
        }

        // Verify simultaneous 5-axis RTCP (`impeller_hub_tube_mill5.cnc`) + head-table BC (`aerospace_rib_head_table_mill5.cnc`)
        // across Haas NGC 5-axis, Fanuc trunnion_bc, Matsuura asymmetric AC, Wave 1 Siemens, and Wave 2 Okuma OSP 5-axis!
        for id in [
            "haas_umc750",
            "haas_umc500",
            "dn_solutions_dvf5000",
            "makino_d200z",
            "matsuura_mx520",
            "dmg_mori_dmu65_monoblock",
            "hermle_c250",
            "hermle_c400",
            "okuma_mu5000v",
        ] {
            for (ex_name, ex_src) in [
                ("impeller_hub_tube_mill5.cnc", &impeller_src),
                ("aerospace_rib_head_table_mill5.cnc", &rib_src),
            ] {
                let res = compile_program_full(ex_src, Some(id), None, None, Some(true), Some("standard"));
                assert!(res.ok, "{id} failed {ex_name}: {}", res.validation.format_human());
                let gcv = res.gcode_verification.as_ref().expect("gcv");
                assert!(
                    gcv.ok && gcv.sim_collisions_total == 0,
                    "{id} failed gcode_verify on {ex_name}: {:?}",
                    gcv.issues
                );
                if id.starts_with("haas_umc") && ex_name == "impeller_hub_tube_mill5.cnc" {
                    let nc = flatten_nc(res.gcode.as_ref().expect("gcode"));
                    assert!(nc.contains("G234 H"), "{id} must emit G234 H.. TCPC on impeller");
                    assert!(nc.contains("G49 (CANCEL HAAS TCPC)"), "{id} must cancel G234 with G49");
                    assert!(!nc.contains("G52"), "{id} must never emit G52");
                }
                if id == "okuma_mu5000v" && ex_name == "impeller_hub_tube_mill5.cnc" {
                    let nc = flatten_nc(res.gcode.as_ref().expect("gcode"));
                    assert!(nc.contains("G169 H"), "{id} must emit G169 H.. 5-axis TCP on impeller");
                    assert!(nc.contains("G170 (CANCEL OKUMA 5-AXIS TCP)"), "{id} must cancel G169 with G170");
                }
            }
        }
    }

    #[test]
    fn haas_umc750_tsc_m88_m89_spindle_interlock_emits_safe_order_and_verifies() {
        let src = load_example("manifold_5sided_mill5.cnc")
            .replacen("coolant:   flood", "coolant:   through_spindle", 1);
        let res = compile_program_full(&src, Some("haas_umc750"), None, None, Some(true), Some("standard"));
        assert!(res.ok, "Haas UMC-750 TSC compile failed: {}", res.validation.format_human());
        let gcv = res.gcode_verification.as_ref().expect("gcv");
        assert!(gcv.ok, "Haas UMC-750 TSC failed verification: {:?}", gcv.issues);
        let nc = flatten_nc(res.gcode.as_ref().expect("gcode"));
        let m88_pos = nc.find("M88 (THROUGH-SPINDLE COOLANT ON)").expect("M88 missing");
        let s_after = nc[m88_pos..].find("S9000 M03").expect("S9000 M03 must follow M88");
        assert!(s_after > 0);
        assert!(nc.contains("M89 (THROUGH-SPINDLE COOLANT OFF)"), "M89 shutoff missing");
    }

    #[test]
    fn defect_haas_g234_without_h_is_rejected() {
        let rep = verify_mutated("impeller_hub_tube_mill5.cnc", "haas_umc750", |nc| {
            nc.replacen("G234 H03 (ENABLE HAAS TCPC)", "G234 (MISSING H WORD)", 1)
                .replacen("G234 H02 (ENABLE HAAS TCPC)", "G234 (MISSING H WORD)", 1)
        });
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_haas_g234_missing_h"),
            "expected gcode_haas_g234_missing_h, got: {:?}",
            rep.issues
        );
    }

    #[test]
    fn defect_haas_g254_active_at_g234_and_m06_is_rejected() {
        let rep_g234 = verify_mutated("impeller_hub_tube_mill5.cnc", "haas_umc750", |nc| {
            nc.replacen("G234 H", "G254\nG234 H", 1)
        });
        assert!(!rep_g234.ok);
        assert!(
            rep_g234.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_haas_g234_g254_conflict"),
            "expected gcode_haas_g234_g254_conflict, got: {:?}",
            rep_g234.issues
        );

        let rep_m06 = verify_mutated("manifold_5sided_mill5.cnc", "haas_umc750", |nc| {
            nc.replacen("G255 (CANCEL HAAS DWO)\nG53 G00 Z0.\nM11", "G53 G00 Z0.\nM11", 1)
        });
        assert!(!rep_m06.ok);
        assert!(
            rep_m06.issues.iter().any(|i| i.code == "CNC-GC02"
                && matches!(
                    i.rule.as_str(),
                    "gcode_haas_dwo_active_at_home" | "gcode_haas_rotary_while_dwo" | "gcode_twp_active_at_tool_change"
                )),
            "expected DWO active error, got: {:?}",
            rep_m06.issues
        );
    }

    #[test]
    fn defect_haas_g52_under_active_g254_is_rejected() {
        let rep = verify_mutated("manifold_5sided_mill5.cnc", "haas_umc750", |nc| {
            nc.replacen(
                "G254 (ENABLE HAAS DWO)",
                "G254 (ENABLE HAAS DWO)\nG52 X0. Y-38. Z-24.",
                1,
            )
        });
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_haas_g52_under_g254"),
            "expected gcode_haas_g52_under_g254, got: {:?}",
            rep.issues
        );
    }

    #[test]
    fn defect_haas_rotary_move_with_brake_clamped_is_rejected() {
        let rep = verify_mutated("manifold_5sided_mill5.cnc", "haas_umc750", |nc| {
            nc.replacen("M11 (UNCLAMP B-AXIS BRAKE)\nM13 (UNCLAMP C-AXIS BRAKE)", "(MISSING UNCLAMP)", 1)
        });
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_haas_rotary_brake_clamped"),
            "expected gcode_haas_rotary_brake_clamped, got: {:?}",
            rep.issues
        );
    }

    #[test]
    fn defect_haas_m29_before_g84_is_rejected() {
        let rep = verify_mutated("manifold_5sided_mill5.cnc", "haas_umc750", |nc| {
            nc.replacen("G99 G84 ", "M29 S700\nG99 G84 ", 1)
        });
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_haas_m29_forbidden"),
            "expected gcode_haas_m29_forbidden, got: {:?}",
            rep.issues
        );
    }

    #[test]
    fn defect_haas_g187_left_active_into_g84_or_m30_is_rejected() {
        let rep_g84 = verify_mutated("manifold_5sided_mill5.cnc", "haas_umc750", |nc| {
            nc.replacen("G99 G84 ", "G187 P2\nG99 G84 ", 1)
        });
        assert!(!rep_g84.ok);
        assert!(
            rep_g84.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_haas_g187_active"),
            "expected gcode_haas_g187_active at G84, got: {:?}",
            rep_g84.issues
        );

        let rep_m30 = verify_mutated("manifold_5sided_mill5.cnc", "haas_umc750", |nc| {
            nc.replacen("M30", "G187 P3\nM30", 1)
        });
        assert!(!rep_m30.ok);
        assert!(
            rep_m30.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_haas_g187_active"),
            "expected gcode_haas_g187_active at M30, got: {:?}",
            rep_m30.issues
        );
    }

    #[test]
    fn defect_haas_cut_after_m88_or_m89_without_spindle_restart_is_rejected() {
        let rep_m88 = verify_mutated("manifold_5sided_mill5.cnc", "haas_umc750", |nc| {
            nc.replacen("M08", "M88", 1)
        });
        assert!(!rep_m88.ok);
        assert!(
            rep_m88.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_haas_spindle_stopped_after_tsc"),
            "expected gcode_haas_spindle_stopped_after_tsc after M88, got: {:?}",
            rep_m88.issues
        );

        let rep_m89 = verify_mutated("manifold_5sided_mill5.cnc", "haas_umc750", |nc| {
            nc.replacen("M08", "M89", 1)
        });
        assert!(!rep_m89.ok);
        assert!(
            rep_m89.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_haas_spindle_stopped_after_tsc"),
            "expected gcode_haas_spindle_stopped_after_tsc after M89, got: {:?}",
            rep_m89.issues
        );
    }

    #[test]
    fn defect_fanuc_g43_5_in_g91_and_g05_1_active_at_m06_are_rejected() {
        let rep_g91 = verify_mutated("impeller_hub_tube_mill5.cnc", "dn_solutions_dvf5000", |nc| {
            nc.replacen("G43.4 H", "G91\nG43.5 H", 1)
        });
        assert!(!rep_g91.ok);
        assert!(
            rep_g91.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_rtcp_in_g91"),
            "expected gcode_rtcp_in_g91, got: {:?}",
            rep_g91.issues
        );

        let rep_smooth = verify_mutated("manifold_5sided_mill5.cnc", "makino_d200z", |nc| {
            nc.replacen("G05.1 Q0 (MAKINO SGI.5 OFF)", "(REMOVED SMOOTH CANCEL)", 1)
        });
        assert!(!rep_smooth.ok);
        assert!(
            rep_smooth.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_smoothing_active"),
            "expected gcode_smoothing_active, got: {:?}",
            rep_smooth.issues
        );
    }

    #[test]
    fn okuma_mu5000v_tsc_m51_emits_and_verifies_cleanly() {
        let src = load_example("manifold_5sided_mill5.cnc")
            .replacen("coolant:   flood", "coolant:   through_spindle", 1);
        let res = compile_program_full(&src, Some("okuma_mu5000v"), None, None, Some(true), Some("standard"));
        assert!(res.ok, "Okuma MU-5000V TSC compile failed: {}", res.validation.format_human());
        let gcv = res.gcode_verification.as_ref().expect("gcv");
        assert!(gcv.ok && gcv.sim_collisions_total == 0, "Okuma MU-5000V TSC failed verification: {:?}", gcv.issues);
        let nc = flatten_nc(res.gcode.as_ref().expect("gcode"));
        assert!(nc.contains("M51 (THROUGH-SPINDLE COOLANT ON)"), "Okuma MU-5000V must emit M51 TSC");
        assert!(nc.contains("M09"), "Okuma MU-5000V must emit universal M09 coolant off");
    }

    #[test]
    fn defect_okuma_fanuc_g54_or_g43_leak_is_rejected() {
        let rep_g54 = verify_mutated("manifold_5sided_mill5.cnc", "okuma_mu5000v", |nc| {
            nc.replacen("G15 H1 (OKUMA WORK COORDINATE SYSTEM 1)", "G54", 1)
        });
        assert!(!rep_g54.ok);
        assert!(
            rep_g54.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_okuma_fanuc_wcs_leak"),
            "expected gcode_okuma_fanuc_wcs_leak, got: {:?}",
            rep_g54.issues
        );

        let rep_g43 = verify_mutated("manifold_5sided_mill5.cnc", "okuma_mu5000v", |nc| {
            nc.replacen("G56 H1 ", "G43 H01 ", 1)
        });
        assert!(!rep_g43.ok);
        assert!(
            rep_g43.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_okuma_fanuc_tlo_leak"),
            "expected gcode_okuma_fanuc_tlo_leak, got: {:?}",
            rep_g43.issues
        );
    }

    #[test]
    fn defect_okuma_g131_left_active_into_m06_g284_or_m02_is_rejected() {
        let rep_m06 = verify_mutated("manifold_5sided_mill5.cnc", "okuma_mu5000v", |nc| {
            nc.replacen("G130 (OKUMA SUPER-NURBS OFF)", "(REMOVED G130)", 1)
        });
        assert!(!rep_m06.ok);
        assert!(
            rep_m06.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_okuma_g131_active"),
            "expected gcode_okuma_g131_active, got: {:?}",
            rep_m06.issues
        );

        let rep_g284 = verify_mutated("manifold_5sided_mill5.cnc", "okuma_mu5000v", |nc| {
            nc.replacen("G284 ", "G131 F5000. E0.01 J1\nG284 ", 1)
        });
        assert!(!rep_g284.ok);
        assert!(
            rep_g284.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_okuma_g131_active"),
            "expected gcode_okuma_g131_active at G284, got: {:?}",
            rep_g284.issues
        );
    }

    #[test]
    fn defect_okuma_g169_missing_h_conflict_or_missing_g170_is_rejected() {
        let rep_no_h = verify_mutated("impeller_hub_tube_mill5.cnc", "okuma_mu5000v", |nc| {
            nc.replacen("G169 H3 (ENABLE OKUMA 5-AXIS TCP)", "G169 (MISSING H)", 1)
                .replacen("G169 H2 (ENABLE OKUMA 5-AXIS TCP)", "G169 (MISSING H)", 1)
        });
        assert!(!rep_no_h.ok);
        assert!(
            rep_no_h.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_okuma_g169_missing_h"),
            "expected gcode_okuma_g169_missing_h, got: {:?}",
            rep_no_h.issues
        );

        let rep_conflict = verify_mutated("impeller_hub_tube_mill5.cnc", "okuma_mu5000v", |nc| {
            nc.replacen(
                "G169 H",
                "CALL OO88 PX=0. PY=0. PZ=0. PH=1 PA=45. PB=0. PC=0.\nG169 H",
                1,
            )
        });
        assert!(!rep_conflict.ok);
        assert!(
            rep_conflict.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_okuma_oo88_g169_conflict"),
            "expected gcode_okuma_oo88_g169_conflict, got: {:?}",
            rep_conflict.issues
        );

        let rep_no_g170 = verify_mutated("impeller_hub_tube_mill5.cnc", "okuma_mu5000v", |nc| {
            nc.replacen("G170 (CANCEL OKUMA 5-AXIS TCP)", "(MISSING G170)", 1)
        });
        assert!(!rep_no_g170.ok);
        assert!(
            rep_no_g170.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_rtcp_uncancelled_at_end"),
            "expected gcode_rtcp_uncancelled_at_end, got: {:?}",
            rep_no_g170.issues
        );
    }

    #[test]
    fn defect_okuma_g284_missing_g71_or_with_m29_is_rejected() {
        let rep_no_g71 = verify_mutated("manifold_5sided_mill5.cnc", "okuma_mu5000v", |nc| {
            nc.replace("G71 Z12.", "(REMOVED G71)")
        });
        assert!(!rep_no_g71.ok);
        assert!(
            rep_no_g71.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_okuma_missing_g71_return"),
            "expected gcode_okuma_missing_g71_return, got: {:?}",
            rep_no_g71.issues
        );

        let rep_m29 = verify_mutated("manifold_5sided_mill5.cnc", "okuma_mu5000v", |nc| {
            nc.replacen("G284 ", "M29 S700\nG284 ", 1)
        });
        assert!(!rep_m29.ok);
        assert!(
            rep_m29.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_okuma_m29_forbidden"),
            "expected gcode_okuma_m29_forbidden, got: {:?}",
            rep_m29.issues
        );
    }

    type Basis = ([f64; 3], [f64; 3], [f64; 3]);

    fn same_basis(p: Basis, q: Basis) -> bool {
        [(p.0, q.0), (p.1, q.1), (p.2, q.2)]
            .iter()
            .all(|(x, y)| (0..3).all(|k| (x[k] - y[k]).abs() < 1e-9))
    }

    #[test]
    fn g68_2_euler_angles_name_the_same_plane_both_ways() {
        use crate::compiler_mill5::{abc_from_euler_zxz, basis_from_euler_zxz, g68_2_euler_zxz, work_plane_basis};
        // A front face (A=90) tilts about X: I0. J90. K0., not a spin about Z.
        assert_eq!(g68_2_euler_zxz(90.0, 0.0, 0.0), (0.0, 90.0, 0.0));
        // A B tilt is about Y: Z-X-Z turns the X tilt to Y and back.
        assert_eq!(g68_2_euler_zxz(0.0, 45.0, 0.0), (90.0, 45.0, -90.0));
        for (a, b, c) in [
            (90.0, 0.0, 0.0),
            (-90.0, 0.0, 180.0),
            (-35.0, 0.0, 0.0),
            (0.0, 45.0, 0.0),
            (0.0, 90.0, -90.0),
            (0.0, 180.0, 0.0),
            (0.0, 0.0, 120.0),
            (30.0, 20.0, 60.0),
        ] {
            let want = work_plane_basis(a, b, c);
            let (i, j, k) = g68_2_euler_zxz(a, b, c);
            assert!(same_basis(basis_from_euler_zxz(i, j, k), want), "A{a} B{b} C{c} -> I{i} J{j} K{k}");
            let (a2, b2, c2) = abc_from_euler_zxz(i, j, k);
            assert!(same_basis(work_plane_basis(a2, b2, c2), want), "A{a} B{b} C{c} came back as A{a2} B{b2} C{c2}");
        }
    }

    #[test]
    fn cycle800_mode_names_the_rotation_order() {
        use super::super::lexer::parse_cycle800_args;
        use crate::compiler_mill5::work_plane_basis;
        let basis = |line: &str| match parse_cycle800_args(line) {
            Some(Ok((_, b))) => b,
            other => panic!("{line}: {other:?}"),
        };
        // _MODE 27 rotates about Z, then Y, then X: ClearNC's C, B, A.
        let zyx = basis("CYCLE800(1,\"\",0,27,0.,0.,0.,30.,20.,10.,0,0,0,1)");
        assert!(same_basis(zyx, work_plane_basis(10.0, 20.0, 30.0)));
        // _MODE 57 rotates about X first, so the first angle there is an A tilt.
        let xyz = basis("CYCLE800(1,\"\",0,57,0.,0.,0.,90.,0.,0.,0,0,0,1)");
        assert!(same_basis(xyz, work_plane_basis(90.0, 0.0, 0.0)));
        assert!(parse_cycle800_args("CYCLE800()").is_none());
        assert!(matches!(
            parse_cycle800_args("CYCLE800(1,\"\",0,192,0.,0.,0.,0.,0.,90.,0,0,0,1)"),
            Some(Err(192))
        ));
    }

    #[test]
    fn defect_work_plane_in_the_wrong_rotation_convention_is_rejected() {
        // G68.2 I J K read as ClearNC's C, B, A: the front face becomes a spin about Z.
        let rep_g68 = verify_mutated("manifold_5sided_mill5.cnc", "fanuc_5axis", |nc| {
            assert!(nc.contains("I0. J90. K0."), "fanuc_5axis front face must be I0. J90. K0.");
            nc.replace("I0. J90. K0.", "I0. J0. K90.")
        });
        assert!(!rep_g68.ok && rep_g68.max_deviation_mm > 1.0, "wrong G68.2 plane passed: {:?}", rep_g68.issues);

        // CYCLE800 _MODE 57 (X, Y, Z) with the angles in C, B, A order.
        let rep_cyc = verify_mutated("manifold_5sided_mill5.cnc", "siemens_840d", |nc| {
            assert!(nc.contains(",0,27,"), "siemens_840d must emit CYCLE800 _MODE 27");
            nc.replace(",0,27,", ",0,57,")
        });
        assert!(!rep_cyc.ok && rep_cyc.max_deviation_mm > 1.0, "wrong CYCLE800 plane passed: {:?}", rep_cyc.issues);
    }

    #[test]
    fn siemens_5axis_drills_with_native_cycles_and_rejects_iso_ones() {
        for id in ["siemens_840d", "dmg_mori_dmu50_siemens", "dmg_mori_dmu65_monoblock", "hermle_c250", "hermle_c400"] {
            let res = compile_program_full(&load_example("manifold_5sided_mill5.cnc"), Some(id), None, None, Some(true), Some("standard"));
            let gcv = res.gcode_verification.as_ref().expect("gcv");
            assert!(gcv.ok, "{id} manifold gcode_verify failed: {:?}", gcv.issues);
            let nc = flatten_nc(res.gcode.as_ref().expect("gcode"));
            for native in ["CYCLE81(", "CYCLE83(", "CYCLE84("] {
                assert!(nc.contains(native), "{id} missing native {native}");
            }
            for iso in ["G81", "G83", "G84", "G80"] {
                assert!(!nc.contains(iso), "{id} must not emit ISO {iso} on Siemens");
            }
            assert!(!nc.contains("°") && !nc.contains("—"), "{id} comments must be ASCII");
        }

        let rep = verify_mutated("manifold_5sided_mill5.cnc", "siemens_840d", |nc| {
            nc.replacen("CYCLE81(", "G99 G81 X0. Y0. Z-1. R2. F100.\nCYCLE81(", 1)
        });
        assert!(
            rep.issues.iter().any(|i| i.rule == "gcode_iso_cycle_on_siemens"),
            "expected gcode_iso_cycle_on_siemens, got: {:?}",
            rep.issues
        );
    }

    #[test]
    fn defect_m29_speed_mismatch_and_cycle84_speed_mismatch_are_rejected() {
        let rep_m29 = verify_mutated("manifold_5sided_mill5.cnc", "fanuc_5axis", |nc| {
            assert!(nc.contains("M29 S700"), "fanuc_5axis manifold must emit M29 S700");
            nc.replacen("M29 S700", "M29 S600", 1)
        });
        assert!(!rep_m29.ok);
        assert!(
            rep_m29.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_m29_speed_mismatch"),
            "expected gcode_m29_speed_mismatch, got: {:?}",
            rep_m29.issues
        );

        let rep_c84 = verify_mutated("manifold_5sided_mill5.cnc", "siemens_840d", |nc| {
            assert!(nc.contains("700., 700.)"), "siemens_840d manifold must emit CYCLE84 at 700 RPM");
            nc.replacen("700., 700.)", "600., 600.)", 1)
        });
        assert!(!rep_c84.ok);
        assert!(
            rep_c84.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_tap_speed_mismatch"),
            "expected gcode_tap_speed_mismatch, got: {:?}",
            rep_c84.issues
        );
    }

    #[test]
    fn defect_pure_rotary_index_at_cut_depth_and_g682_under_rtcp_are_rejected() {
        // 1. Pure rotary rapid index (`G00 A45. C90.`) injected at cut depth without safe-Z retract
        let rep_rot = verify_mutated("impeller_hub_tube_mill5.cnc", "fanuc_5axis", |nc| {
            assert!(nc.contains("G01 X7. F948.8"), "expected pocket cut block in impeller_hub_tube_mill5");
            nc.replacen(
                "G01 X7. F948.8",
                "G01 X7. F948.8\nG00 A45. C90.",
                1,
            )
        });
        assert!(!rep_rot.ok, "pure rotary index at cut depth must be rejected");
        assert!(
            rep_rot
                .issues
                .iter()
                .any(|i| i.code == "CNC-GC02" && i.rule == "gcode_index_without_retract"),
            "expected gcode_index_without_retract on pure rotary index at cut depth, got: {:?}",
            rep_rot.issues
        );

        // 2. Fanuc G68.2 tilted work plane activated while G43.4 RTCP is still active
        let rep_twp_rtcp = verify_mutated("impeller_hub_tube_mill5.cnc", "fanuc_5axis", |nc| {
            assert!(nc.contains("G43.4 H02"), "expected G43.4 RTCP block in impeller_hub_tube_mill5");
            nc.replacen(
                "G43.4 H02 (ENABLE 5-AXIS RTCP)",
                "G43.4 H02 (ENABLE 5-AXIS RTCP)\nG68.2 X0. Y0. Z0. I0. J45. K0.",
                1,
            )
        });
        assert!(!rep_twp_rtcp.ok, "G68.2 while G43.4 RTCP is active must be rejected");
        assert!(
            rep_twp_rtcp
                .issues
                .iter()
                .any(|i| i.code == "CNC-GC02" && i.rule == "gcode_twp_with_rtcp"),
            "expected gcode_twp_with_rtcp, got: {:?}",
            rep_twp_rtcp.issues
        );
    }

    #[test]
    fn defect_haas_5axis_air_m83_leak_and_invalid_g187_rejected() {
        // 1. M83 (Auto Air Gun ON) left active at M30 without M84
        let rep_air_m30 = verify_mutated("manifold_5sided_mill5.cnc", "haas_umc750ss", |nc| {
            nc.replacen("M08", "M83 (AIR BLAST ON)", 1)
        });
        assert!(!rep_air_m30.ok, "M83 left active at M06/M30 must be rejected");
        assert!(
            rep_air_m30
                .issues
                .iter()
                .any(|i| i.code == "CNC-GC02" && i.rule == "gcode_haas_air_active"),
            "expected gcode_haas_air_active, got: {:?}",
            rep_air_m30.issues
        );

        // 2. Invalid Haas G187 P9 smoothing mode
        let rep_bad_p = verify_mutated("manifold_5sided_mill5.cnc", "haas_umc750ss", |nc| {
            assert!(nc.contains("G187 P2"), "haas_umc750ss manifold must emit G187 P2");
            nc.replacen("G187 P2", "G187 P9", 1)
        });
        assert!(!rep_bad_p.ok, "G187 P9 must be rejected");
        assert!(
            rep_bad_p
                .issues
                .iter()
                .any(|i| i.code == "CNC-GC02" && i.rule == "gcode_haas_g187_invalid_p"),
            "expected gcode_haas_g187_invalid_p, got: {:?}",
            rep_bad_p.issues
        );

        // 3. Invalid Haas G187 E0.0 non-positive tolerance
        let rep_bad_e = verify_mutated("manifold_5sided_mill5.cnc", "haas_umc750ss", |nc| {
            nc.replacen("G187 P2", "G187 P2 E0.", 1)
        });
        assert!(!rep_bad_e.ok, "G187 P2 E0. must be rejected");
        assert!(
            rep_bad_e
                .issues
                .iter()
                .any(|i| i.code == "CNC-GC02" && i.rule == "gcode_haas_g187_invalid_e"),
            "expected gcode_haas_g187_invalid_e, got: {:?}",
            rep_bad_e.issues
        );
    }
}

