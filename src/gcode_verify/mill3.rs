//! 3-Axis Milling G-Code Replay, Equivalence & Crash Verification.

use std::collections::{BTreeMap, HashMap};

use serde_json::json;

use crate::diagnostics::Severity;
use crate::expander::{EvalVal, ExpandedProgram, ExpandedSetup};
use crate::motion::{MotionPlan, Move, SetupMotion};
use crate::simulate::{simulate_program_with_resolution, SimResolution};
use crate::units::Dimension;
use crate::CompiledGcode;

use super::lexer::parse_gcode_line;
use super::{
    build_pocket_map, finalize_report, fmt_modal, parse_setup_key, parse_step_comment, q_val, r3,
    resolve_tool_name, validate_mill_arc, GcodeProgramSummary, GcodeVerificationReport,
    GcodeVerifyIssue, POS_TOL_MM,
};

#[derive(Debug, Clone)]
enum MillReplayEvent {
    ToolChange { line: usize, t: usize, h: Option<usize> },
    Pause { line: usize },
    GuidedDatum { line: usize },
    ProbeOn { line: usize },
    ProbeOff { line: usize },
    ProbeMove { line: usize, x: f64, y: f64, z: f64 },
    ProbeCycle { line: usize, p_code: i32 },
    G68On { line: usize },
    G69Cancel { line: usize },
    Rapid { line: usize, x: f64, y: f64, z: f64 },
    Linear { line: usize, x: f64, y: f64, z: f64 },
    Arc { line: usize, cw: bool, x: f64, y: f64, z: f64 },
    Tap { line: usize, x: f64, y: f64, z: f64, r: f64 },
}

impl MillReplayEvent {
    fn line(&self) -> usize {
        match *self {
            Self::ToolChange { line, .. }
            | Self::Pause { line }
            | Self::GuidedDatum { line }
            | Self::ProbeOn { line }
            | Self::ProbeOff { line }
            | Self::ProbeMove { line, .. }
            | Self::ProbeCycle { line, .. }
            | Self::G68On { line }
            | Self::G69Cancel { line }
            | Self::Rapid { line, .. }
            | Self::Linear { line, .. }
            | Self::Arc { line, .. }
            | Self::Tap { line, .. } => line,
        }
    }
    fn label(&self) -> &'static str {
        match self {
            Self::ToolChange { .. } => "tool_change (M06)",
            Self::Pause { .. } => "pause (M00)",
            Self::GuidedDatum { .. } => "guided_datum (G10 L2)",
            Self::ProbeOn { .. } => "probe_on (G65 P9832)",
            Self::ProbeOff { .. } => "probe_off (G65 P9833)",
            Self::ProbeMove { .. } => "probe_move (G65 P9810)",
            Self::ProbeCycle { .. } => "probe_cycle (G65)",
            Self::G68On { .. } => "coord_rotation (G68)",
            Self::G69Cancel { .. } => "coord_rotation_cancel (G69)",
            Self::Rapid { .. } => "rapid (G00)",
            Self::Linear { .. } => "linear (G01)",
            Self::Arc { cw: true, .. } => "arc_cw (G02)",
            Self::Arc { cw: false, .. } => "arc_ccw (G03)",
            Self::Tap { .. } => "rigid_tap (G84)",
        }
    }
}

pub fn verify_mill_gcode(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    resolution: SimResolution,
) -> GcodeVerificationReport {
    let pocket_map = build_pocket_map(plan, tooling_map);
    let all_tool_names: Vec<String> = prog.tools.keys().cloned().collect();

    let nc_map: BTreeMap<String, String> = match gcode {
        CompiledGcode::Setups(m) => m.clone(),
        CompiledGcode::Single(s) => {
            let mut m = BTreeMap::new();
            m.insert("setup_1".into(), s.clone());
            m
        }
    };

    let mut all_issues: Vec<GcodeVerifyIssue> = Vec::new();
    let mut prog_summaries: Vec<GcodeProgramSummary> = Vec::new();
    let mut replayed_setups: Vec<SetupMotion> = Vec::new();
    let mut setup_key_by_idx: HashMap<usize, String> = HashMap::new();
    let mut total_replayed_moves = 0usize;
    let mut global_max_dev = 0.0f64;

    for (prog_key, nc_text) in &nc_map {
        let setup_idx = parse_setup_key(prog_key).unwrap_or(1);
        setup_key_by_idx.insert(setup_idx, prog_key.clone());
        let expected_setup = plan.setups.iter().find(|s| s.index == setup_idx);
        let exp_setup = prog.setups.get(setup_idx.saturating_sub(1));

        let (summary, mut issues, replayed_sm) = replay_and_verify_mill_setup(
            prog_key,
            nc_text,
            controller,
            setup_idx,
            prog,
            exp_setup,
            expected_setup,
            &pocket_map,
            &all_tool_names,
        );
        total_replayed_moves += summary.replayed_moves;
        global_max_dev = global_max_dev.max(summary.max_deviation_mm);
        prog_summaries.push(summary);
        all_issues.append(&mut issues);
        replayed_setups.push(replayed_sm);
    }

    replayed_setups.sort_by_key(|s| s.index);

    let replayed_plan = MotionPlan {
        program_name: plan.program_name.clone(),
        flavor: plan.flavor.clone(),
        material: plan.material.clone(),
        tools_used: plan.tools_used.clone(),
        setups: replayed_setups,
    };

    let gcode_sim = if !replayed_plan.setups.is_empty() && !prog.setups.is_empty() {
        let sim = simulate_program_with_resolution(prog, &replayed_plan, resolution);
        for c in &sim.collisions {
            let pkey = setup_key_by_idx
                .get(&c.setup_index)
                .cloned()
                .unwrap_or_else(|| format!("setup_{}", c.setup_index));
            if let Some(ps) = prog_summaries.iter_mut().find(|p| p.program_key == pkey) {
                ps.sim_collisions += 1;
                ps.ok = false;
            }
            all_issues.push(GcodeVerifyIssue {
                code: "CNC-GC05".into(),
                severity: Severity::Error,
                rule: format!("gcode_{}", c.kind),
                program_key: pkey,
                gcode_line: c.source_line,
                message: format!("[G-code Replay {}] {}", c.code, c.message),
                hint: Some(
                    "Emitted G-code caused a simulated crash against stock, tool shank, or workholding."
                        .into(),
                ),
                setup_index: Some(c.setup_index),
                source_line: None,
            });
        }
        Some(sim)
    } else {
        None
    };

    finalize_report(
        controller,
        &prog.flavor,
        total_replayed_moves,
        global_max_dev,
        prog_summaries,
        all_issues,
        gcode_sim,
    )
}

#[allow(clippy::too_many_arguments)]
fn replay_and_verify_mill_setup(
    program_key: &str,
    nc_text: &str,
    controller: &str,
    setup_idx: usize,
    prog: &ExpandedProgram,
    exp_setup: Option<&ExpandedSetup>,
    expected_setup: Option<&SetupMotion>,
    pocket_map: &HashMap<String, usize>,
    all_tool_names: &[String],
) -> (GcodeProgramSummary, Vec<GcodeVerifyIssue>, SetupMotion) {
    let mut issues: Vec<GcodeVerifyIssue> = Vec::new();
    let lines: Vec<&str> = nc_text.lines().collect();

    let retract_z = exp_setup
        .and_then(|s| q_val(s.safety.get("retract_z"), &[Dimension::Length]))
        .unwrap_or(25.0);
    let setup_has_clamp_swap = exp_setup.is_some_and(|s| {
        s.steps
            .iter()
            .any(|st| st.ops.iter().any(|op| op.kind == "clamp_swap"))
    });
    let orientation = expected_setup
        .map(|s| s.orientation.clone())
        .or_else(|| exp_setup.map(|s| s.orientation.clone()))
        .unwrap_or_else(|| "+Z".into());

    let stock_half_xy: Option<(f64, f64)> = match prog.stock.get("size") {
        Some(EvalVal::Tuple(t)) if t.len() == 3 => Some((
            t[0].as_qty().map(|q| q.value / 2.0).unwrap_or(50.0),
            t[1].as_qty().map(|q| q.value / 2.0).unwrap_or(50.0),
        )),
        _ => None,
    };

    let mut saw_o = false;
    let mut saw_m30 = false;
    let mut metric_g21 = false;
    let mut plane_g17 = false;
    let mut abs_g90 = false;
    let mut active_work_offset: Option<String> = None;
    let mut active_g52: [f64; 3] = [0.0, 0.0, 0.0];
    let mut saw_g52_cancel = false;
    let mut g68_active = false;
    let mut g05_active = false;
    let mut probe_active = false;

    let mut active_tool_t: Option<usize> = None;
    let mut staged_tool_t: Option<usize> = None;
    let mut active_tool_name: Option<String> = None;
    let mut h_active = false;
    let mut spindle_on = false;
    let mut feed: Option<f64> = None;
    let mut motion_mode: Option<i32> = None;
    let mut m29_pending = false;
    let mut in_canned_cycle = false;
    let mut z_at_home = false;

    let machine_profile = crate::machines::resolve_machine(controller);
    let require_g52_cancel = machine_profile
        .as_ref()
        .map(|m| m.options.emit_g52_reset)
        .unwrap_or(controller == "mitsubishi_m80");
    let tap_style = machine_profile
        .as_ref()
        .map(|m| m.options.rigid_tap_style)
        .unwrap_or_else(|| {
            if matches!(controller, "fanuc_mill" | "mazak_matrix_nexus2") {
                crate::machines::RigidTapStyle::FanucM29
            } else {
                crate::machines::RigidTapStyle::MitsubishiCommaR1
            }
        });

    let mut cur_x = 0.0f64;
    let mut cur_y = 0.0f64;
    let mut cur_z = retract_z;

    let mut cur_step_index = 1usize;
    let mut cur_step_title = String::from("G-code Replay");

    let mut events: Vec<MillReplayEvent> = Vec::new();
    let mut sim_moves: Vec<Move> = Vec::new();

    for (idx0, raw) in lines.iter().enumerate() {
        let line_no = idx0 + 1;
        let pl = parse_gcode_line(line_no, raw, program_key, Some(setup_idx), &mut issues);

        if let Some((si, st)) = parse_step_comment(&pl.comments) {
            cur_step_index = si;
            cur_step_title = st;
        }
        if pl.is_macro_b {
            continue;
        }
        if pl.program_number.is_some() {
            saw_o = true;
        }

        if let Some(f) = pl.f {
            feed = Some(f);
        }
        if pl.has_m(29) {
            m29_pending = true;
            spindle_on = true;
        }
        if pl.has_m(3) || pl.has_m(4) {
            if probe_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Spindle start (M03/M04) issued while touch probe is active!".into(),
                    hint: Some("Turn off and unload the touch probe (G65 P9833 + M06) before starting spindle.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            spindle_on = true;
        }
        if pl.has_m(5) {
            spindle_on = false;
        }

        if pl.has_m(30) {
            saw_m30 = true;
            if in_canned_cycle {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Program ended (M30) while canned cycle G84 was still active (missing G80).".into(),
                    hint: Some("Emit G80 to cancel the tapping/drilling cycle before M30.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if probe_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Program ended (M30) while touch probe remained active (missing G65 P9833).".into(),
                    hint: Some("Switch off probe with G65 P9833 before program end.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if g68_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Active G68 coordinate rotation was not cancelled with G69 before M30.".into(),
                    hint: Some("Always cancel G68 rotation with G69 before ending the setup.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if g05_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "High-speed contour smoothing (G05 / G05.1 / G187) was not cancelled before M30.".into(),
                    hint: Some("Always cancel high-speed smoothing (G05 P0, G05.1 Q0, or G187) before M30.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if active_g52.iter().any(|&v| v.abs() > 1e-4) {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Active G52 shift was not cancelled with G52 X0. Y0. Z0. before M30.".into(),
                    hint: Some("Emit G52 X0. Y0. Z0. before M30.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if require_g52_cancel && !saw_g52_cancel {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Mitsubishi M80 program is missing G52 X0. Y0. Z0. safety cancel.".into(),
                    hint: Some("Emit G52 X0. Y0. Z0. at header and before M30 on Mitsubishi M80.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if spindle_on {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Spindle was not stopped with M05 before M30.".into(),
                    hint: Some("Emit M05 before M30.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            continue;
        }

        for &g in &pl.g_codes {
            match g {
                21 => metric_g21 = true,
                17 => plane_g17 = true,
                90 => abs_g90 = true,
                91 => abs_g90 = false,
                49 => h_active = false,
                54..=59 => active_work_offset = Some(format!("G{g}")),
                80 => {
                    in_canned_cycle = false;
                    motion_mode = Some(80);
                }
                0 | 1 | 2 | 3 | 84 => motion_mode = Some(g),
                _ => {}
            }
        }

        // G10 L2 P.. datum write (Guided Macro B or two-hole probe)
        if pl.has_g(10) {
            if pl.l == Some(2) {
                events.push(MillReplayEvent::GuidedDatum { line: line_no });
            }
            continue;
        }

        // G68 / G69 coordinate rotation
        if pl.has_g(68) {
            g68_active = true;
            events.push(MillReplayEvent::G68On { line: line_no });
            continue;
        }
        if pl.has_g(69) {
            g68_active = false;
            events.push(MillReplayEvent::G69Cancel { line: line_no });
            continue;
        }

        // G65 Renishaw touch-probe macro cycles
        if pl.has_g(65) {
            let p_code = pl.p.map(|v| v.round() as i32).unwrap_or(0);
            if spindle_on {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Touch-probe macro G65 P{p_code} executed while spindle is spinning!"),
                    hint: Some("Stop spindle (M05) before activating or running any touch-probe macro.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            match p_code {
                9832 => {
                    probe_active = true;
                    events.push(MillReplayEvent::ProbeOn { line: line_no });
                }
                9833 => {
                    probe_active = false;
                    events.push(MillReplayEvent::ProbeOff { line: line_no });
                }
                9810 => {
                    if !probe_active {
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_unsafe_modal_state".into(),
                            program_key: program_key.into(),
                            gcode_line: line_no,
                            message: "Protected probe move G65 P9810 executed before probe-on (G65 P9832).".into(),
                            hint: None,
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    let nx = pl.x.unwrap_or(cur_x);
                    let ny = pl.y.unwrap_or(cur_y);
                    let nz = pl.z.unwrap_or(cur_z);
                    cur_x = nx;
                    cur_y = ny;
                    cur_z = nz;
                    z_at_home = false;
                    events.push(MillReplayEvent::ProbeMove {
                        line: line_no,
                        x: nx,
                        y: ny,
                        z: nz,
                    });
                }
                9811 | 9812 | 9814 | 9823 | 9843 => {
                    if !probe_active {
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_unsafe_modal_state".into(),
                            program_key: program_key.into(),
                            gcode_line: line_no,
                            message: format!("Probe measurement G65 P{p_code} executed before probe-on (G65 P9832)."),
                            hint: None,
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    events.push(MillReplayEvent::ProbeCycle {
                        line: line_no,
                        p_code,
                    });
                }
                _ => {}
            }
            continue;
        }

        // G52 local coordinate shift
        if pl.has_g(52) {
            let sx = pl.x.unwrap_or(0.0);
            let sy = pl.y.unwrap_or(0.0);
            let sz = pl.z.unwrap_or(0.0);
            active_g52 = [sx, sy, sz];
            if sx.abs() <= 1e-4 && sy.abs() <= 1e-4 && sz.abs() <= 1e-4 {
                saw_g52_cancel = true;
            }
            continue;
        }

        // G28 home return
        if pl.has_g(28) {
            if pl.z.is_some() {
                z_at_home = true;
                cur_z = retract_z;
            }
            continue;
        }

        // High-speed contour control smoothing:
        // - Mazak Matrix Nexus 2: G05 P2 on, G05 P0 off
        // - FANUC AICC / Makino SGI.5: G05.1 Q1 on, G05.1 Q0 off
        // - Haas NGC: G187 P2 on, G187 (no P) off
        if pl.has_g(5) {
            let p_val = pl.p.map(|v| v.round() as i32).unwrap_or(0);
            g05_active = p_val > 0;
            continue;
        }
        if pl.has_g_sub(5, 1) {
            let q_val = pl.q.map(|v| v.round() as i32).unwrap_or(0);
            g05_active = q_val > 0;
            continue;
        }
        if pl.has_g(187) {
            g05_active = pl.p.is_some();
            continue;
        }

        // G04 dwell
        if pl.has_g(4) {
            let valid_dwell = pl.x.is_some_and(|v| v >= 0.0) || pl.p.is_some_and(|v| v >= 0.0);
            if !valid_dwell {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "G04 dwell block is missing a non-negative X or P duration.".into(),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            continue;
        }

        // G43 tool length offset
        if pl.has_g(43) {
            if let Some(h) = pl.h.filter(|&v| v > 0) {
                h_active = true;
                if let Some(MillReplayEvent::ToolChange { h: ev_h, .. }) = events.last_mut() {
                    if ev_h.is_none() {
                        *ev_h = Some(h as usize);
                    }
                }
            } else {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "G43 tool length compensation is missing a valid positive H register.".into(),
                    hint: Some("Emit G43 H<offset> immediately after T<tool> M06.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            continue;
        }

        // Pre-staged tool selection
        if pl.t.is_some() && !pl.has_m(6) {
            if let Some(t) = pl.t.filter(|&v| v > 0) {
                staged_tool_t = Some(t as usize);
            }
        }

        // M06 tool change
        if pl.has_m(6) {
            if g05_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Tool change M06 issued while G05 P2 high-speed smoothing is still active.".into(),
                    hint: Some("Cancel high-speed smoothing with G05 P0 before M06.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if !z_at_home {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Tool change M06 issued without preceding safe Z home retract (G91 G28 Z0.).".into(),
                    hint: Some("Retract spindle to machine home with G91 G28 Z0. before M06.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            let t_num = pl
                .t
                .filter(|&v| v > 0)
                .map(|v| v as usize)
                .or(staged_tool_t.take())
                .unwrap_or(0);
            if t_num == 0 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Tool change M06 is missing a valid T<pocket> number.".into(),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            } else {
                active_tool_t = Some(t_num);
                h_active = false;
                active_tool_name = resolve_tool_name(t_num, &pl.comments, pocket_map, all_tool_names);
                events.push(MillReplayEvent::ToolChange {
                    line: line_no,
                    t: t_num,
                    h: None,
                });
                sim_moves.push(Move {
                    kind: "tool_change".into(),
                    tool_name: active_tool_name.clone(),
                    setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    op_kind: "tool_change".into(),
                    source_line: line_no,
                    ..Default::default()
                });
            }
            continue;
        }

        // M00 operator pause / clamp swap / reclamp
        if pl.has_m(0) {
            if g05_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Program pause M00 issued while G05 P2 high-speed smoothing is still active.".into(),
                    hint: Some("Cancel high-speed smoothing with G05 P0 before M00.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if !z_at_home {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Program pause M00 issued without preceding safe Z retract (G91 G28 Z0.).".into(),
                    hint: Some("Always retract Z to home before pausing for operator action.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            events.push(MillReplayEvent::Pause { line: line_no });
            let reason = pl.comments.first().cloned().unwrap_or_else(|| "M00".into());
            let is_clamp_swap = setup_has_clamp_swap
                || reason.to_ascii_uppercase().contains("CLAMP")
                || cur_step_title.to_ascii_uppercase().contains("CLAMP");
            sim_moves.push(Move {
                kind: "pause".into(),
                setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                step_index: cur_step_index,
                step_title: cur_step_title.clone(),
                op_kind: if is_clamp_swap { "clamp_swap".into() } else { "pause".into() },
                source_line: line_no,
                meta: json!({ "reason": reason }),
                ..Default::default()
            });
            continue;
        }

        // Rigid tapping cycle (G84)
        if pl.has_g(84) {
            in_canned_cycle = true;
            if g05_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Rigid tap cycle G84 executed while G05 P2 high-speed smoothing is active.".into(),
                    hint: Some("Cancel high-speed smoothing with G05 P0 before canned cycles.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if !abs_g90 || !metric_g21 || !plane_g17 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Rigid tap cycle G84 executed without G21/G17/G90 safety modes active.".into(),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if !h_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Rigid tap cycle G84 executed without active G43 H.. tool length offset.".into(),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if tap_style == crate::machines::RigidTapStyle::FanucM29 && !m29_pending {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Rigid tap G84 is missing preceding M29 S.. spindle synchronization.".into(),
                    hint: Some("Emit M29 S<rpm> immediately before G84 on Fanuc and Mazak Matrix Nexus 2 controllers.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if tap_style == crate::machines::RigidTapStyle::MitsubishiCommaR1 && pl.has_comma_word('R').is_none() {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Mitsubishi M80 rigid tap G84 is missing ',R1' rigid sync word.".into(),
                    hint: Some("Include ,R1 on G84 blocks for Mitsubishi M80 rigid tapping.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if feed.unwrap_or(0.0) <= 0.0 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Rigid tap G84 has missing or zero feed/pitch F value.".into(),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            m29_pending = false;

            let tx = pl.x.unwrap_or(cur_x);
            let ty = pl.y.unwrap_or(cur_y);
            let tz = pl.z.unwrap_or(cur_z);
            let r_plane = pl.r.unwrap_or(cur_z);
            z_at_home = false;

            events.push(MillReplayEvent::Tap {
                line: line_no,
                x: tx,
                y: ty,
                z: tz,
                r: r_plane,
            });
            sim_moves.push(Move {
                kind: "cycle_tap".into(),
                x: Some(tx),
                y: Some(ty),
                z: Some(tz),
                feed,
                tool_name: active_tool_name.clone(),
                setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                step_index: cur_step_index,
                step_title: cur_step_title.clone(),
                op_kind: "tap".into(),
                source_line: line_no,
                meta: json!({ "r_plane_mm": r_plane }),
                ..Default::default()
            });
            cur_x = tx;
            cur_y = ty;
            cur_z = r_plane;
            continue;
        }

        // Standard motion blocks: G00, G01, G02, G03
        let is_motion_g = pl.g_codes.iter().any(|g| matches!(g, 0 | 1 | 2 | 3));
        if is_motion_g || (pl.has_axis_word() && matches!(motion_mode, Some(0 | 1 | 2 | 3))) {
            let mode = pl
                .g_codes
                .iter()
                .rev()
                .find(|g| matches!(g, 0 | 1 | 2 | 3))
                .copied()
                .or(motion_mode)
                .unwrap_or(0);

            if in_canned_cycle {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Motion G{mode:02} issued while canned cycle G84 is still active (missing G80)."),
                    hint: Some("Cancel canned cycles with G80 before issuing G00/G01/G02/G03.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }

            if !abs_g90 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Motion G{mode:02} executed in incremental G91 mode (missing G90 after G28)."),
                    hint: Some("Restore G90 absolute positioning immediately after G91 G28 Z0.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }

            let next_x = if abs_g90 { pl.x.unwrap_or(cur_x) } else { cur_x + pl.x.unwrap_or(0.0) };
            let next_y = if abs_g90 { pl.y.unwrap_or(cur_y) } else { cur_y + pl.y.unwrap_or(0.0) };
            let next_z = if abs_g90 { pl.z.unwrap_or(cur_z) } else { cur_z + pl.z.unwrap_or(0.0) };

            if pl.z.is_some() {
                z_at_home = false;
            }

            if mode != 0 {
                if probe_active {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Cutting move G{mode:02} issued while touch probe is active!"),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if !metric_g21 || !plane_g17 {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Cutting move G{mode:02} executed before G21/G17 safety header."),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if active_tool_t.is_none() || !h_active {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Cutting move G{mode:02} executed without active G43 tool length offset."),
                        hint: Some("Activate tool length compensation (G43 H..) after tool change before cutting.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if !spindle_on {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Cutting move G{mode:02} executed while spindle is stopped."),
                        hint: Some("Start spindle (S.. M03) before any feed/arc cut.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if feed.unwrap_or(0.0) <= 0.0 {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Cutting move G{mode:02} has missing or zero feedrate F."),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
            }

            if mode == 2 || mode == 3 {
                validate_mill_arc(
                    line_no,
                    program_key,
                    setup_idx,
                    cur_x,
                    cur_y,
                    next_x,
                    next_y,
                    pl.i,
                    pl.j,
                    pl.r,
                    &mut issues,
                );
            }

            match mode {
                0 => events.push(MillReplayEvent::Rapid { line: line_no, x: next_x, y: next_y, z: next_z }),
                1 => events.push(MillReplayEvent::Linear { line: line_no, x: next_x, y: next_y, z: next_z }),
                2 | 3 => events.push(MillReplayEvent::Arc {
                    line: line_no,
                    cw: mode == 2,
                    x: next_x,
                    y: next_y,
                    z: next_z,
                }),
                _ => {}
            }

            let tool_type = active_tool_name
                .as_deref()
                .and_then(|n| prog.tools.get(n))
                .and_then(|tf| tf.get("type"))
                .and_then(EvalVal::as_str)
                .unwrap_or("");
            let tool_r = active_tool_name
                .as_deref()
                .and_then(|n| prog.tools.get(n))
                .and_then(|tf| q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter]))
                .unwrap_or(10.0)
                / 2.0;

            let near_stock_edge = stock_half_xy.is_some_and(|(hx, hy)| {
                next_x.abs() >= (hx - tool_r - 2.0) || next_y.abs() >= (hy - tool_r - 2.0)
            });

            let op_kind = if mode == 0 {
                "rapid"
            } else if matches!(tool_type, "flat_end_mill" | "ball_end_mill") {
                if near_stock_edge || cur_step_title.to_ascii_uppercase().contains("OUTER") {
                    "profile_outside"
                } else {
                    "pocket"
                }
            } else if matches!(tool_type, "twist_drill" | "spot_drill") {
                "drill"
            } else if tool_type == "face_mill" {
                "face_mill"
            } else {
                "cut"
            };

            let sim_kind = match mode {
                0 => "rapid",
                1 => "linear",
                2 => "arc_cw",
                3 => "arc_ccw",
                _ => "linear",
            };

            // Skip simulating probe-stylus retract rapids as cutter rapids
            let is_probe_tool = tool_type == "touch_probe" || tool_type == "probe";
            if !is_probe_tool {
                sim_moves.push(Move {
                    kind: sim_kind.into(),
                    x: Some(next_x),
                    y: Some(next_y),
                    z: Some(next_z),
                    i: pl.i,
                    j: pl.j,
                    r: pl.r,
                    feed,
                    tool_name: active_tool_name.clone(),
                    setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    op_kind: op_kind.into(),
                    source_line: line_no,
                    ..Default::default()
                });
            }

            cur_x = next_x;
            cur_y = next_y;
            cur_z = next_z;
        }
    }

    if !saw_o {
        issues.push(GcodeVerifyIssue {
            code: "CNC-GC01".into(),
            severity: Severity::Error,
            rule: "gcode_syntax_error".into(),
            program_key: program_key.into(),
            gcode_line: 1,
            message: "G-code program is missing an O<number> program header.".into(),
            hint: None,
            setup_index: Some(setup_idx),
            source_line: None,
        });
    }
    if !saw_m30 {
        issues.push(GcodeVerifyIssue {
            code: "CNC-GC01".into(),
            severity: Severity::Error,
            rule: "gcode_syntax_error".into(),
            program_key: program_key.into(),
            gcode_line: lines.len().max(1),
            message: "G-code program is missing an M30 program-end block.".into(),
            hint: None,
            setup_index: Some(setup_idx),
            source_line: None,
        });
    }

    let modal_errors = issues.iter().filter(|i| i.severity == Severity::Error).count();

    let mut max_dev = 0.0f64;
    let eq_start = issues.len();
    if let Some(exp) = expected_setup {
        if active_work_offset.as_deref() != Some(exp.work_offset.as_str()) {
            issues.push(GcodeVerifyIssue {
                code: "CNC-GC04".into(),
                severity: Severity::Error,
                rule: "gcode_motion_mismatch".into(),
                program_key: program_key.into(),
                gcode_line: 1,
                message: format!(
                    "Work offset mismatch: G-code selected {:?}, expected '{}'.",
                    active_work_offset, exp.work_offset
                ),
                hint: Some("Verify setup work_offset in post-processor.".into()),
                setup_index: Some(setup_idx),
                source_line: None,
            });
        }

        let expected_events = expand_expected_mill_events(exp, retract_z, pocket_map);
        max_dev = compare_mill_events(program_key, setup_idx, &expected_events, &events, &mut issues);
    }
    let equivalence_errors = issues[eq_start..]
        .iter()
        .filter(|i| i.severity == Severity::Error)
        .count();

    let summary = GcodeProgramSummary {
        program_key: program_key.to_string(),
        kind: "mill_setup".into(),
        ok: modal_errors == 0 && equivalence_errors == 0,
        total_lines: lines.len(),
        replayed_moves: events.len(),
        modal_errors,
        equivalence_errors,
        sim_collisions: 0,
        part_gouges: 0,
        max_deviation_mm: r3(max_dev),
    };

    let replayed_sm = SetupMotion {
        index: setup_idx,
        title: expected_setup
            .map(|s| s.title.clone())
            .unwrap_or_else(|| format!("Setup {setup_idx}")),
        orientation,
        work_offset: active_work_offset.unwrap_or_else(|| "G54".into()),
        moves: sim_moves,
    };

    (summary, issues, replayed_sm)
}

fn expand_expected_mill_events(
    setup: &SetupMotion,
    retract_z: f64,
    pocket_map: &HashMap<String, usize>,
) -> Vec<MillReplayEvent> {
    let mut out = Vec::new();
    let mut cx = 0.0f64;
    let mut cy = 0.0f64;
    let mut cz = retract_z;
    let mut mx: Option<String> = None;
    let mut my: Option<String> = None;
    let mut mz: Option<String> = None;

    for mv in &setup.moves {
        match mv.kind.as_str() {
            "tool_change" => {
                let tn = mv.tool_name.as_deref().unwrap_or("TOOL");
                let pk = pocket_map.get(tn).copied().unwrap_or(1);
                cz = retract_z;
                mx = None;
                my = None;
                mz = None;
                out.push(MillReplayEvent::ToolChange {
                    line: mv.source_line,
                    t: pk,
                    h: Some(pk),
                });
            }
            "pause" => {
                cz = retract_z;
                mx = None;
                my = None;
                mz = None;
                if mv.meta["seed_kind"].as_str() == Some("operator_seed")
                    && mv.meta["mode"].as_str() == Some("probe")
                {
                    // Operator seed bootstrap emits `#3006=1` + `#121/#122` Macro B lines (no M00 / G10 L2).
                } else if mv.meta["mode"].as_str() == Some("guided_macro")
                    || mv.meta["guided_macro"].as_bool().unwrap_or(false)
                {
                    let two_feat = mv.meta["two_feature_mode"].as_bool().unwrap_or(false);
                    let g68_act = mv.meta["g68_active"].as_bool().unwrap_or(false);
                    out.push(MillReplayEvent::GuidedDatum { line: mv.source_line });
                    if two_feat || g68_act {
                        out.push(MillReplayEvent::G68On { line: mv.source_line });
                    }
                } else {
                    out.push(MillReplayEvent::Pause { line: mv.source_line });
                }
            }
            "probe" => {
                mx = None;
                my = None;
                mz = None;
                let cycle = mv.meta["probe_cycle"].as_str().unwrap_or("visual");
                match cycle {
                    "on" => out.push(MillReplayEvent::ProbeOn { line: mv.source_line }),
                    "off" => {
                        out.push(MillReplayEvent::ProbeOff { line: mv.source_line });
                        if let Some(z) = mv.z {
                            cz = z;
                            out.push(MillReplayEvent::Rapid {
                                line: mv.source_line,
                                x: cx,
                                y: cy,
                                z: cz,
                            });
                        }
                    }
                    "protected" | "protected_xy" => {
                        cx = mv.x.unwrap_or(cx);
                        cy = mv.y.unwrap_or(cy);
                        cz = mv.z.unwrap_or(cz);
                        out.push(MillReplayEvent::ProbeMove {
                            line: mv.source_line,
                            x: cx,
                            y: cy,
                            z: cz,
                        });
                    }
                    "coarse_outer" | "rect_web" | "rect_pocket" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9812 });
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9812 });
                    }
                    "bore" | "boss" | "two_hole_a" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9814 });
                    }
                    "two_hole_b" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9814 });
                        out.push(MillReplayEvent::GuidedDatum { line: mv.source_line });
                        out.push(MillReplayEvent::G68On { line: mv.source_line });
                    }
                    "slot_center" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9812 });
                    }
                    "arc_three_point" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9823 });
                    }
                    "edge_angle" | "slot_angle" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9843 });
                        out.push(MillReplayEvent::G68On { line: mv.source_line });
                    }
                    "surface_z" | "shelf_z" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9811 });
                    }
                    _ => {}
                }
            }
            "g69_cancel" => {
                mx = None;
                my = None;
                mz = None;
                out.push(MillReplayEvent::G69Cancel { line: mv.source_line });
            }
            "rapid" => {
                let fx = mv.x.map(fmt_modal);
                let fy = mv.y.map(fmt_modal);
                let fz = mv.z.map(fmt_modal);
                let changed = fx.as_ref().is_some_and(|s| mx.as_deref() != Some(s.as_str()))
                    || fy.as_ref().is_some_and(|s| my.as_deref() != Some(s.as_str()))
                    || fz.as_ref().is_some_and(|s| mz.as_deref() != Some(s.as_str()));
                if changed {
                    cx = mv.x.unwrap_or(cx);
                    cy = mv.y.unwrap_or(cy);
                    cz = mv.z.unwrap_or(cz);
                    if let Some(s) = fx { mx = Some(s); }
                    if let Some(s) = fy { my = Some(s); }
                    if let Some(s) = fz { mz = Some(s); }
                    out.push(MillReplayEvent::Rapid {
                        line: mv.source_line,
                        x: cx,
                        y: cy,
                        z: cz,
                    });
                }
            }
            "linear" => {
                let fx = mv.x.map(fmt_modal);
                let fy = mv.y.map(fmt_modal);
                let fz = mv.z.map(fmt_modal);
                let changed = fx.as_ref().is_some_and(|s| mx.as_deref() != Some(s.as_str()))
                    || fy.as_ref().is_some_and(|s| my.as_deref() != Some(s.as_str()))
                    || fz.as_ref().is_some_and(|s| mz.as_deref() != Some(s.as_str()));
                if changed {
                    cx = mv.x.unwrap_or(cx);
                    cy = mv.y.unwrap_or(cy);
                    cz = mv.z.unwrap_or(cz);
                    if let Some(s) = fx { mx = Some(s); }
                    if let Some(s) = fy { my = Some(s); }
                    if let Some(s) = fz { mz = Some(s); }
                    out.push(MillReplayEvent::Linear {
                        line: mv.source_line,
                        x: cx,
                        y: cy,
                        z: cz,
                    });
                }
            }
            "arc_cw" | "arc_ccw" => {
                cx = mv.x.unwrap_or(cx);
                cy = mv.y.unwrap_or(cy);
                cz = mv.z.unwrap_or(cz);
                if let Some(x) = mv.x { mx = Some(fmt_modal(x)); }
                if let Some(y) = mv.y { my = Some(fmt_modal(y)); }
                if let Some(z) = mv.z { mz = Some(fmt_modal(z)); }
                out.push(MillReplayEvent::Arc {
                    line: mv.source_line,
                    cw: mv.kind == "arc_cw",
                    x: cx,
                    y: cy,
                    z: cz,
                });
            }
            "cycle_drill" => {
                let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(2.0);
                let z_bot = mv.z.unwrap_or(-5.0);
                out.push(MillReplayEvent::Rapid { line: mv.source_line, x: cx, y: cy, z: r_plane });
                out.push(MillReplayEvent::Linear { line: mv.source_line, x: cx, y: cy, z: z_bot });
                out.push(MillReplayEvent::Rapid { line: mv.source_line, x: cx, y: cy, z: r_plane });
                cz = r_plane;
                mx = None;
                my = None;
                mz = None;
            }
            "cycle_peck" => {
                let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(2.0);
                let z_bot = mv.z.unwrap_or(-10.0);
                let peck = mv.meta["peck_mm"].as_f64().unwrap_or(3.0).max(0.5);
                out.push(MillReplayEvent::Rapid { line: mv.source_line, x: cx, y: cy, z: r_plane });
                let mut z_cur = r_plane;
                while z_cur > z_bot + 1e-6 {
                    let z_next = (z_cur - peck).max(z_bot);
                    out.push(MillReplayEvent::Linear { line: mv.source_line, x: cx, y: cy, z: z_next });
                    out.push(MillReplayEvent::Rapid { line: mv.source_line, x: cx, y: cy, z: r_plane });
                    z_cur = z_next;
                }
                cz = r_plane;
                mx = None;
                my = None;
                mz = None;
            }
            "cycle_tap" => {
                let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(2.0);
                let z_bot = mv.z.unwrap_or(-10.0);
                out.push(MillReplayEvent::Rapid { line: mv.source_line, x: cx, y: cy, z: r_plane });
                out.push(MillReplayEvent::Tap {
                    line: mv.source_line,
                    x: cx,
                    y: cy,
                    z: z_bot,
                    r: r_plane,
                });
                cz = r_plane;
                mx = None;
                my = None;
                mz = None;
            }
            _ => {}
        }
    }
    out
}

fn compare_mill_events(
    program_key: &str,
    setup_idx: usize,
    expected: &[MillReplayEvent],
    actual: &[MillReplayEvent],
    issues: &mut Vec<GcodeVerifyIssue>,
) -> f64 {
    let mut max_dev = 0.0f64;
    let n = expected.len().min(actual.len());
    let mut reported = 0usize;
    const MAX_MISMATCH_ISSUES: usize = 8;

    for idx in 0..n {
        if reported >= MAX_MISMATCH_ISSUES {
            break;
        }
        match (&expected[idx], &actual[idx]) {
            (
                MillReplayEvent::ToolChange { t: et, h: eh, line: src_ln },
                MillReplayEvent::ToolChange { t: at, h: ah, line: gc_ln },
            ) => {
                if et != at || (*eh).is_some() && eh != ah {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!(
                            "Tool/offset mismatch: G-code called T{at:02}/H{:?}, expected T{et:02}/H{:?}.",
                            ah, eh
                        ),
                        hint: Some("Check tooling register assignments in post-processor.".into()),
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (MillReplayEvent::Pause { .. }, MillReplayEvent::Pause { .. })
            | (MillReplayEvent::GuidedDatum { .. }, MillReplayEvent::GuidedDatum { .. })
            | (MillReplayEvent::ProbeOn { .. }, MillReplayEvent::ProbeOn { .. })
            | (MillReplayEvent::ProbeOff { .. }, MillReplayEvent::ProbeOff { .. })
            | (MillReplayEvent::G68On { .. }, MillReplayEvent::G68On { .. })
            | (MillReplayEvent::G69Cancel { .. }, MillReplayEvent::G69Cancel { .. }) => {}
            (
                MillReplayEvent::ProbeCycle { p_code: ep, line: src_ln },
                MillReplayEvent::ProbeCycle { p_code: ap, line: gc_ln },
            ) => {
                if ep != ap {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!("Probe macro mismatch: G-code emitted P{ap}, expected P{ep}."),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (
                MillReplayEvent::ProbeMove { x: ex, y: ey, z: ez, line: src_ln },
                MillReplayEvent::ProbeMove { x: ax, y: ay, z: az, line: gc_ln },
            )
            | (
                MillReplayEvent::Rapid { x: ex, y: ey, z: ez, line: src_ln },
                MillReplayEvent::Rapid { x: ax, y: ay, z: az, line: gc_ln },
            )
            | (
                MillReplayEvent::Linear { x: ex, y: ey, z: ez, line: src_ln },
                MillReplayEvent::Linear { x: ax, y: ay, z: az, line: gc_ln },
            ) => {
                let d = ((ex - ax).powi(2) + (ey - ay).powi(2) + (ez - az).powi(2)).sqrt();
                max_dev = max_dev.max(d);
                if d > POS_TOL_MM {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!(
                            "{} endpoint diverged by {:.3}mm: G-code ({:.3}, {:.3}, {:.3}) vs ClearNC ({:.3}, {:.3}, {:.3}).",
                            actual[idx].label(),
                            d,
                            ax,
                            ay,
                            az,
                            ex,
                            ey,
                            ez
                        ),
                        hint: Some("Verify post-processor coordinate emission against ClearNC motion plan.".into()),
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (
                MillReplayEvent::Arc { cw: ecw, x: ex, y: ey, z: ez, line: src_ln },
                MillReplayEvent::Arc { cw: acw, x: ax, y: ay, z: az, line: gc_ln },
            ) => {
                if ecw != acw {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!(
                            "Arc direction mismatch: G-code emitted {}, expected {}.",
                            if *acw { "G02 (CW)" } else { "G03 (CCW)" },
                            if *ecw { "G02 (CW)" } else { "G03 (CCW)" }
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
                let d = ((ex - ax).powi(2) + (ey - ay).powi(2) + (ez - az).powi(2)).sqrt();
                max_dev = max_dev.max(d);
                if d > POS_TOL_MM {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!(
                            "Arc endpoint diverged by {:.3}mm: G-code ({:.3}, {:.3}, {:.3}) vs ClearNC ({:.3}, {:.3}, {:.3}).",
                            d, ax, ay, az, ex, ey, ez
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (
                MillReplayEvent::Tap { x: ex, y: ey, z: ez, r: er, line: src_ln },
                MillReplayEvent::Tap { x: ax, y: ay, z: az, r: ar, line: gc_ln },
            ) => {
                let d = ((ex - ax).powi(2) + (ey - ay).powi(2) + (ez - az).powi(2)).sqrt();
                let dr = (er - ar).abs();
                max_dev = max_dev.max(d).max(dr);
                if d > POS_TOL_MM || dr > POS_TOL_MM {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!(
                            "Rigid tap G84 mismatch: G-code Z{:.3} R{:.3} at ({:.2},{:.2}) vs ClearNC Z{:.3} R{:.3}.",
                            az, ar, ax, ay, ez, er
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (e, a) => {
                reported += 1;
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC04".into(),
                    severity: Severity::Error,
                    rule: "gcode_motion_mismatch".into(),
                    program_key: program_key.into(),
                    gcode_line: a.line(),
                    message: format!(
                        "Motion sequence mismatch at move #{}: G-code emitted {}, expected {}.",
                        idx + 1,
                        a.label(),
                        e.label()
                    ),
                    hint: Some("Emitted G-code move order or motion type does not match compiled ClearNC plan.".into()),
                    setup_index: Some(setup_idx),
                    source_line: Some(e.line()),
                });
                break;
            }
        }
    }

    if expected.len() != actual.len() && reported == 0 {
        let last_line = actual.last().map(MillReplayEvent::line).unwrap_or(1);
        issues.push(GcodeVerifyIssue {
            code: "CNC-GC04".into(),
            severity: Severity::Error,
            rule: "gcode_motion_mismatch".into(),
            program_key: program_key.into(),
            gcode_line: last_line,
            message: format!(
                "Motion count mismatch: G-code replayed {} move(s), expected {} from ClearNC motion plan.",
                actual.len(),
                expected.len()
            ),
            hint: Some("Post-processor dropped or injected extra motion blocks.".into()),
            setup_index: Some(setup_idx),
            source_line: None,
        });
    }

    max_dev
}
