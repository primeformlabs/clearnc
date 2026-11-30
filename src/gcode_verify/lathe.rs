//! 2-Axis Lathe G-Code Replay, Equivalence & Crash Verification.

use std::collections::{BTreeMap, HashMap};

use serde_json::json;

use crate::diagnostics::Severity;
use crate::expander::{EvalVal, ExpandedProgram};
use crate::motion::{MotionPlan, Move, SetupMotion};
use crate::simulate::{simulate_program_with_resolution, SimResolution};
use crate::units::Dimension;
use crate::CompiledGcode;

use super::lexer::parse_gcode_line;
use super::{
    build_pocket_map, finalize_report, fmt_modal, parse_setup_comment, parse_step_comment, q_val,
    r3, resolve_tool_name, GcodeProgramSummary, GcodeVerificationReport, GcodeVerifyIssue,
    ARC_RAD_TOL_MM, POS_TOL_MM,
};

#[derive(Debug, Clone)]
enum LatheReplayEvent {
    ToolChange { line: usize, station: usize, offset: usize },
    Rapid { line: usize, dia: f64, z: f64 },
    Linear { line: usize, dia: f64, z: f64 },
    Arc { line: usize, cw: bool, dia: f64, z: f64, r: Option<f64> },
    PeckDrill { line: usize, z: f64, peck_mm: f64 },
    Tap { line: usize, z: f64 },
    ThreadPass { line: usize, dia: f64, z: f64, pitch: f64 },
}

impl LatheReplayEvent {
    fn line(&self) -> usize {
        match *self {
            Self::ToolChange { line, .. }
            | Self::Rapid { line, .. }
            | Self::Linear { line, .. }
            | Self::Arc { line, .. }
            | Self::PeckDrill { line, .. }
            | Self::Tap { line, .. }
            | Self::ThreadPass { line, .. } => line,
        }
    }
    fn label(&self) -> &'static str {
        match self {
            Self::ToolChange { .. } => "tool_change (T)",
            Self::Rapid { .. } => "rapid (G00)",
            Self::Linear { .. } => "linear (G01)",
            Self::Arc { cw: true, .. } => "arc_cw (G02)",
            Self::Arc { cw: false, .. } => "arc_ccw (G03)",
            Self::PeckDrill { .. } => "peck_drill (G74)",
            Self::Tap { .. } => "tap (G84)",
            Self::ThreadPass { .. } => "thread_pass (G92)",
        }
    }
}

pub fn verify_lathe_gcode(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    resolution: SimResolution,
) -> GcodeVerificationReport {
    let pocket_map = build_pocket_map(plan, tooling_map);
    let all_tool_names: Vec<String> = prog.tools.keys().cloned().collect();

    let nc_text = match gcode {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
    };

    let (summary, mut all_issues, mut replayed_setups) = replay_and_verify_lathe_program(
        "main",
        &nc_text,
        prog,
        &plan.setups,
        controller,
        &pocket_map,
        &all_tool_names,
    );

    replayed_setups.sort_by_key(|s| s.index);

    let mut prog_summaries = vec![summary];
    let total_replayed_moves = prog_summaries[0].replayed_moves;
    let global_max_dev = prog_summaries[0].max_deviation_mm;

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
            prog_summaries[0].sim_collisions += 1;
            prog_summaries[0].ok = false;
            all_issues.push(GcodeVerifyIssue {
                code: "CNC-GC05".into(),
                severity: Severity::Error,
                rule: format!("gcode_{}", c.kind),
                program_key: "main".into(),
                gcode_line: c.source_line,
                message: format!("[G-code Replay {}] {}", c.code, c.message),
                hint: Some(
                    "Emitted lathe G-code caused a simulated crash against bar stock, chuck jaws, tailstock, or boring bar."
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

fn replay_and_verify_lathe_program(
    program_key: &str,
    nc_text: &str,
    prog: &ExpandedProgram,
    expected_setups: &[SetupMotion],
    _controller: &str,
    pocket_map: &HashMap<String, usize>,
    all_tool_names: &[String],
) -> (GcodeProgramSummary, Vec<GcodeVerifyIssue>, Vec<SetupMotion>) {
    let mut issues: Vec<GcodeVerifyIssue> = Vec::new();
    let lines: Vec<&str> = nc_text.lines().collect();

    let stock_dia = q_val(prog.stock.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(40.0);
    let pre_bore = q_val(prog.stock.get("pre_bore"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(0.0);

    let default_safe_index = |setup_idx: usize| -> (f64, f64) {
        let exp_s = prog.setups.get(setup_idx.saturating_sub(1));
        match exp_s.and_then(|s| s.safety.get("safe_index")) {
            Some(EvalVal::Tuple(t)) if t.len() == 2 => (
                t[0].as_qty().map(|q| q.value).unwrap_or(stock_dia + 80.0),
                t[1].as_qty().map(|q| q.value).unwrap_or(50.0),
            ),
            _ => (stock_dia + 80.0, 50.0),
        }
    };

    let mut saw_o = false;
    let mut saw_m30 = false;
    let mut metric_g21 = false;
    let mut plane_g18 = false;
    let mut comp_g40 = false;
    let mut feed_rev_g99 = false;
    let mut g50_clamp_set = false;
    let mut css_g96_active = false;
    let mut spindle_on = false;
    let mut feed: Option<f64> = None;
    let mut motion_mode: Option<i32> = None;
    let mut in_tap_cycle = false;
    let mut pending_g74_r: Option<f64> = None;

    let first_setup_idx = expected_setups.first().map(|s| s.index).unwrap_or(1);
    let mut cur_setup_idx = first_setup_idx;
    let (mut cur_dia, mut cur_z) = default_safe_index(cur_setup_idx);
    let mut active_tool_name: Option<String> = None;
    let mut cur_step_index = 1usize;
    let mut cur_step_title = String::from("G-code Replay");

    let mut events: Vec<LatheReplayEvent> = Vec::new();
    let mut moves_by_setup: BTreeMap<usize, Vec<Move>> = BTreeMap::new();
    let mut work_offset_by_setup: HashMap<usize, String> = HashMap::new();

    for (idx0, raw) in lines.iter().enumerate() {
        let line_no = idx0 + 1;
        let pl = parse_gcode_line(line_no, raw, program_key, Some(cur_setup_idx), &mut issues);

        if let Some(su_idx) = parse_setup_comment(&pl.comments) {
            if su_idx != cur_setup_idx {
                cur_setup_idx = su_idx;
                let (sd, sz) = default_safe_index(cur_setup_idx);
                cur_dia = sd;
                cur_z = sz;
                cur_step_index = 1;
            }
        }
        if let Some((si, st)) = parse_step_comment(&pl.comments) {
            cur_step_index = si;
            cur_step_title = st;
        }
        if pl.program_number.is_some() {
            saw_o = true;
        }
        if let Some(f) = pl.f {
            feed = Some(f);
        }

        for &g in &pl.g_codes {
            match g {
                21 => metric_g21 = true,
                18 => plane_g18 = true,
                40 => comp_g40 = true,
                99 => feed_rev_g99 = true,
                50 => {
                    if pl.s.is_some_and(|v| v > 0.0) {
                        g50_clamp_set = true;
                    } else {
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_unsafe_modal_state".into(),
                            program_key: program_key.into(),
                            gcode_line: line_no,
                            message: "G50 spindle clamp is missing a positive S<max_rpm> limit.".into(),
                            hint: None,
                            setup_index: Some(cur_setup_idx),
                            source_line: None,
                        });
                    }
                }
                96 => {
                    css_g96_active = true;
                    if !g50_clamp_set {
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_unsafe_modal_state".into(),
                            program_key: program_key.into(),
                            gcode_line: line_no,
                            message: "Constant surface speed G96 activated without prior G50 S<max_rpm> spindle clamp!".into(),
                            hint: Some("Always emit G50 S<max_rpm> before G96 to prevent spindle overspeed near X0.".into()),
                            setup_index: Some(cur_setup_idx),
                            source_line: None,
                        });
                    }
                }
                97 => css_g96_active = false,
                54..=59 => {
                    work_offset_by_setup.insert(cur_setup_idx, format!("G{g}"));
                }
                80 => {
                    in_tap_cycle = false;
                    motion_mode = Some(80);
                }
                0 | 1 | 2 | 3 => motion_mode = Some(g),
                _ => {}
            }
        }

        if pl.has_m(3) || pl.has_m(4) {
            spindle_on = true;
        }
        if pl.has_m(5) {
            spindle_on = false;
        }

        if pl.has_m(30) {
            saw_m30 = true;
            if in_tap_cycle {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Program ended (M30) while lathe tap cycle G84 was still active (missing G80).".into(),
                    hint: None,
                    setup_index: Some(cur_setup_idx),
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
                    message: "Lathe spindle was not stopped with M05 before M30.".into(),
                    hint: Some("Emit M05 before M30.".into()),
                    setup_index: Some(cur_setup_idx),
                    source_line: None,
                });
            }
            continue;
        }

        if let Some(t_raw) = pl.t {
            if t_raw <= 0 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Invalid lathe turret tool code T{t_raw}."),
                    hint: None,
                    setup_index: Some(cur_setup_idx),
                    source_line: None,
                });
            } else {
                let station = (t_raw / 100) as usize;
                let offset = (t_raw % 100) as usize;
                active_tool_name = resolve_tool_name(station, &pl.comments, pocket_map, all_tool_names);
                events.push(LatheReplayEvent::ToolChange {
                    line: line_no,
                    station,
                    offset,
                });
                moves_by_setup.entry(cur_setup_idx).or_default().push(Move {
                    kind: "tool_change".into(),
                    tool_name: active_tool_name.clone(),
                    setup_title: format!("Setup {cur_setup_idx}"),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    op_kind: "tool_change".into(),
                    source_line: line_no,
                    ..Default::default()
                });
            }
            continue;
        }

        if pl.has_g(74) {
            if pl.z.is_none() && pl.r.is_some() {
                pending_g74_r = pl.r;
                continue;
            }
            if !spindle_on || feed.unwrap_or(0.0) <= 0.0 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Lathe G74 peck drill cycle executed with spindle stopped or zero feed.".into(),
                    hint: None,
                    setup_index: Some(cur_setup_idx),
                    source_line: None,
                });
            }
            let z_end = pl.z.unwrap_or(cur_z);
            let q_um = pl.q.unwrap_or(0.0);
            if q_um <= 0.0 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Lathe G74 peck drill block is missing a positive Q peck increment.".into(),
                    hint: None,
                    setup_index: Some(cur_setup_idx),
                    source_line: None,
                });
            }
            let peck_mm = q_um / 1000.0;
            let retract_z = cur_z.max(pending_g74_r.unwrap_or(2.0));
            pending_g74_r = None;
            events.push(LatheReplayEvent::PeckDrill {
                line: line_no,
                z: z_end,
                peck_mm,
            });
            moves_by_setup.entry(cur_setup_idx).or_default().push(Move {
                kind: "cycle_peck".into(),
                dia: Some(0.0),
                z: Some(z_end),
                feed,
                tool_name: active_tool_name.clone(),
                setup_title: format!("Setup {cur_setup_idx}"),
                step_index: cur_step_index,
                step_title: cur_step_title.clone(),
                op_kind: "drill".into(),
                source_line: line_no,
                meta: json!({
                    "depth_mm": z_end.abs(),
                    "retract_z_mm": retract_z
                }),
                ..Default::default()
            });
            cur_z = retract_z;
            continue;
        }

        if pl.has_g(84) {
            in_tap_cycle = true;
            if css_g96_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Lathe tap cycle G84 executed in G96 CSS mode instead of G97 constant RPM.".into(),
                    hint: Some("Switch to G97 constant RPM before tapping.".into()),
                    setup_index: Some(cur_setup_idx),
                    source_line: None,
                });
            }
            let z_end = pl.z.unwrap_or(cur_z);
            let retract_z = cur_z;
            events.push(LatheReplayEvent::Tap { line: line_no, z: z_end });
            moves_by_setup.entry(cur_setup_idx).or_default().push(Move {
                kind: "cycle_tap".into(),
                dia: Some(0.0),
                z: Some(z_end),
                feed,
                tool_name: active_tool_name.clone(),
                setup_title: format!("Setup {cur_setup_idx}"),
                step_index: cur_step_index,
                step_title: cur_step_title.clone(),
                op_kind: "tap".into(),
                source_line: line_no,
                meta: json!({
                    "depth_mm": z_end.abs(),
                    "retract_z_mm": retract_z
                }),
                ..Default::default()
            });
            cur_z = retract_z;
            continue;
        }

        if pl.has_g(92) {
            if css_g96_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Threading pass G92 executed in G96 CSS mode instead of G97 constant RPM!".into(),
                    hint: Some("Threading must always run in G97 fixed RPM mode so pitch stays synchronized.".into()),
                    setup_index: Some(cur_setup_idx),
                    source_line: None,
                });
            }
            if !spindle_on || feed.unwrap_or(0.0) <= 0.0 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Threading pass G92 has spindle stopped or missing/zero pitch F.".into(),
                    hint: None,
                    setup_index: Some(cur_setup_idx),
                    source_line: None,
                });
            }
            let pass_dia = pl.x.unwrap_or(cur_dia);
            let z_end = pl.z.unwrap_or(cur_z);
            let pitch = feed.unwrap_or(1.5);
            events.push(LatheReplayEvent::ThreadPass {
                line: line_no,
                dia: pass_dia,
                z: z_end,
                pitch,
            });
            let side = lathe_tool_thread_side(prog, active_tool_name.as_deref());
            moves_by_setup.entry(cur_setup_idx).or_default().push(Move {
                kind: "cycle_thread".into(),
                dia: Some(pass_dia),
                z: Some(z_end),
                feed: Some(pitch),
                tool_name: active_tool_name.clone(),
                setup_title: format!("Setup {cur_setup_idx}"),
                step_index: cur_step_index,
                step_title: cur_step_title.clone(),
                op_kind: "thread".into(),
                source_line: line_no,
                meta: json!({
                    "z_start_mm": cur_z,
                    "z_end_mm": z_end,
                    "major_dia_mm": if side == "od" { pass_dia + 0.65 * pitch } else { pass_dia },
                    "pitch_mm": pitch,
                    "side": side
                }),
                ..Default::default()
            });
            continue;
        }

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

            if in_tap_cycle {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Lathe motion G{mode:02} issued while G84 tap cycle is still active (missing G80)."),
                    hint: None,
                    setup_index: Some(cur_setup_idx),
                    source_line: None,
                });
            }

            let next_dia = pl.x.unwrap_or(cur_dia);
            let next_z = pl.z.unwrap_or(cur_z);

            if mode != 0 {
                if !metric_g21 || !plane_g18 || !comp_g40 || !feed_rev_g99 {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Lathe cut G{mode:02} executed before G21 G40 G99 G18 safety header."),
                        hint: None,
                        setup_index: Some(cur_setup_idx),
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
                        message: format!("Lathe cutting move G{mode:02} executed while spindle is stopped."),
                        hint: Some("Start spindle (G96/G97 S.. M03) before any feed cut.".into()),
                        setup_index: Some(cur_setup_idx),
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
                        message: format!("Lathe cutting move G{mode:02} has missing or zero feedrate F."),
                        hint: None,
                        setup_index: Some(cur_setup_idx),
                        source_line: None,
                    });
                }
            }

            if mode == 2 || mode == 3 {
                if let Some(rv) = pl.r {
                    let dr = (next_dia - cur_dia) * 0.5;
                    let dz = next_z - cur_z;
                    let chord = dr.hypot(dz);
                    if rv.abs() < 1e-4 || 2.0 * rv.abs() + ARC_RAD_TOL_MM < chord {
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC03".into(),
                            severity: Severity::Error,
                            rule: "gcode_invalid_arc".into(),
                            program_key: program_key.into(),
                            gcode_line: line_no,
                            message: format!(
                                "Impossible lathe arc radius R{:.3}mm for radial/Z chord {:.3}mm.",
                                rv, chord
                            ),
                            hint: None,
                            setup_index: Some(cur_setup_idx),
                            source_line: None,
                        });
                    }
                } else if pl.i.is_none() && pl.k.is_none() {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC03".into(),
                        severity: Severity::Error,
                        rule: "gcode_invalid_arc".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: "Lathe arc move (G02/G03) is missing both R and I/K.".into(),
                        hint: None,
                        setup_index: Some(cur_setup_idx),
                        source_line: None,
                    });
                }
            }

            match mode {
                0 => events.push(LatheReplayEvent::Rapid { line: line_no, dia: next_dia, z: next_z }),
                1 => events.push(LatheReplayEvent::Linear { line: line_no, dia: next_dia, z: next_z }),
                2 | 3 => events.push(LatheReplayEvent::Arc {
                    line: line_no,
                    cw: mode == 2,
                    dia: next_dia,
                    z: next_z,
                    r: pl.r,
                }),
                _ => {}
            }

            let tool_type = active_tool_name
                .as_deref()
                .and_then(|n| prog.tools.get(n))
                .and_then(|tf| tf.get("type"))
                .and_then(EvalVal::as_str)
                .unwrap_or("");

            let (sim_kind, op_kind, meta) = if mode == 0 {
                ("rapid", "rapid", json!({}))
            } else if matches!(tool_type, "twist_drill" | "center_drill") && next_z < cur_z - 0.1 {
                (
                    "cycle_drill",
                    "drill",
                    json!({ "depth_mm": next_z.abs(), "retract_z_mm": cur_z.max(2.0) }),
                )
            } else {
                let kind_str = match mode {
                    2 => "arc_cw",
                    3 => "arc_ccw",
                    _ => "linear",
                };
                let okind = match tool_type {
                    "part_off" => "part_off",
                    "od_groove" | "id_groove" => "groove",
                    "id_bore" => "bore_rough",
                    _ => {
                        let is_radial_inward = (next_z - cur_z).abs() < 0.05
                            && next_dia < cur_dia - 0.1
                            && next_dia <= pre_bore + 0.5
                            && next_z >= -0.05;
                        if is_radial_inward { "face" } else { "turn_rough" }
                    }
                };
                (kind_str, okind, json!({}))
            };

            moves_by_setup.entry(cur_setup_idx).or_default().push(Move {
                kind: sim_kind.into(),
                dia: Some(next_dia),
                z: Some(next_z),
                r: pl.r,
                feed,
                tool_name: active_tool_name.clone(),
                setup_title: format!("Setup {cur_setup_idx}"),
                step_index: cur_step_index,
                step_title: cur_step_title.clone(),
                op_kind: op_kind.into(),
                source_line: line_no,
                meta,
                ..Default::default()
            });

            cur_dia = next_dia;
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
            message: "Lathe G-code program is missing an O<number> header.".into(),
            hint: None,
            setup_index: Some(first_setup_idx),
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
            message: "Lathe G-code program is missing M30 program end.".into(),
            hint: None,
            setup_index: Some(cur_setup_idx),
            source_line: None,
        });
    }

    let modal_errors = issues.iter().filter(|i| i.severity == Severity::Error).count();

    let eq_start = issues.len();
    let mut max_dev = 0.0f64;
    if !expected_setups.is_empty() {
        for exp in expected_setups {
            if let Some(obs_wo) = work_offset_by_setup.get(&exp.index) {
                if obs_wo != &exp.work_offset {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: 1,
                        message: format!(
                            "Lathe Setup {} work offset mismatch: G-code used '{}', expected '{}'.",
                            exp.index, obs_wo, exp.work_offset
                        ),
                        hint: None,
                        setup_index: Some(exp.index),
                        source_line: None,
                    });
                }
            }
        }
        let expected_events = expand_expected_lathe_events(prog, expected_setups, pocket_map);
        max_dev = compare_lathe_events(
            program_key,
            first_setup_idx,
            &expected_events,
            &events,
            &mut issues,
        );
    }
    let equivalence_errors = issues[eq_start..]
        .iter()
        .filter(|i| i.severity == Severity::Error)
        .count();

    let summary = GcodeProgramSummary {
        program_key: program_key.to_string(),
        kind: "lathe_combined".into(),
        ok: modal_errors == 0 && equivalence_errors == 0,
        total_lines: lines.len(),
        replayed_moves: events.len(),
        modal_errors,
        equivalence_errors,
        sim_collisions: 0,
        part_gouges: 0,
        max_deviation_mm: r3(max_dev),
    };

    let mut out_setups = Vec::new();
    for exp in expected_setups {
        let mvs = moves_by_setup.remove(&exp.index).unwrap_or_default();
        out_setups.push(SetupMotion {
            index: exp.index,
            title: exp.title.clone(),
            orientation: exp.orientation.clone(),
            work_offset: work_offset_by_setup
                .get(&exp.index)
                .cloned()
                .unwrap_or_else(|| exp.work_offset.clone()),
            moves: mvs,
        });
    }
    for (idx, mvs) in moves_by_setup {
        out_setups.push(SetupMotion {
            index: idx,
            title: format!("Setup {idx}"),
            orientation: "lathe".into(),
            work_offset: work_offset_by_setup
                .get(&idx)
                .cloned()
                .unwrap_or_else(|| "G54".into()),
            moves: mvs,
        });
    }

    (summary, issues, out_setups)
}

fn lathe_tool_thread_side(prog: &ExpandedProgram, tool_name: Option<&str>) -> &'static str {
    let ttype = tool_name
        .and_then(|n| prog.tools.get(n))
        .and_then(|tf| tf.get("type"))
        .and_then(EvalVal::as_str)
        .unwrap_or("od_thread");
    if ttype.starts_with("id") { "id" } else { "od" }
}

fn expand_expected_lathe_events(
    prog: &ExpandedProgram,
    setups: &[SetupMotion],
    pocket_map: &HashMap<String, usize>,
) -> Vec<LatheReplayEvent> {
    let stock_dia = q_val(prog.stock.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(40.0);
    let mut out = Vec::new();

    for setup in setups {
        let exp_s = prog.setups.get(setup.index.saturating_sub(1));
        let (mut cd, mut cz) = match exp_s.and_then(|s| s.safety.get("safe_index")) {
            Some(EvalVal::Tuple(t)) if t.len() == 2 => (
                t[0].as_qty().map(|q| q.value).unwrap_or(stock_dia + 80.0),
                t[1].as_qty().map(|q| q.value).unwrap_or(50.0),
            ),
            _ => (stock_dia + 80.0, 50.0),
        };
        let mut mx: Option<String> = None;
        let mut mz: Option<String> = None;

        for mv in &setup.moves {
            match mv.kind.as_str() {
                "tool_change" => {
                    let tn = mv.tool_name.as_deref().unwrap_or("TOOL");
                    let st = pocket_map.get(tn).copied().unwrap_or(1);
                    mx = None;
                    mz = None;
                    out.push(LatheReplayEvent::ToolChange {
                        line: mv.source_line,
                        station: st,
                        offset: st,
                    });
                }
                "rapid" => {
                    let fx = mv.dia.map(fmt_modal);
                    let fz = mv.z.map(fmt_modal);
                    let changed = fx.as_ref().is_some_and(|s| mx.as_deref() != Some(s.as_str()))
                        || fz.as_ref().is_some_and(|s| mz.as_deref() != Some(s.as_str()));
                    if changed {
                        cd = mv.dia.unwrap_or(cd);
                        cz = mv.z.unwrap_or(cz);
                        if let Some(s) = fx { mx = Some(s); }
                        if let Some(s) = fz { mz = Some(s); }
                        out.push(LatheReplayEvent::Rapid { line: mv.source_line, dia: cd, z: cz });
                    }
                }
                "linear" => {
                    let fx = mv.dia.map(fmt_modal);
                    let fz = mv.z.map(fmt_modal);
                    let changed = fx.as_ref().is_some_and(|s| mx.as_deref() != Some(s.as_str()))
                        || fz.as_ref().is_some_and(|s| mz.as_deref() != Some(s.as_str()));
                    if changed {
                        cd = mv.dia.unwrap_or(cd);
                        cz = mv.z.unwrap_or(cz);
                        if let Some(s) = fx { mx = Some(s); }
                        if let Some(s) = fz { mz = Some(s); }
                        out.push(LatheReplayEvent::Linear { line: mv.source_line, dia: cd, z: cz });
                    }
                }
                "arc_cw" | "arc_ccw" => {
                    cd = mv.dia.unwrap_or(cd);
                    cz = mv.z.unwrap_or(cz);
                    if let Some(d) = mv.dia { mx = Some(fmt_modal(d)); }
                    if let Some(z) = mv.z { mz = Some(fmt_modal(z)); }
                    out.push(LatheReplayEvent::Arc {
                        line: mv.source_line,
                        cw: mv.kind == "arc_cw",
                        dia: cd,
                        z: cz,
                        r: mv.r,
                    });
                }
                "cycle_drill" | "cycle_peck" => {
                    let depth = mv.meta["depth_mm"].as_f64().unwrap_or(10.0);
                    let peck = mv.meta["peck_mm"].as_f64().unwrap_or(0.0);
                    let retract = mv.meta["retract_z_mm"].as_f64().unwrap_or(2.0);
                    if peck > 0.0 {
                        out.push(LatheReplayEvent::PeckDrill {
                            line: mv.source_line,
                            z: -depth,
                            peck_mm: peck,
                        });
                    } else {
                        out.push(LatheReplayEvent::Linear { line: mv.source_line, dia: cd, z: -depth });
                        out.push(LatheReplayEvent::Rapid { line: mv.source_line, dia: cd, z: retract });
                    }
                    cz = retract;
                    mx = None;
                    mz = None;
                }
                "cycle_tap" => {
                    let depth = mv.meta["depth_mm"].as_f64().unwrap_or(10.0);
                    out.push(LatheReplayEvent::Tap { line: mv.source_line, z: -depth });
                    mx = None;
                    mz = None;
                }
                "cycle_thread" => {
                    let major = mv.meta["major_dia_mm"].as_f64().unwrap_or(20.0);
                    let pitch = mv.meta["pitch_mm"].as_f64().unwrap_or(1.5);
                    let z_end = mv.meta["z_end_mm"].as_f64().unwrap_or(-20.0);
                    if let Some(arr) = mv.meta["pass_depths_mm"].as_array() {
                        for d in arr {
                            if let Some(dv) = d.as_f64() {
                                let pass_dia = major - 2.0 * dv;
                                out.push(LatheReplayEvent::ThreadPass {
                                    line: mv.source_line,
                                    dia: pass_dia,
                                    z: z_end,
                                    pitch,
                                });
                            }
                        }
                    }
                    mx = None;
                    mz = None;
                }
                _ => {}
            }
        }
    }
    out
}

fn compare_lathe_events(
    program_key: &str,
    setup_idx: usize,
    expected: &[LatheReplayEvent],
    actual: &[LatheReplayEvent],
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
                LatheReplayEvent::ToolChange { station: es, offset: eo, line: src_ln },
                LatheReplayEvent::ToolChange { station: as_, offset: ao, line: gc_ln },
            ) => {
                if es != as_ || eo != ao {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!(
                            "Lathe tool call mismatch: G-code emitted T{as_:02}{ao:02}, expected T{es:02}{eo:02}."
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (
                LatheReplayEvent::Rapid { dia: ed, z: ez, line: src_ln },
                LatheReplayEvent::Rapid { dia: ad, z: az, line: gc_ln },
            )
            | (
                LatheReplayEvent::Linear { dia: ed, z: ez, line: src_ln },
                LatheReplayEvent::Linear { dia: ad, z: az, line: gc_ln },
            ) => {
                let d = ((ed - ad).powi(2) + (ez - az).powi(2)).sqrt();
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
                            "Lathe {} endpoint diverged by {:.3}mm: G-code (X{:.3}, Z{:.3}) vs ClearNC (X{:.3}, Z{:.3}).",
                            actual[idx].label(),
                            d,
                            ad,
                            az,
                            ed,
                            ez
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (
                LatheReplayEvent::Arc { cw: ecw, dia: ed, z: ez, r: er, line: src_ln },
                LatheReplayEvent::Arc { cw: acw, dia: ad, z: az, r: ar, line: gc_ln },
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
                            "Lathe arc direction mismatch: G-code emitted {}, expected {}.",
                            if *acw { "G02" } else { "G03" },
                            if *ecw { "G02" } else { "G03" }
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
                let d = ((ed - ad).powi(2) + (ez - az).powi(2)).sqrt();
                let dr = match (er, ar) {
                    (Some(a), Some(b)) => (a - b).abs(),
                    _ => 0.0,
                };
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
                            "Lathe arc diverged: G-code (X{:.3}, Z{:.3}, R{:?}) vs ClearNC (X{:.3}, Z{:.3}, R{:?}).",
                            ad, az, ar, ed, ez, er
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (
                LatheReplayEvent::PeckDrill { z: ez, peck_mm: ep, line: src_ln },
                LatheReplayEvent::PeckDrill { z: az, peck_mm: ap, line: gc_ln },
            ) => {
                let d = (ez - az).abs().max((ep - ap).abs());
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
                            "G74 peck drill mismatch: G-code Z{:.3} Q{:.3}mm vs ClearNC Z{:.3} Q{:.3}mm.",
                            az, ap, ez, ep
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (
                LatheReplayEvent::Tap { z: ez, line: src_ln },
                LatheReplayEvent::Tap { z: az, line: gc_ln },
            ) => {
                let d = (ez - az).abs();
                max_dev = max_dev.max(d);
                if d > POS_TOL_MM {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!("Lathe G84 tap depth mismatch: G-code Z{:.3} vs ClearNC Z{:.3}.", az, ez),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (
                LatheReplayEvent::ThreadPass { dia: ed, z: ez, pitch: ep, line: src_ln },
                LatheReplayEvent::ThreadPass { dia: ad, z: az, pitch: ap, line: gc_ln },
            ) => {
                let d = (ed - ad).abs().max((ez - az).abs()).max((ep - ap).abs());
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
                            "G92 thread pass mismatch: G-code (X{:.3}, Z{:.3}, F{:.3}) vs ClearNC (X{:.3}, Z{:.3}, F{:.3}).",
                            ad, az, ap, ed, ez, ep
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
                        "Lathe motion sequence mismatch at move #{}: G-code emitted {}, expected {}.",
                        idx + 1,
                        a.label(),
                        e.label()
                    ),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: Some(e.line()),
                });
                break;
            }
        }
    }

    if expected.len() != actual.len() && reported == 0 {
        let last_line = actual.last().map(LatheReplayEvent::line).unwrap_or(1);
        issues.push(GcodeVerifyIssue {
            code: "CNC-GC04".into(),
            severity: Severity::Error,
            rule: "gcode_motion_mismatch".into(),
            program_key: program_key.into(),
            gcode_line: last_line,
            message: format!(
                "Lathe motion count mismatch: G-code replayed {} move(s), expected {} from ClearNC motion plan.",
                actual.len(),
                expected.len()
            ),
            hint: None,
            setup_index: Some(setup_idx),
            source_line: None,
        });
    }

    max_dev
}
