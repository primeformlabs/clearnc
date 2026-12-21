//! 2-Axis Lathe G-Code Replay, Equivalence & Crash Verification.
//!
//! Independently parses, validates modal safety (`CNC-GC01`/`CNC-GC02`/`CNC-GC03`),
//! verifies 1:1 motion equivalence (`CNC-GC04`), and drives the 3D collision simulator (`CNC-GC05`)
//! across all Wave 1 lathe controller dialects:
//! - `SyntecTurn` / `FanucIso` (ISO RS274D, 2-line `G74`, `G50`/`G96`/`G97`, `G92`, `Txxoo`)
//! - `HaasNgc` (native 1-line `G74 Z.. K<mm> F..`, `M88`/`M89` HPC spindle-interlock, `G53`, no `G187`)
//! - `Siemens840d` (SINUMERIK `.mpf`, `;` comments, `G18 G71 G95 DIAMON`, `T.. D1`, `G96 S.. LIMS=`,
//!   `CR=` arcs, `G33` threading, `MCALL CYCLE84`, `SUPA`)

use std::collections::{BTreeMap, HashMap};

use serde_json::json;

use crate::diagnostics::Severity;
use crate::expander::{EvalVal, ExpandedProgram};
use crate::machines::ControllerDialect;
use crate::motion::{
    tooling_map_from_pockets, LathePostOptions, MotionPlan, Move, SetupMotion, ThreadCycleMode,
    ToolSlot, ToolingMap,
};
use crate::simulate::{simulate_program_with_lathe_context, SimResolution, SimulationResult};
use crate::units::Dimension;
use crate::CompiledGcode;

use super::control_emu::EmulatedBlock;
use super::external::ControllerOffsetTable;
use super::lexer::{
    decode_lathe_tool_word, decode_okuma_tool_word, parse_gcode_line_with_syntax, DialectSyntax,
    ParsedLine,
};
use super::{
    build_compare_summary, build_slot_map, count_plan_cutting_moves, finalize_report, fmt_modal,
    is_cutting_move_kind, is_cutting_seg_kind, parse_setup_comment, parse_setup_key,
    parse_step_comment, prepare_gcode_simulation, q_val, r3, resolve_tool_name_slot,
    GcodeDivergence, GcodeProgramSummary, GcodeVerificationReport, GcodeVerifyIssue,
    ARC_RAD_TOL_MM, COMPARE_TOL_MM, MAX_COMPARE_DIVERGENCES, POS_TOL_MM,
};

#[derive(Debug, Clone)]
enum LatheReplayEvent {
    ToolChange { line: usize, station: usize, offset: usize },
    Pause { line: usize },
    Tailstock { line: usize, engage: bool },
    Rapid { line: usize, dia: f64, z: f64 },
    Linear { line: usize, dia: f64, z: f64, feed_mode: Option<&'static str> },
    Arc { line: usize, cw: bool, dia: f64, z: f64, r: Option<f64>, feed_mode: Option<&'static str> },
    PeckDrill { line: usize, z: f64, peck_mm: f64, feed_mode: Option<&'static str> },
    Tap { line: usize, z: f64 },
    ThreadPass { line: usize, dia: f64, z: f64, pitch: f64 },
    ThreadCycle { line: usize, final_dia: f64, z: f64, pitch: f64 },
}

impl LatheReplayEvent {
    fn line(&self) -> usize {
        match *self {
            Self::ToolChange { line, .. }
            | Self::Pause { line }
            | Self::Tailstock { line, .. }
            | Self::Rapid { line, .. }
            | Self::Linear { line, .. }
            | Self::Arc { line, .. }
            | Self::PeckDrill { line, .. }
            | Self::Tap { line, .. }
            | Self::ThreadPass { line, .. }
            | Self::ThreadCycle { line, .. } => line,
        }
    }
    fn label(&self) -> &'static str {
        match self {
            Self::ToolChange { .. } => "tool_change (T)",
            Self::Pause { .. } => "pause (M00)",
            Self::Tailstock { engage: true, .. } => "tailstock_engage",
            Self::Tailstock { engage: false, .. } => "tailstock_retract",
            Self::Rapid { .. } => "rapid (G00)",
            Self::Linear { .. } => "linear (G01)",
            Self::Arc { cw: true, .. } => "arc_cw (G02)",
            Self::Arc { cw: false, .. } => "arc_ccw (G03)",
            Self::PeckDrill { .. } => "peck_drill (G74)",
            Self::Tap { .. } => "tap (G84/CYCLE84)",
            Self::ThreadPass { .. } => "thread_pass (G92/G33)",
            Self::ThreadCycle { .. } => "thread_cycle (G76)",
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
    let tmap = tooling_map.map(tooling_map_from_pockets);
    verify_lathe_gcode_with_options(
        prog,
        plan,
        gcode,
        controller,
        tmap.as_ref(),
        &LathePostOptions::default(),
        resolution,
    )
}

pub fn verify_lathe_gcode_with_options(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    controller: &str,
    tooling_map: Option<&ToolingMap>,
    opts: &LathePostOptions,
    resolution: SimResolution,
) -> GcodeVerificationReport {
    verify_lathe_gcode_with_plan_sim(
        prog,
        plan,
        gcode,
        controller,
        tooling_map,
        opts,
        resolution,
        None,
    )
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn verify_lathe_gcode_with_plan_sim(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    controller: &str,
    tooling_map: Option<&ToolingMap>,
    opts: &LathePostOptions,
    resolution: SimResolution,
    plan_sim: Option<&SimulationResult>,
) -> GcodeVerificationReport {
    let slot_map = build_slot_map(plan, tooling_map);
    let all_tool_names: Vec<String> = prog.tools.keys().cloned().collect();

    let mut all_issues: Vec<GcodeVerifyIssue> = Vec::new();
    let mut all_divergences: Vec<GcodeDivergence> = Vec::new();
    let mut prog_summaries: Vec<GcodeProgramSummary> = Vec::new();
    let mut replayed_setups: Vec<SetupMotion> = Vec::new();
    let mut setup_key_by_idx: HashMap<usize, String> = HashMap::new();
    let mut setup_max_dev: HashMap<usize, f64> = HashMap::new();
    let mut setup_eq_errors: HashMap<usize, usize> = HashMap::new();
    let mut total_replayed_moves = 0usize;
    let mut global_max_dev = 0.0f64;

    match gcode {
        CompiledGcode::Single(nc_text) => {
            let pkey = "main".to_string();
            for s in &plan.setups {
                setup_key_by_idx.insert(s.index, pkey.clone());
            }
            let (summary, mut issues, mut divs, mut setups) = replay_and_verify_lathe_program(
                &pkey,
                "lathe_combined",
                nc_text,
                prog,
                &plan.setups,
                controller,
                &slot_map,
                &all_tool_names,
                opts,
            );
            total_replayed_moves += summary.replayed_moves;
            global_max_dev = global_max_dev.max(summary.max_deviation_mm);
            for s in &plan.setups {
                setup_max_dev
                    .entry(s.index)
                    .and_modify(|v| *v = v.max(summary.max_deviation_mm))
                    .or_insert(summary.max_deviation_mm);
                *setup_eq_errors.entry(s.index).or_insert(0) += summary.equivalence_errors;
            }
            prog_summaries.push(summary);
            all_issues.append(&mut issues);
            all_divergences.append(&mut divs);
            replayed_setups.append(&mut setups);
        }
        CompiledGcode::Setups(map) => {
            for (pkey, nc_text) in map {
                let setup_idx = parse_setup_key(pkey).unwrap_or(1);
                setup_key_by_idx.insert(setup_idx, pkey.clone());
                let expected_slice: Vec<SetupMotion> = plan
                    .setups
                    .iter()
                    .filter(|s| s.index == setup_idx)
                    .cloned()
                    .collect();
                let (summary, mut issues, mut divs, mut setups) = replay_and_verify_lathe_program(
                    pkey,
                    "lathe_setup",
                    nc_text,
                    prog,
                    &expected_slice,
                    controller,
                    &slot_map,
                    &all_tool_names,
                    opts,
                );
                total_replayed_moves += summary.replayed_moves;
                global_max_dev = global_max_dev.max(summary.max_deviation_mm);
                setup_max_dev
                    .entry(setup_idx)
                    .and_modify(|v| *v = v.max(summary.max_deviation_mm))
                    .or_insert(summary.max_deviation_mm);
                *setup_eq_errors.entry(setup_idx).or_insert(0) += summary.equivalence_errors;
                prog_summaries.push(summary);
                all_issues.append(&mut issues);
                all_divergences.append(&mut divs);
                replayed_setups.append(&mut setups);
            }
        }
    }

    replayed_setups.sort_by_key(|s| s.index);

    let replayed_plan = MotionPlan {
        program_name: plan.program_name.clone(),
        flavor: plan.flavor.clone(),
        material: plan.material.clone(),
        tools_used: plan.tools_used.clone(),
        tools_declared: plan.tools_declared.clone(),
        tool_declared_slots: plan.tool_declared_slots.clone(),
        setups: replayed_setups,
    };

    let gcode_sim = if !replayed_plan.setups.is_empty() && !prog.setups.is_empty() {
        let mut sim = plan_sim
            .and_then(|ps| {
                super::fast_sim::try_build_fast_lathe_gcode_simulation(
                    prog,
                    plan,
                    &replayed_plan,
                    ps,
                    gcode,
                    resolution,
                    &prog_summaries,
                    &all_issues,
                    &all_divergences,
                    global_max_dev,
                    false,
                )
            })
            .unwrap_or_else(|| {
                simulate_program_with_lathe_context(
                    prog,
                    &replayed_plan,
                    resolution,
                    Some(controller),
                    Some(opts),
                )
            });
        prepare_gcode_simulation(&mut sim, gcode, &setup_key_by_idx);
        let mut gc_cuts_by_key: HashMap<String, usize> = HashMap::new();
        for s in &sim.setups {
            let gc_cuts = s.segments.iter().filter(|seg| is_cutting_seg_kind(&seg.kind)).count();
            let pkey = setup_key_by_idx
                .get(&s.setup_index)
                .cloned()
                .unwrap_or_else(|| "main".into());
            *gc_cuts_by_key.entry(pkey).or_insert(0) += gc_cuts;
        }
        for ps in &mut prog_summaries {
            if let Some(&cuts) = gc_cuts_by_key.get(&ps.program_key) {
                ps.gcode_cutting_segments = cuts;
            }
        }
        for c in &sim.collisions {
            let pkey = setup_key_by_idx
                .get(&c.setup_index)
                .cloned()
                .unwrap_or_else(|| "main".into());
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

    let compare = Some(build_compare_summary(
        plan,
        gcode_sim.as_ref(),
        &setup_key_by_idx,
        &setup_max_dev,
        &setup_eq_errors,
        all_divergences,
    ));

    finalize_report(
        controller,
        &prog.flavor,
        total_replayed_moves,
        global_max_dev,
        prog_summaries,
        all_issues,
        compare,
        gcode_sim,
    )
}

#[allow(clippy::too_many_arguments)]
fn push_issue(
    issues: &mut Vec<GcodeVerifyIssue>,
    code: &str,
    rule: &str,
    program_key: &str,
    line_no: usize,
    setup_idx: usize,
    message: impl Into<String>,
    hint: Option<&str>,
) {
    issues.push(GcodeVerifyIssue {
        code: code.into(),
        severity: Severity::Error,
        rule: rule.into(),
        program_key: program_key.into(),
        gcode_line: line_no,
        message: message.into(),
        hint: hint.map(str::to_string),
        setup_index: Some(setup_idx),
        source_line: None,
    });
}

struct LatheParsedItem {
    line_no: usize,
    raw: String,
    pl: ParsedLine,
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn replay_and_verify_lathe_blocks(
    program_key: &str,
    prog_kind: &str,
    blocks: &[EmulatedBlock],
    total_source_lines: usize,
    prog: &ExpandedProgram,
    expected_setups: &[SetupMotion],
    controller: &str,
    slot_map: &HashMap<String, ToolSlot>,
    all_tool_names: &[String],
    opts: &LathePostOptions,
    offset_table: Option<&ControllerOffsetTable>,
    is_external: bool,
) -> (GcodeProgramSummary, Vec<GcodeVerifyIssue>, Vec<GcodeDivergence>, Vec<SetupMotion>) {
    let items: Vec<LatheParsedItem> = blocks
        .iter()
        .map(|b| LatheParsedItem {
            line_no: b.source_gcode_line,
            raw: b.rendered_line.clone(),
            pl: b.parsed.clone(),
        })
        .collect();
    replay_and_verify_lathe_items(
        program_key,
        prog_kind,
        &items,
        total_source_lines.max(1),
        prog,
        expected_setups,
        controller,
        slot_map,
        all_tool_names,
        opts,
        offset_table,
        is_external,
    )
}

#[allow(clippy::too_many_arguments)]
fn replay_and_verify_lathe_program(
    program_key: &str,
    prog_kind: &str,
    nc_text: &str,
    prog: &ExpandedProgram,
    expected_setups: &[SetupMotion],
    controller: &str,
    slot_map: &HashMap<String, ToolSlot>,
    all_tool_names: &[String],
    opts: &LathePostOptions,
) -> (GcodeProgramSummary, Vec<GcodeVerifyIssue>, Vec<GcodeDivergence>, Vec<SetupMotion>) {
    let mut issues: Vec<GcodeVerifyIssue> = Vec::new();
    let machine_opt = crate::machines::resolve_machine(controller);
    let dialect = machine_opt
        .as_ref()
        .map(|m| m.dialect)
        .unwrap_or(ControllerDialect::SyntecTurn);
    let syntax = DialectSyntax::from_dialect(dialect);
    let lines: Vec<&str> = nc_text.lines().collect();
    let first_setup_idx = expected_setups.first().map(|s| s.index).unwrap_or(1);
    let items: Vec<LatheParsedItem> = lines
        .iter()
        .enumerate()
        .map(|(idx0, raw)| {
            let line_no = idx0 + 1;
            let pl = parse_gcode_line_with_syntax(
                line_no,
                raw,
                program_key,
                Some(first_setup_idx),
                syntax,
                &mut issues,
            );
            LatheParsedItem {
                line_no,
                raw: (*raw).to_string(),
                pl,
            }
        })
        .collect();
    let (mut summary, mut replay_issues, divs, setups) = replay_and_verify_lathe_items(
        program_key,
        prog_kind,
        &items,
        lines.len(),
        prog,
        expected_setups,
        controller,
        slot_map,
        all_tool_names,
        opts,
        None,
        false,
    );
    issues.append(&mut replay_issues);
    summary.modal_errors = issues
        .iter()
        .filter(|i| i.severity == Severity::Error && i.code != "CNC-GC04")
        .count();
    summary.ok = summary.modal_errors == 0 && summary.equivalence_errors == 0;
    (summary, issues, divs, setups)
}

#[allow(clippy::too_many_arguments)]
fn replay_and_verify_lathe_items(
    program_key: &str,
    prog_kind: &str,
    items: &[LatheParsedItem],
    total_source_lines: usize,
    prog: &ExpandedProgram,
    expected_setups: &[SetupMotion],
    controller: &str,
    slot_map: &HashMap<String, ToolSlot>,
    all_tool_names: &[String],
    opts: &LathePostOptions,
    offset_table: Option<&ControllerOffsetTable>,
    is_external: bool,
) -> (GcodeProgramSummary, Vec<GcodeVerifyIssue>, Vec<GcodeDivergence>, Vec<SetupMotion>) {
    let mut issues: Vec<GcodeVerifyIssue> = Vec::new();
    let mut divergences: Vec<GcodeDivergence> = Vec::new();
    // Reconstruct the raw program text for the controller-compliance audit. The parsed
    // items retain their original source lines, so line numbers stay aligned whether we
    // came from a compiler-emitted program or an externally emulated one.
    let nc_text = items
        .iter()
        .map(|it| it.raw.as_str())
        .collect::<Vec<_>>()
        .join("\n");

    let machine_opt = crate::machines::resolve_machine_with_custom(controller);
    let (engage_m, retract_m): (Option<i32>, Option<i32>) = {
        let (ec, rc) = if let Some(ref m) = machine_opt {
            crate::post_lathe::resolve_tailstock_mcodes(m, opts)
        } else {
            (
                opts.tailstock_engage_code.trim(),
                opts.tailstock_retract_code.trim(),
            )
        };
        (
            ec.trim().trim_start_matches(['M', 'm']).parse().ok(),
            rc.trim().trim_start_matches(['M', 'm']).parse().ok(),
        )
    };
    let mut pending_g76_first: Option<(usize, f64)> = None;

    let dialect = machine_opt
        .as_ref()
        .map(|m| m.dialect)
        .unwrap_or(ControllerDialect::SyntecTurn);
    let max_machine_rpm = machine_opt
        .as_ref()
        .map(|m| m.kinematics.max_spindle_rpm as f64)
        .unwrap_or(10_000.0);
    let syntax = DialectSyntax::from_dialect(dialect);
    let is_haas = dialect == ControllerDialect::HaasNgc;
    let is_siemens = dialect == ControllerDialect::Siemens840d;
    let is_okuma = dialect == ControllerDialect::OkumaOsp;

    let stock_dia = crate::turning_geom::resolve_turning_stock(&prog.stock, 40.0).envelope_dia_mm;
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
    let mut saw_siemens_header = false;
    let mut saw_okuma_header = false;
    let mut saw_m30 = false;
    let mut saw_m02 = false;
    let mut metric_g21 = is_external;
    let mut metric_g71 = is_external && is_siemens;
    let mut plane_g18 = is_external;
    let mut comp_g40 = is_external;
    let mut tnrc_active: Option<i32> = None;
    let mut feed_rev_g99 = is_external && !is_siemens && !is_okuma;
    let mut feed_rev_g95 = is_external && (is_siemens || is_okuma);
    let mut active_feed_mode: Option<&'static str> = if is_external { Some("mm_rev") } else { None };
    let mut diamon_active = false;
    let mut g50_clamp_set = false;
    let mut lims_rpm: Option<f64> = None;
    let mut css_g96_active = false;
    let mut spindle_on = false;
    let mut spindle_stopped_by_hpc: Option<i32> = None;
    let mut active_d: Option<i64> = None;
    let mut has_active_tool_offset = false;
    let mut feed: Option<f64> = None;
    let mut motion_mode: Option<i32> = None;
    let mut in_tap_cycle = false;
    let mut siemens_mcall_tap_depth: Option<f64> = None;
    let mut pending_g74_r: Option<f64> = None;
    let mut g33_retract_z: Option<f64> = None;
    // Self-contained prove/safe-restart headers add a redundant safe-index rapid and an
    // M01 optional stop that are not part of the motion plan. Keep the modal state and
    // movement (so the simulator stays accurate) but do not feed them into plan-equivalence
    // event matching.
    let mut in_safe_restart_header = false;

    let first_setup_idx = expected_setups.first().map(|s| s.index).unwrap_or(1);
    let mut cur_setup_idx = first_setup_idx;
    let (mut cur_dia, mut cur_z) = default_safe_index(cur_setup_idx);
    let mut at_safe_home = true;
    let mut active_tool_name: Option<String> = None;
    let mut cur_step_index = 1usize;
    let mut cur_step_title = String::from("G-code Replay");

    let mut events: Vec<LatheReplayEvent> = Vec::new();
    let mut moves_by_setup: BTreeMap<usize, Vec<Move>> = BTreeMap::new();
    let mut work_offset_by_setup: HashMap<usize, String> = HashMap::new();

    let _ = syntax;
    for item in items {
        let line_no = item.line_no;
        let raw = item.raw.as_str();
        let pl = &item.pl;

        if raw.contains("SAFE RESTART N") {
            in_safe_restart_header = true;
        }

        if is_okuma && pl.is_okuma_header {
            saw_okuma_header = true;
        }
        if is_siemens {
            if pl.is_siemens_header || (line_no <= 3 && !pl.comments.is_empty() && !pl.has_paren_comment) {
                saw_siemens_header = true;
            }
            if pl.has_paren_comment {
                push_issue(
                    &mut issues,
                    "CNC-GC01",
                    "gcode_syntax_error",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Parenthetical comment '(...)' is invalid in native Siemens SINUMERIK turning; use ';' comments.",
                    Some("Replace '(...)' comments with semicolon '; ...' comments."),
                );
            }
        }

        if let Some(su_idx) = parse_setup_comment(&pl.comments) {
            if su_idx != cur_setup_idx {
                cur_setup_idx = su_idx;
                let (sd, sz) = default_safe_index(cur_setup_idx);
                cur_dia = sd;
                cur_z = sz;
                at_safe_home = true;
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
        if !pl.has_g(4) {
            if let Some(f) = pl.f {
                feed = Some(f);
            }
        }

        // Track Siemens keywords (`DIAMON`, `DIAMOF`, `MCALL`, `SUPA`) and `LIMS=`
        if is_siemens {
            if pl.has_siemens_keyword("DIAMON") {
                diamon_active = true;
            }
            if pl.has_siemens_keyword("DIAMOF") {
                diamon_active = false;
            }
            if let Some(lv) = pl.lims {
                if lv <= 0.0 || lv > max_machine_rpm + 1e-6 {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_unsafe_modal_state",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        format!(
                            "Siemens LIMS={:.0} exceeds valid spindle speed range (1..={:.0} RPM).",
                            lv, max_machine_rpm
                        ),
                        Some("Set LIMS= to a positive RPM within the machine's max_spindle_rpm."),
                    );
                } else {
                    lims_rpm = Some(lv);
                }
            }
            if let Some(dv) = pl.d {
                let d_int = dv.round() as i64;
                if d_int == 0 {
                    active_d = None;
                } else if (1..=9).contains(&d_int) {
                    active_d = Some(d_int);
                } else {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_unsafe_modal_state",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        format!("Invalid Siemens cutting edge offset D{d_int} (expected D0 or D1..D9)."),
                        None,
                    );
                }
            }
        }

        // Dialect-specific forbidden G/M codes
        if is_haas {
            for &g in &pl.g_codes {
                if matches!(g, 43 | 49 | 187 | 234 | 254 | 255) {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_unsafe_modal_state",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        format!("Mill-only code G{g} is forbidden on Haas NGC Lathe."),
                        Some("Remove mill-only G187/G43/G49/G234/G254/G255 codes from lathe programs."),
                    );
                }
            }
            if pl.has_m(6) {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Mill tool change M06 is forbidden on Haas NGC Lathe (use 4-digit Txxoo turret call).",
                    None,
                );
            }
            if pl.has_m(29) {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Fanuc rigid-tap sync M29 must not be emitted on Haas NGC Lathe (G84 is natively synchronous).",
                    None,
                );
            }
        } else if is_siemens {
            for &g in &pl.g_codes {
                if matches!(g, 20 | 21 | 28 | 43 | 49 | 50 | 74 | 92 | 98 | 99 | 187) {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_unsafe_modal_state",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        format!(
                            "ISO/Fanuc lathe code G{g} is invalid in native Siemens SINUMERIK turning."
                        ),
                        Some("Use native SINUMERIK codes: G71 (mm), G95 (mm/rev), LIMS= (CSS clamp), G33 (threading), SUPA (home)."),
                    );
                }
            }
            if pl.has_m(29) {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Fanuc M29 is invalid in native Siemens SINUMERIK turning (use MCALL CYCLE84).",
                    None,
                );
            }
        } else if is_okuma {
            for &g in &pl.g_codes {
                if g == 76 {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_unsafe_modal_state",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        "Fanuc threading cycle G76 is invalid on Okuma OSP-L; use native Okuma G71 compound threading.",
                        None,
                    );
                } else if matches!(g, 98 | 99) {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_unsafe_modal_state",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        format!("Fanuc feed mode code G{g} is invalid on Okuma OSP-L; use native Okuma G94 (mm/min) or G95 (mm/rev)."),
                        None,
                    );
                } else if g == 74 {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_unsafe_modal_state",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        "Fanuc 2-line peck drill G74 is invalid on Okuma OSP-L; use explicit deterministic peck drilling passes.",
                        None,
                    );
                } else if (54..=59).contains(&g) {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_unsafe_modal_state",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        format!("Fanuc work offset G{g} is invalid on Okuma OSP-L (use OSP Zero Set / G140-G141)."),
                        None,
                    );
                } else if matches!(g, 43 | 49 | 187 | 234 | 254 | 255) {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_unsafe_modal_state",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        format!("Mill-only code G{g} is forbidden on Okuma OSP-L lathe."),
                        None,
                    );
                }
            }
            if pl.has_m(51) {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "M51 is forbidden as coolant on Okuma OSP-L lathes (M51 is air blower/aux on OSP-L, not TSC; use M08/M09).",
                    None,
                );
            }
            if pl.has_m(6) {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Mill tool change M06 is forbidden on Okuma OSP-L lathe (use 6-digit Tttxxoo turret call).",
                    None,
                );
            }
            if pl.has_m(29) {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Fanuc rigid-tap sync M29 is invalid on Okuma OSP-L lathe.",
                    None,
                );
            }
        }

        // Process G-code modal updates
        for &g in &pl.g_codes {
            match g {
                21 => metric_g21 = true,
                71 | 710 if is_siemens => metric_g71 = true,
                18 => plane_g18 = true,
                40 => {
                    comp_g40 = true;
                    tnrc_active = None;
                }
                41 | 42 => {
                    tnrc_active = Some(g);
                }
                99 if !is_siemens && !is_okuma => {
                    feed_rev_g99 = true;
                    active_feed_mode = Some("mm_rev");
                }
                98 if !is_siemens && !is_okuma => {
                    active_feed_mode = Some("mm_min");
                }
                95 if is_siemens || is_okuma => {
                    feed_rev_g95 = true;
                    active_feed_mode = Some("mm_rev");
                }
                94 if is_siemens || is_okuma => {
                    active_feed_mode = Some("mm_min");
                }
                140 | 141 if is_okuma => {
                    if let Some(gc) = tnrc_active {
                        push_issue(
                            &mut issues,
                            "CNC-GC02",
                            "gcode_unsafe_modal_state",
                            program_key,
                            line_no,
                            cur_setup_idx,
                            format!(
                                "Okuma spindle mode switch G{g} commanded while TNRC G{gc} is active (Alarm-B 2463: cancel with G40 first)."
                            ),
                            None,
                        );
                    }
                }
                50 if !is_siemens => {
                    if let Some(sv) = pl.s {
                        if sv <= 0.0 {
                            push_issue(
                                &mut issues,
                                "CNC-GC02",
                                "gcode_unsafe_modal_state",
                                program_key,
                                line_no,
                                cur_setup_idx,
                                "G50 spindle clamp is missing a positive S<max_rpm> limit.",
                                None,
                            );
                        } else if sv > max_machine_rpm + 1e-6 {
                            push_issue(
                                &mut issues,
                                "CNC-GC02",
                                "gcode_unsafe_modal_state",
                                program_key,
                                line_no,
                                cur_setup_idx,
                                format!(
                                    "G50 S{:.0} exceeds lathe max_spindle_rpm ({:.0} RPM).",
                                    sv, max_machine_rpm
                                ),
                                Some("Clamp G50 S<max_rpm> to or below the machine's max_spindle_rpm."),
                            );
                        } else {
                            g50_clamp_set = true;
                        }
                    } else {
                        push_issue(
                            &mut issues,
                            "CNC-GC02",
                            "gcode_unsafe_modal_state",
                            program_key,
                            line_no,
                            cur_setup_idx,
                            "G50 spindle clamp is missing a positive S<max_rpm> limit.",
                            None,
                        );
                    }
                }
                96 | 961 => {
                    css_g96_active = true;
                    if is_siemens {
                        if lims_rpm.is_none() {
                            push_issue(
                                &mut issues,
                                "CNC-GC02",
                                "gcode_unsafe_modal_state",
                                program_key,
                                line_no,
                                cur_setup_idx,
                                "Siemens G96 constant surface speed activated without LIMS=<max_rpm> spindle speed clamp!",
                                Some("Emit G96 S<Vc> M3 LIMS=<max_rpm> to prevent spindle overspeed near X0."),
                            );
                        }
                    } else if !g50_clamp_set {
                        push_issue(
                            &mut issues,
                            "CNC-GC02",
                            "gcode_unsafe_modal_state",
                            program_key,
                            line_no,
                            cur_setup_idx,
                            "Constant surface speed G96 activated without prior G50 S<max_rpm> spindle clamp!",
                            Some("Always emit G50 S<max_rpm> before G96 to prevent spindle overspeed near X0."),
                        );
                    }
                }
                97 | 971 => css_g96_active = false,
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

        // Spindle & Haas NGC M88/M89 HPC spindle interlock tracking
        if is_haas && (pl.has_m(88) || pl.has_m(89)) {
            let hpc_code = if pl.has_m(88) { 88 } else { 89 };
            if pl.has_m(3) || pl.has_m(4) {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    format!(
                        "Haas HPC M{hpc_code} must not be combined on the same block as spindle start M03/M04 (M88/M89 stop the spindle)."
                    ),
                    Some("Emit M88 on its own block BEFORE S.. M03, and re-issue S.. M03 on a new block after M89 if cutting continues."),
                );
            }
            spindle_on = false;
            spindle_stopped_by_hpc = Some(hpc_code);
        } else {
            if pl.has_m(3) || pl.has_m(4) {
                spindle_on = true;
                spindle_stopped_by_hpc = None;
            }
            if pl.has_m(5) {
                spindle_on = false;
                spindle_stopped_by_hpc = None;
            }
        }

        // Tailstock engage / retract M-codes across all 4 lathe dialects (ISO, Haas, Siemens, Okuma)
        if let Some(em) = engage_m {
            if pl.has_m(em) {
                if spindle_on {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_tailstock_spindle_running",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        format!(
                            "Tailstock engage M{em:02} commanded while spindle is still running (missing M05 spindle stop)!"
                        ),
                        Some("Always stop the spindle (M05) and retract to safe_index before advancing the tailstock quill."),
                    );
                }
                events.push(LatheReplayEvent::Tailstock { line: line_no, engage: true });
                moves_by_setup.entry(cur_setup_idx).or_default().push(Move {
                    kind: "tailstock".into(),
                    setup_title: format!("Setup {cur_setup_idx}"),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    op_kind: "tailstock".into(),
                    source_line: line_no,
                    meta: json!({ "action": "engage" }),
                    ..Default::default()
                });
                continue;
            }
        }
        if let Some(rm) = retract_m {
            if pl.has_m(rm) {
                if spindle_on {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_tailstock_spindle_running",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        format!(
                            "Tailstock retract M{rm:02} commanded while spindle is still running (missing M05 spindle stop)!"
                        ),
                        Some("Always stop the spindle (M05) and retract to safe_index before retracting the tailstock quill."),
                    );
                }
                events.push(LatheReplayEvent::Tailstock { line: line_no, engage: false });
                moves_by_setup.entry(cur_setup_idx).or_default().push(Move {
                    kind: "tailstock".into(),
                    setup_title: format!("Setup {cur_setup_idx}"),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    op_kind: "tailstock".into(),
                    source_line: line_no,
                    meta: json!({ "action": "retract" }),
                    ..Default::default()
                });
                continue;
            }
        }

        // Check program end (M02 on Okuma OSP-L; M30 on ISO / Haas / Siemens)
        if (is_okuma && pl.has_m(2)) || (!is_okuma && pl.has_m(30)) {
            let end_code = if is_okuma { "M02" } else { "M30" };
            if is_okuma {
                saw_m02 = true;
            } else {
                saw_m30 = true;
            }
            if let Some(gc) = tnrc_active {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    format!("Program ended ({end_code}) while tool nose radius compensation G{gc} was still active (missing G40)."),
                    Some("Cancel TNRC with G40 before program end."),
                );
            }
            if in_tap_cycle {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    if is_siemens {
                        "Program ended (M30) while Siemens modal cycle MCALL CYCLE84 was still active (missing closing MCALL)."
                    } else {
                        "Program ended while lathe tap cycle G84 was still active (missing G80)."
                    },
                    None,
                );
            }
            if spindle_on {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: if is_external { Severity::Warning } else { Severity::Error },
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Lathe spindle was not stopped with M05 before {end_code}."),
                    hint: Some("Emit M05 before program end.".into()),
                    setup_index: Some(cur_setup_idx),
                    source_line: None,
                });
            }
            continue;
        }

        // Optional stop M01 (manual check_tool / operator inspection)
        if pl.has_m(1) {
            if in_safe_restart_header {
                in_safe_restart_header = false;
                continue;
            }
            events.push(LatheReplayEvent::Pause { line: line_no });
            continue;
        }

        // ISO / Haas G52 local work shift (e.g. remaining_stock Z shift & G52 Z0. cancel)
        if !is_siemens && !is_okuma && pl.has_g(52) {
            continue;
        }

        // Siemens TRANS / ATRANS programmable work shift (remaining_stock Z shift & bare TRANS cancel)
        if is_siemens && (pl.has_siemens_keyword("TRANS") || pl.has_siemens_keyword("ATRANS")) {
            continue;
        }

        // Renishaw macro calls G65 P9832/P9811/P9833/P9858 (probe Z datum & tool-setter checks)
        if !is_siemens && !is_okuma && pl.has_g(65) {
            if spindle_on {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Probe / tool-setter macro G65 executed while spindle is still running (missing M05).",
                    Some("Always stop the spindle (M05) before calling probing or tool-setter macros."),
                );
            }
            continue;
        }

        // LinuxCNC G38.2 probe move & G10 L20 work offset update
        if !is_siemens && !is_okuma && (pl.has_g_sub(38, 2) || pl.has_g(10)) {
            if pl.has_g_sub(38, 2) && spindle_on {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Probe move G38.2 executed while spindle is still running (missing M05).",
                    Some("Stop the spindle (M05) before G38.2 probing."),
                );
            }
            continue;
        }

        // Okuma OSP probe / tool-setter macro calls (`CALL OO10 ...`, `CALL OO30 ...`)
        if is_okuma {
            if let Some((ref target, _)) = pl.okuma_call {
                if matches!(target.as_str(), "OO10" | "OO30") {
                    if spindle_on {
                        push_issue(
                            &mut issues,
                            "CNC-GC02",
                            "gcode_unsafe_modal_state",
                            program_key,
                            line_no,
                            cur_setup_idx,
                            format!("Okuma probe/tool-setter macro CALL {target} executed while spindle is still running (missing M05)."),
                            Some("Stop the spindle (M05) before Okuma probing or tool-setter calls."),
                        );
                    }
                    continue;
                }
            }
        }

        // Program pause M00 (Op 1 -> Op 2 chuck flip, operator_stop, or manual tailstock stop)
        if pl.has_m(0) {
            let comment_upper = pl.comments.join(" ").to_ascii_uppercase();
            if comment_upper.contains("TAILSTOCK") {
                let is_engage = comment_upper.contains("ADVANCE") || comment_upper.contains("ENGAGE");
                if spindle_on {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_tailstock_spindle_running",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        format!(
                            "Manual tailstock {} M00 commanded while spindle is still running (missing M05 spindle stop)!",
                            if is_engage { "engage" } else { "retract" }
                        ),
                        Some("Always stop the spindle (M05) before an operator tailstock M00 stop."),
                    );
                }
                events.push(LatheReplayEvent::Tailstock {
                    line: line_no,
                    engage: is_engage,
                });
                moves_by_setup.entry(cur_setup_idx).or_default().push(Move {
                    kind: "tailstock".into(),
                    setup_title: format!("Setup {cur_setup_idx}"),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    op_kind: "tailstock".into(),
                    source_line: line_no,
                    meta: json!({ "action": if is_engage { "engage" } else { "retract" } }),
                    ..Default::default()
                });
            } else {
                events.push(LatheReplayEvent::Pause { line: line_no });
            }
            continue;
        }

        // G28 U0. / W0. machine home return
        if !is_siemens && !is_okuma && pl.has_g(28) {
            let (sd, sz) = default_safe_index(cur_setup_idx);
            if pl.u.is_some() || pl.x.is_some() {
                cur_dia = sd;
            }
            if pl.w.is_some() || pl.z.is_some() {
                cur_z = sz;
            }
            at_safe_home = true;
            continue;
        }

        // G04 dwell (ISO/Haas X/P/U seconds/ms, Siemens/Okuma F seconds)
        if pl.has_g(4) {
            let valid_dwell = pl.x.is_some_and(|v| v >= 0.0)
                || pl.p.is_some_and(|v| v >= 0.0)
                || pl.u.is_some_and(|v| v >= 0.0)
                || pl.f.is_some_and(|v| v >= 0.0);
            if !valid_dwell {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Lathe G04 dwell block is missing non-negative X, U, P, or F duration.",
                    None,
                );
            }
            continue;
        }

        // Siemens SUPA machine-coordinate safe retract (skip workpiece motion replay)
        if is_siemens && pl.has_siemens_keyword("SUPA") {
            if let Some(gc) = tnrc_active {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    format!("SUPA safe retract issued while G{gc} TNRC is active (cancel with G40 first)."),
                    None,
                );
            }
            if in_tap_cycle {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "SUPA safe retract issued while MCALL cycle is active (cancel with bare MCALL first).",
                    None,
                );
            }
            at_safe_home = true;
            continue;
        }

        // Haas G53 machine-coordinate safe index/home (skip workpiece motion replay)
        if pl.has_g(53) {
            if let Some(gc) = tnrc_active {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    format!("Machine-home move G53 issued while G{gc} TNRC is active (cancel with G40 first)."),
                    None,
                );
            }
            at_safe_home = true;
            continue;
        }

        // Siemens MCALL / CYCLE84 / CYCLE99 handling
        if is_siemens {
            if let Some((ref cname, ref cargs)) = pl.cycle_call {
                match cname.as_str() {
                    "CYCLE84" => {
                        if css_g96_active {
                            push_issue(
                                &mut issues,
                                "CNC-GC02",
                                "gcode_unsafe_modal_state",
                                program_key,
                                line_no,
                                cur_setup_idx,
                                "Siemens rigid tap CYCLE84 executed in G96 CSS mode instead of G97 constant RPM.",
                                Some("Switch to G97 constant RPM before MCALL CYCLE84."),
                            );
                        }
                        if active_d.is_none() {
                            push_issue(
                                &mut issues,
                                "CNC-GC02",
                                "gcode_unsafe_modal_state",
                                program_key,
                                line_no,
                                cur_setup_idx,
                                "Siemens CYCLE84 executed without active tool offset D1..D9.",
                                None,
                            );
                        }
                        let dp = cargs.get(3).and_then(|s| s.parse::<f64>().ok()).unwrap_or(0.0);
                        let mpit = cargs.get(7).and_then(|s| s.parse::<f64>().ok()).unwrap_or(0.0);
                        let pit = cargs.get(8).and_then(|s| s.parse::<f64>().ok()).unwrap_or(0.0);
                        let sst = cargs.get(10).and_then(|s| s.parse::<f64>().ok()).unwrap_or(0.0);
                        if mpit.abs() < 1e-6 && pit.abs() < 1e-6 {
                            push_issue(
                                &mut issues,
                                "CNC-GC02",
                                "gcode_unsafe_modal_state",
                                program_key,
                                line_no,
                                cur_setup_idx,
                                "Siemens CYCLE84 is missing nonzero thread pitch (PIT or MPIT).",
                                None,
                            );
                        }
                        if sst <= 0.0 {
                            push_issue(
                                &mut issues,
                                "CNC-GC02",
                                "gcode_unsafe_modal_state",
                                program_key,
                                line_no,
                                cur_setup_idx,
                                "Siemens CYCLE84 is missing positive tapping spindle speed SST.",
                                None,
                            );
                        }
                        if pl.has_siemens_keyword("MCALL") {
                            in_tap_cycle = true;
                            siemens_mcall_tap_depth = Some(dp);
                        } else {
                            let retract_z = cur_z;
                            events.push(LatheReplayEvent::Tap { line: line_no, z: dp });
                            moves_by_setup.entry(cur_setup_idx).or_default().push(Move {
                                kind: "cycle_tap".into(),
                                dia: Some(0.0),
                                z: Some(dp),
                                feed: Some(pit.abs().max(mpit.abs())),
                                tool_name: active_tool_name.clone(),
                                setup_title: format!("Setup {cur_setup_idx}"),
                                step_index: cur_step_index,
                                step_title: cur_step_title.clone(),
                                op_kind: "tap".into(),
                                source_line: line_no,
                                meta: json!({
                                    "depth_mm": dp.abs(),
                                    "retract_z_mm": retract_z
                                }),
                                ..Default::default()
                            });
                        }
                        continue;
                    }
                    "CYCLE99" => {
                        if css_g96_active {
                            push_issue(
                                &mut issues,
                                "CNC-GC02",
                                "gcode_unsafe_modal_state",
                                program_key,
                                line_no,
                                cur_setup_idx,
                                "Siemens threading cycle CYCLE99 executed while G96 CSS is active (must use G97).",
                                None,
                            );
                        }
                        if !spindle_on || active_d.is_none() {
                            push_issue(
                                &mut issues,
                                "CNC-GC02",
                                "gcode_unsafe_modal_state",
                                program_key,
                                line_no,
                                cur_setup_idx,
                                "Siemens CYCLE99 executed with spindle stopped or missing D1..D9 offset.",
                                None,
                            );
                        }
                        continue;
                    }
                    "CYCLE978" | "CYCLE982" => {
                        if spindle_on {
                            push_issue(
                                &mut issues,
                                "CNC-GC02",
                                "gcode_unsafe_modal_state",
                                program_key,
                                line_no,
                                cur_setup_idx,
                                format!("Siemens probe/tool-setter cycle {cname} executed while spindle is still running (missing M05)."),
                                Some("Stop the spindle (M05) before Siemens probing/tool-setter cycles."),
                            );
                        }
                        continue;
                    }
                    _ => {}
                }
            } else if pl.has_siemens_keyword("MCALL") {
                // Bare MCALL cancels modal cycle
                in_tap_cycle = false;
                siemens_mcall_tap_depth = None;
                continue;
            }
        }

        // Tool call handling
        if let Some(t_raw) = pl.t {
            let (safe_d, safe_z) = default_safe_index(cur_setup_idx);
            let clear_x_min = (stock_dia + 20.0).min(safe_d) - 1e-3;
            let clear_z_min = safe_z - 1e-3;
            if !at_safe_home && cur_dia < clear_x_min && cur_z < clear_z_min {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    format!(
                        "Turret tool change T{t_raw} commanded inside unsafe workpiece envelope (X{cur_dia:.3}, Z{cur_z:.3}; retract to safe_index X>={clear_x_min:.1} or Z>={safe_z:.1} or G28/G53 first)."
                    ),
                    Some("Retract turret to safe_index (or G28/G53/SUPA machine home) before indexing."),
                );
            }
            if let Some(gc) = tnrc_active {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    format!("Tool change T{t_raw} commanded while TNRC G{gc} is still active (missing G40)."),
                    Some("Cancel G41/G42 with G40 before indexing the turret."),
                );
            }
            if in_tap_cycle {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Tool change commanded while tapping cycle is still active.",
                    None,
                );
            }
            if is_siemens {
                if t_raw <= 0 || t_raw >= 100 {
                    let t_disp = if t_raw >= 100 {
                        format!("T{t_raw:04}")
                    } else {
                        format!("T{t_raw}")
                    };
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_unsafe_modal_state",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        format!(
                            "Invalid Siemens lathe tool call {t_disp}: 4-digit Fanuc Txxoo codes are forbidden in native SINUMERIK turning (use T<station> D1)."
                        ),
                        Some("Use native Siemens syntax `T1 D1` instead of `T0101`."),
                    );
                } else {
                    if pl.d.is_none() {
                        // Tool call without D-word requires subsequent D1..D9 before cutting
                        active_d = None;
                    }
                    let station = t_raw as usize;
                    let offset = active_d.unwrap_or(0) as usize;
                    active_tool_name = offset_table
                        .and_then(|tbl| tbl.t_tool_names.get(&station).cloned())
                        .or_else(|| resolve_tool_name_slot(station, &pl.comments, slot_map, all_tool_names));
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
            } else if is_okuma {
                if t_raw < 10_000 {
                    let t_disp = if t_raw >= 100 {
                        format!("T{t_raw:04}")
                    } else {
                        format!("T{t_raw}")
                    };
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_unsafe_modal_state",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        format!(
                            "Okuma OSP-L lathe requires 6-digit tool call T<TNRC><Station><Offset> (e.g. T010101); 4-digit/short {t_disp} is invalid."
                        ),
                        Some("Use 6-digit Okuma tool word Tttxxoo (e.g. T010101)."),
                    );
                } else {
                    let (_tnrc_opt, station, offset) = decode_okuma_tool_word(t_raw);
                    if station == 0 {
                        push_issue(
                            &mut issues,
                            "CNC-GC02",
                            "gcode_unsafe_modal_state",
                            program_key,
                            line_no,
                            cur_setup_idx,
                            format!("Okuma OSP-L tool call T{t_raw:06} has zero turret station."),
                            None,
                        );
                    }
                    has_active_tool_offset = offset > 0;
                    active_tool_name = offset_table
                        .and_then(|tbl| {
                            tbl.t_tool_names
                                .get(&(t_raw as usize))
                                .or_else(|| tbl.t_tool_names.get(&station))
                                .cloned()
                        })
                        .or_else(|| resolve_tool_name_slot(station, &pl.comments, slot_map, all_tool_names));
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
            } else if t_raw <= 0 {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    format!("Invalid lathe turret tool code T{t_raw}."),
                    None,
                );
            } else if is_haas && t_raw < 100 {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    format!("Haas NGC lathe tool call T{t_raw} must be a 4-digit Txxoo code (e.g. T0101)."),
                    None,
                );
            } else {
                let (station, offset) = decode_lathe_tool_word(t_raw);
                if is_haas && station == 0 {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_unsafe_modal_state",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        format!("Haas NGC lathe tool call T{t_raw:04} has zero turret station."),
                        None,
                    );
                }
                has_active_tool_offset = offset > 0;
                active_tool_name = offset_table
                    .and_then(|tbl| {
                        tbl.t_tool_names
                            .get(&(t_raw as usize))
                            .or_else(|| tbl.t_tool_names.get(&station))
                            .cloned()
                    })
                    .or_else(|| resolve_tool_name_slot(station, &pl.comments, slot_map, all_tool_names));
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

        // Haas NGC: Reject Fanuc 2-line G71 / G76; validate Haas 1-line G76
        if is_haas {
            if pl.has_g(71) && pl.p.is_none() && pl.q.is_none() && (pl.u.is_some() || pl.r.is_some()) {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Fanuc 2-line G71 U.. R.. format is invalid on native Haas NGC Lathe (use 1-line G71 P.. Q.. U.. W.. D.. F.. or explicit modal passes).",
                    None,
                );
                continue;
            }
            if pl.has_g(76) {
                if pl.x.is_none() && pl.z.is_none() && pl.p.is_some() && pl.q.is_some() && pl.r.is_some() {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_unsafe_modal_state",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        "Fanuc 2-line G76 P.. Q.. R.. format is invalid on native Haas NGC Lathe (use 1-line G76 X.. Z.. K.. D.. F..).",
                        None,
                    );
                    continue;
                }
                if css_g96_active {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_unsafe_modal_state",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        "Haas threading cycle G76 executed while G96 CSS is active (must switch to G97 constant RPM).",
                        None,
                    );
                }
                if !spindle_on {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_unsafe_modal_state",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        spindle_stopped_msg("Haas threading cycle G76", spindle_stopped_by_hpc),
                        None,
                    );
                }
                if !pl.k.is_some_and(|k| k > 0.0)
                    || !pl.d.is_some_and(|d| d > 0.0)
                    || !feed.is_some_and(|f| f > 0.0)
                {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_unsafe_modal_state",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        "Haas 1-line G76 requires positive K (thread height), D (first pass), and F (pitch).",
                        None,
                    );
                }
                continue;
            }
            if pl.has_g(32) && css_g96_active {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Haas single-pass threading G32 executed while G96 CSS is active (must switch to G97).",
                    None,
                );
            }
        }

        // G74 peck drill (ISO/Fanuc 2-line Q<microns> vs Haas NGC native 1-line K<mm>)
        if pl.has_g(74) && !is_siemens {
            if is_haas {
                if pl.z.is_none() && pl.r.is_some() {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_unsafe_modal_state",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        "Fanuc 2-line 'G74 R..' block is invalid on Haas NGC Lathe; use native 1-line 'G74 Z.. K<mm> F..'.",
                        Some("Haas NGC G74 uses 1-line format with decimal K in mm (retract set by Setting 22)."),
                    );
                    continue;
                }
                if pl.q.is_some() {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_unsafe_modal_state",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        "Fanuc micron Q word on G74 is invalid on Haas NGC Lathe; use decimal K<mm> peck increment.",
                        None,
                    );
                }
                if !spindle_on || feed.unwrap_or(0.0) <= 0.0 {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_unsafe_modal_state",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        if !spindle_on {
                            spindle_stopped_msg("Haas G74 peck drill cycle", spindle_stopped_by_hpc)
                        } else {
                            "Haas G74 peck drill cycle executed with missing or zero feed F.".into()
                        },
                        None,
                    );
                }
                let target_x = pl.x.unwrap_or(cur_dia);
                if target_x.abs() < 1e-3 && pl.d.is_some_and(|d| d.abs() > 1e-6) {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_unsafe_modal_state",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        "Haas G74 centerline peck drill must NOT specify a nonzero lateral D shift (risks snapping drill!).",
                        Some("Omit D on centerline X0. drilling; use G74 Z<depth> K<peck_mm> F<feed>."),
                    );
                }
                let z_end = pl.z.unwrap_or(cur_z);
                let k_mm = pl.k.unwrap_or(0.0);
                if k_mm <= 0.0 {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_unsafe_modal_state",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        "Haas 1-line G74 peck drill block is missing a positive decimal K<mm> peck increment.",
                        None,
                    );
                }
                let retract_z = cur_z.max(2.0);
                if active_feed_mode == Some("mm_rev") && feed.unwrap_or(0.0) > 10.0 {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_feed_mode_mismatch",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        format!(
                            "Haas G74 peck drill commands F{:.3} while feed-per-rev mode (G99) is active!",
                            feed.unwrap_or(0.0)
                        ),
                        Some("Emit G98 (feed-per-minute) for mm/min feeds, or reduce F to mm/rev."),
                    );
                }
                events.push(LatheReplayEvent::PeckDrill {
                    line: line_no,
                    z: z_end,
                    peck_mm: k_mm,
                    feed_mode: active_feed_mode,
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

            // Legacy ISO / Fanuc / Syntec 2-line G74
            if pl.z.is_none() && pl.r.is_some() {
                pending_g74_r = pl.r;
                continue;
            }
            if !spindle_on || feed.unwrap_or(0.0) <= 0.0 {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Lathe G74 peck drill cycle executed with spindle stopped or zero feed.",
                    None,
                );
            }
            let z_end = pl.z.unwrap_or(cur_z);
            let q_um = pl.q.unwrap_or(0.0);
            if q_um <= 0.0 {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Lathe G74 peck drill block is missing a positive Q peck increment.",
                    None,
                );
            }
            let peck_mm = q_um / 1000.0;
            let retract_z = cur_z.max(pending_g74_r.unwrap_or(2.0));
            pending_g74_r = None;
            if active_feed_mode == Some("mm_rev") && feed.unwrap_or(0.0) > 10.0 {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_feed_mode_mismatch",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    format!(
                        "Lathe G74 peck drill commands F{:.3} while feed-per-rev mode (G99) is active!",
                        feed.unwrap_or(0.0)
                    ),
                    Some("Emit G98 (feed-per-minute) for mm/min feeds, or use mm/rev."),
                );
            }
            events.push(LatheReplayEvent::PeckDrill {
                line: line_no,
                z: z_end,
                peck_mm,
                feed_mode: active_feed_mode,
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

        // ISO / Haas G84 rigid tap
        if pl.has_g(84) && !is_siemens {
            in_tap_cycle = true;
            if active_feed_mode == Some("mm_min") {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_feed_mode_mismatch",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Lathe tap cycle G84 executed in feed-per-minute mode (G98/G94) instead of feed-per-rev (G99/G95).",
                    Some("Restore G99 (or G95) before tapping."),
                );
            }
            if css_g96_active {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Lathe tap cycle G84 executed in G96 CSS mode instead of G97 constant RPM.",
                    Some("Switch to G97 constant RPM before tapping."),
                );
            }
            if !spindle_on {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    spindle_stopped_msg("Lathe tap cycle G84", spindle_stopped_by_hpc),
                    None,
                );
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

        // Siemens native synchronized threading G33
        if is_siemens && pl.has_g(33) {
            if css_g96_active {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Siemens threading pass G33 executed in G96 CSS mode instead of G97 constant RPM!",
                    Some("Threading must always run in G97 fixed RPM mode so pitch stays synchronized."),
                );
            }
            if !plane_g18 || !metric_g71 || !feed_rev_g95 || !comp_g40 || !diamon_active {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Siemens threading pass G33 executed before G18 G40 G71 G95 DIAMON header.",
                    None,
                );
            }
            if active_d.is_none() {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Siemens threading pass G33 executed without active tool offset D1..D9.",
                    None,
                );
            }
            let pitch = pl.k.or(pl.i).unwrap_or(0.0);
            if !spindle_on || pitch <= 0.0 {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Siemens threading pass G33 has spindle stopped or missing/zero lead K.",
                    None,
                );
            }
            let pass_dia = pl.x.unwrap_or(cur_dia);
            let z_end = pl.z.unwrap_or(cur_z);
            let prev_z = cur_z;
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
                    "z_start_mm": prev_z,
                    "z_end_mm": z_end,
                    "major_dia_mm": if side == "od" { pass_dia + 2.0 * 0.6134 * pitch } else { pass_dia },
                    "pitch_mm": pitch,
                    "side": side
                }),
                ..Default::default()
            });
            // Track thread start Z so the immediately following radial pullout `G00 X<clear>`
            // matches `simulate.rs`'s `cycle_thread` post-cycle `cur_z = z_start_mm`.
            g33_retract_z = Some(prev_z);
            cur_dia = pass_dia;
            cur_z = z_end;
            continue;
        }

        // Okuma OSP-L native G71 compound longitudinal threading cycle (NOT Fanuc roughing!)
        if is_okuma && pl.has_g(71) {
            if pl.p.is_some() || pl.q.is_some() {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Fanuc G71 P/Q roughing block is forbidden on Okuma OSP-L (G71 is compound threading on Okuma — emitting Fanuc roughing G71 crashes the machine!).",
                    Some("Use explicit modal turning passes or LAP G85/G87 for roughing on Okuma OSP-L."),
                );
                continue;
            }
            if css_g96_active {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Okuma threading cycle G71 executed in G96 CSS mode instead of G97 constant RPM!",
                    Some("Threading must always run in G97 fixed RPM mode so lead stays synchronized."),
                );
            }
            if !plane_g18 || !comp_g40 || !feed_rev_g95 {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Okuma threading cycle G71 executed before G18 G40 G95 safety header.",
                    None,
                );
            }
            if !has_active_tool_offset {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Okuma threading cycle G71 executed without active 6-digit tool offset Tttxxoo.",
                    None,
                );
            }
            let h_val = parse_okuma_h_word(raw).unwrap_or(0.0);
            let pitch = feed.unwrap_or(0.0);
            if !spindle_on || h_val <= 0.0 || pitch <= 0.0 {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Okuma threading cycle G71 requires spindle running, positive thread height H, and positive lead F.",
                    None,
                );
            }
            let final_dia = pl.x.unwrap_or(cur_dia);
            let z_end = pl.z.unwrap_or(cur_z);
            events.push(LatheReplayEvent::ThreadPass {
                line: line_no,
                dia: final_dia,
                z: z_end,
                pitch,
            });
            let side = lathe_tool_thread_side(prog, active_tool_name.as_deref());
            moves_by_setup.entry(cur_setup_idx).or_default().push(Move {
                kind: "cycle_thread".into(),
                dia: Some(final_dia),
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
                    "major_dia_mm": if side == "od" { final_dia + 2.0 * h_val } else { final_dia },
                    "pitch_mm": pitch,
                    "side": side
                }),
                ..Default::default()
            });
            continue;
        }

        // ISO / Haas G92 threading pass
        if pl.has_g(92) && !is_siemens {
            if active_feed_mode == Some("mm_min") {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_feed_mode_mismatch",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Threading pass G92 executed in feed-per-minute mode (G98) instead of feed-per-rev (G99).",
                    Some("Restore G99 before threading."),
                );
            }
            if css_g96_active {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Threading pass G92 executed in G96 CSS mode instead of G97 constant RPM!",
                    Some("Threading must always run in G97 fixed RPM mode so pitch stays synchronized."),
                );
            }
            if !spindle_on || feed.unwrap_or(0.0) <= 0.0 {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    if !spindle_on {
                        spindle_stopped_msg("Threading pass G92", spindle_stopped_by_hpc)
                    } else {
                        "Threading pass G92 has missing or zero pitch F.".into()
                    },
                    None,
                );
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
                    "major_dia_mm": if side == "od" { pass_dia + 2.0 * 0.6134 * pitch } else { pass_dia },
                    "pitch_mm": pitch,
                    "side": side
                }),
                ..Default::default()
            });
            continue;
        }

        // ISO G76 canned threading (two-line Syntec/Fanuc or one-line Fanuc)
        if pl.has_g(76) && !is_haas && !is_siemens && !is_okuma {
            if css_g96_active {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Threading cycle G76 executed in G96 CSS mode instead of G97 constant RPM!",
                    Some("Switch to G97 constant RPM before G76 threading."),
                );
            }
            if pl.x.is_none() && pl.z.is_none() && pl.p.is_some() {
                pending_g76_first = Some((line_no, pl.p.unwrap_or(0.0)));
                continue;
            }
            let is_two_line = pending_g76_first.take().is_some();
            if !spindle_on || feed.unwrap_or(0.0) <= 0.0 {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Threading cycle G76 has spindle stopped or missing/zero pitch F.",
                    None,
                );
            }
            if is_two_line && pl.p.unwrap_or(0.0) <= 0.0 {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "Two-line G76 second block is missing positive thread depth P (microns).",
                    None,
                );
            }
            if !is_two_line && pl.k.unwrap_or(0.0) <= 0.0 {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    "One-line G76 block is missing positive thread depth K.",
                    None,
                );
            }
            let final_dia = pl.x.unwrap_or(cur_dia);
            let z_end = pl.z.unwrap_or(cur_z);
            let pitch = feed.unwrap_or(1.5);
            events.push(LatheReplayEvent::ThreadCycle {
                line: line_no,
                final_dia,
                z: z_end,
                pitch,
            });
            let side = lathe_tool_thread_side(prog, active_tool_name.as_deref());
            moves_by_setup.entry(cur_setup_idx).or_default().push(Move {
                kind: "cycle_thread".into(),
                dia: Some(final_dia),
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
                    "major_dia_mm": if side == "od" { final_dia + 1.2 * pitch } else { final_dia },
                    "pitch_mm": pitch,
                    "side": side
                }),
                ..Default::default()
            });
            continue;
        }

        // Standard modal motion: G00 / G01 / G02 / G03 (plus Siemens MCALL CYCLE84 hole call)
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

            // Siemens modal MCALL CYCLE84 execution on rapid positioning block
            if is_siemens && in_tap_cycle && mode == 0 {
                if let Some(dp) = siemens_mcall_tap_depth {
                    let retract_z = cur_z;
                    events.push(LatheReplayEvent::Tap { line: line_no, z: dp });
                    moves_by_setup.entry(cur_setup_idx).or_default().push(Move {
                        kind: "cycle_tap".into(),
                        dia: Some(0.0),
                        z: Some(dp),
                        feed,
                        tool_name: active_tool_name.clone(),
                        setup_title: format!("Setup {cur_setup_idx}"),
                        step_index: cur_step_index,
                        step_title: cur_step_title.clone(),
                        op_kind: "tap".into(),
                        source_line: line_no,
                        meta: json!({
                            "depth_mm": dp.abs(),
                            "retract_z_mm": retract_z
                        }),
                        ..Default::default()
                    });
                    cur_dia = pl.x.unwrap_or(cur_dia);
                    cur_z = retract_z;
                    continue;
                }
            }

            if in_tap_cycle {
                push_issue(
                    &mut issues,
                    "CNC-GC02",
                    "gcode_unsafe_modal_state",
                    program_key,
                    line_no,
                    cur_setup_idx,
                    if is_siemens {
                        format!(
                            "Lathe motion G{mode:02} issued while Siemens MCALL CYCLE84 is still active (missing closing MCALL)."
                        )
                    } else {
                        format!(
                            "Lathe motion G{mode:02} issued while G84 tap cycle is still active (missing G80)."
                        )
                    },
                    None,
                );
            }

            let next_dia = pl.x.unwrap_or(cur_dia);
            let next_z = pl.z.unwrap_or(cur_z);

            if mode != 0 {
                if is_siemens {
                    if !plane_g18 || !metric_g71 || !feed_rev_g95 || !comp_g40 || !diamon_active {
                        push_issue(
                            &mut issues,
                            "CNC-GC02",
                            "gcode_unsafe_modal_state",
                            program_key,
                            line_no,
                            cur_setup_idx,
                            format!(
                                "Siemens lathe cut G{mode:02} executed before G18 G40 G71 G95 DIAMON safety header."
                            ),
                            Some("Ensure G18, G40, G71, G95, and DIAMON are active before turning cuts."),
                        );
                    }
                    if active_d.is_none() {
                        push_issue(
                            &mut issues,
                            "CNC-GC02",
                            "gcode_unsafe_modal_state",
                            program_key,
                            line_no,
                            cur_setup_idx,
                            format!(
                                "Siemens lathe cutting move G{mode:02} executed without active cutting edge offset D1..D9."
                            ),
                            Some("Command D1 (e.g. T1 D1) before any feed cut."),
                        );
                    }
                } else if is_okuma {
                    if !plane_g18 || !comp_g40 || !feed_rev_g95 {
                        push_issue(
                            &mut issues,
                            "CNC-GC02",
                            "gcode_unsafe_modal_state",
                            program_key,
                            line_no,
                            cur_setup_idx,
                            format!(
                                "Okuma OSP-L lathe cut G{mode:02} executed before G18 G40 G95 safety header."
                            ),
                            Some("Ensure G18, G40, and G95 are active before turning cuts."),
                        );
                    }
                    if !has_active_tool_offset {
                        push_issue(
                            &mut issues,
                            "CNC-GC02",
                            "gcode_unsafe_modal_state",
                            program_key,
                            line_no,
                            cur_setup_idx,
                            format!(
                                "Okuma OSP-L lathe cutting move G{mode:02} executed without active 6-digit tool offset Tttxxoo (oo > 0)."
                            ),
                            None,
                        );
                    }
                } else {
                    if !metric_g21 || !plane_g18 || !comp_g40 || !feed_rev_g99 {
                        push_issue(
                            &mut issues,
                            "CNC-GC02",
                            "gcode_unsafe_modal_state",
                            program_key,
                            line_no,
                            cur_setup_idx,
                            format!(
                                "Lathe cut G{mode:02} executed before G21 G40 G99 G18 safety header."
                            ),
                            None,
                        );
                    }
                    if is_haas && !has_active_tool_offset {
                        push_issue(
                            &mut issues,
                            "CNC-GC02",
                            "gcode_unsafe_modal_state",
                            program_key,
                            line_no,
                            cur_setup_idx,
                            format!(
                                "Haas NGC lathe cutting move G{mode:02} executed without active 4-digit tool offset Txxoo (oo > 0)."
                            ),
                            None,
                        );
                    }
                }
                let cur_tool_type_chk = active_tool_name
                    .as_deref()
                    .and_then(|n| prog.tools.get(n))
                    .and_then(|tf| tf.get("type"))
                    .and_then(EvalVal::as_str)
                    .unwrap_or("");
                let non_spinning_positioning = matches!(cur_tool_type_chk, "bar_stop" | "touch_probe")
                    && active_feed_mode == Some("mm_min");
                if !spindle_on && !non_spinning_positioning {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_unsafe_modal_state",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        spindle_stopped_msg(
                            &format!("Lathe cutting move G{mode:02}"),
                            spindle_stopped_by_hpc,
                        ),
                        Some("Start spindle (G96/G97 S.. M03) before any feed cut."),
                    );
                }
                if feed.unwrap_or(0.0) <= 0.0 {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_unsafe_modal_state",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        format!("Lathe cutting move G{mode:02} has missing or zero feedrate F."),
                        None,
                    );
                } else if active_feed_mode == Some("mm_rev") && feed.unwrap_or(0.0) > 10.0 {
                    push_issue(
                        &mut issues,
                        "CNC-GC02",
                        "gcode_feed_mode_mismatch",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        format!(
                            "Lathe cutting move G{mode:02} commands F{:.3} while feed-per-rev ({}) is active (looks like mm/min feed without {})!",
                            feed.unwrap_or(0.0),
                            if is_siemens || is_okuma { "G95" } else { "G99" },
                            if is_siemens || is_okuma { "G94" } else { "G98" }
                        ),
                        Some("Emit G98 (Fanuc/Haas) or G94 (Siemens/Okuma) before mm/min feed moves, then restore G99/G95."),
                    );
                }
            }

            let arc_radius = (if is_siemens { pl.cr.or(pl.r) } else { pl.r }).or_else(|| {
                if pl.i.is_some() || pl.k.is_some() {
                    Some(pl.i.unwrap_or(0.0).hypot(pl.k.unwrap_or(0.0)))
                } else {
                    None
                }
            });
            if mode == 2 || mode == 3 {
                if let Some(rv) = arc_radius {
                    let dr = (next_dia - cur_dia) * 0.5;
                    let dz = next_z - cur_z;
                    let chord = dr.hypot(dz);
                    if rv.abs() < 1e-4 || 2.0 * rv.abs() + ARC_RAD_TOL_MM < chord {
                        push_issue(
                            &mut issues,
                            "CNC-GC03",
                            "gcode_invalid_arc",
                            program_key,
                            line_no,
                            cur_setup_idx,
                            format!(
                                "Impossible lathe arc radius {}{:.3}mm for radial/Z chord {:.3}mm.",
                                if is_siemens && pl.cr.is_some() { "CR=" } else { "R" },
                                rv,
                                chord
                            ),
                            None,
                        );
                    }
                } else if pl.i.is_none() && pl.k.is_none() {
                    push_issue(
                        &mut issues,
                        "CNC-GC03",
                        "gcode_invalid_arc",
                        program_key,
                        line_no,
                        cur_setup_idx,
                        if is_siemens {
                            "Siemens lathe arc move (G02/G03) is missing CR= radius and I/K."
                        } else {
                            "Lathe arc move (G02/G03) is missing both R and I/K."
                        },
                        None,
                    );
                }
            }

            if !in_safe_restart_header {
                match mode {
                    0 => events.push(LatheReplayEvent::Rapid { line: line_no, dia: next_dia, z: next_z }),
                    1 => events.push(LatheReplayEvent::Linear {
                        line: line_no,
                        dia: next_dia,
                        z: next_z,
                        feed_mode: active_feed_mode,
                    }),
                    2 | 3 => events.push(LatheReplayEvent::Arc {
                        line: line_no,
                        cw: mode == 2,
                        dia: next_dia,
                        z: next_z,
                        r: arc_radius,
                        feed_mode: active_feed_mode,
                    }),
                    _ => {}
                }
            }

            let tool_type = active_tool_name
                .as_deref()
                .and_then(|n| prog.tools.get(n))
                .and_then(|tf| tf.get("type"))
                .and_then(EvalVal::as_str)
                .unwrap_or("");

            let (sim_kind, op_kind, meta) = if mode == 0 {
                let rk = match tool_type {
                    "bar_stop" => "bar_stop",
                    "touch_probe" => "locate_datum",
                    _ => "rapid",
                };
                ("rapid", rk, json!({}))
            } else if matches!(tool_type, "twist_drill" | "center_drill") && next_z < cur_z - 0.1 {
                let exp_setup_opt = prog.setups.get(cur_setup_idx.saturating_sub(1));
                let front_z_cur = exp_setup_opt
                    .map(|es| crate::validator::lathe_front_face_z(prog, es))
                    .unwrap_or(0.0);
                let drill_depth = (front_z_cur - next_z).abs();
                (
                    "cycle_drill",
                    "drill",
                    json!({
                        "depth_mm": drill_depth,
                        "z_bottom_mm": next_z,
                        "z_start_mm": front_z_cur,
                        "retract_z_mm": cur_z.max(front_z_cur + 2.0)
                    }),
                )
            } else {
                let kind_str = match mode {
                    2 => "arc_cw",
                    3 => "arc_ccw",
                    _ => "linear",
                };
                let okind = match tool_type {
                    "bar_stop" => "bar_stop",
                    "touch_probe" => "locate_datum",
                    "part_off" => "part_off",
                    "od_groove" | "id_groove" => "groove",
                    "id_bore" | "id_thread" => "bore_rough",
                    _ => {
                        let exp_setup_opt = prog.setups.get(cur_setup_idx.saturating_sub(1));
                        let front_z_cur = exp_setup_opt
                            .map(|es| crate::validator::lathe_front_face_z(prog, es))
                            .unwrap_or(0.0);
                        let is_radial_inward = (next_z - cur_z).abs() < 0.05
                            && next_dia < cur_dia - 0.1
                            && next_dia <= pre_bore + 0.5
                            && next_z >= front_z_cur - 0.05;
                        if is_radial_inward { "face" } else { "turn_rough" }
                    }
                };
                (kind_str, okind, json!({}))
            };

            let sim_z = if mode == 0 && pl.z.is_none() {
                g33_retract_z.take().unwrap_or(next_z)
            } else {
                g33_retract_z = None;
                next_z
            };

            moves_by_setup.entry(cur_setup_idx).or_default().push(Move {
                kind: sim_kind.into(),
                dia: Some(next_dia),
                z: Some(sim_z),
                r: arc_radius,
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
            at_safe_home = false;
        }
    }

    if !is_external {
        if is_siemens {
            if !saw_siemens_header {
                push_issue(
                    &mut issues,
                    "CNC-GC01",
                    "gcode_syntax_error",
                    program_key,
                    1,
                    first_setup_idx,
                    "Siemens turning program is missing a '%_N_..._MPF' or ';' header.",
                    None,
                );
            }
        } else if is_okuma {
            if !saw_okuma_header {
                push_issue(
                    &mut issues,
                    "CNC-GC01",
                    "gcode_syntax_error",
                    program_key,
                    1,
                    first_setup_idx,
                    "Okuma OSP-L turning program is missing a '$<PROG>.MIN%' header.",
                    None,
                );
            }
        } else if !saw_o {
            push_issue(
                &mut issues,
                "CNC-GC01",
                "gcode_syntax_error",
                program_key,
                1,
                first_setup_idx,
                "Lathe G-code program is missing an O<number> header.",
                None,
            );
        }

        if is_okuma {
            if !saw_m02 {
                push_issue(
                    &mut issues,
                    "CNC-GC01",
                    "gcode_syntax_error",
                    program_key,
                    total_source_lines.max(1),
                    cur_setup_idx,
                    "Okuma OSP-L turning program is missing M02 program end.",
                    Some("End Okuma OSP-L .min programs with M02 (no trailing %)."),
                );
            }
        } else if !saw_m30 {
            push_issue(
                &mut issues,
                "CNC-GC01",
                "gcode_syntax_error",
                program_key,
                total_source_lines.max(1),
                cur_setup_idx,
                "Lathe G-code program is missing M30 program end.",
                None,
            );
        }
    } else if !saw_m30 && !saw_m02 {
        if let Some(gc) = tnrc_active {
            push_issue(
                &mut issues,
                "CNC-GC02",
                "gcode_unsafe_modal_state",
                program_key,
                total_source_lines.max(1),
                cur_setup_idx,
                format!("Program ended while tool nose radius compensation G{gc} was still active (missing G40)."),
                Some("Cancel TNRC with G40 before program end."),
            );
        }
    }

    if let Some((first_ln, _)) = pending_g76_first {
        push_issue(
            &mut issues,
            "CNC-GC02",
            "gcode_unsafe_modal_state",
            program_key,
            first_ln,
            first_setup_idx,
            "Two-line G76 threading block reached EOF without second G76 block.",
            None,
        );
    }

    super::append_controller_compliance_issues(
        &nc_text,
        dialect,
        program_key,
        Some(first_setup_idx),
        &mut issues,
    );

    let modal_errors = issues.iter().filter(|i| i.severity == Severity::Error).count();

    let eq_start = issues.len();
    let mut max_dev = 0.0f64;
    if !expected_setups.is_empty() {
        for exp in expected_setups {
            if let Some(obs_wo) = work_offset_by_setup.get(&exp.index) {
                if obs_wo != &exp.work_offset {
                    push_issue(
                        &mut issues,
                        "CNC-GC04",
                        "gcode_motion_mismatch",
                        program_key,
                        1,
                        exp.index,
                        format!(
                            "Lathe Setup {} work offset mismatch: G-code used '{}', expected '{}'.",
                            exp.index, obs_wo, exp.work_offset
                        ),
                        None,
                    );
                }
            }
        }
        let expected_events = expand_expected_lathe_events(
            prog,
            expected_setups,
            slot_map,
            dialect,
            machine_opt.as_ref(),
            opts,
            prog_kind == "lathe_combined",
        );
        max_dev = compare_lathe_events(
            program_key,
            first_setup_idx,
            &expected_events,
            &events,
            &mut issues,
            &mut divergences,
        );
    }
    let equivalence_errors = issues[eq_start..]
        .iter()
        .filter(|i| i.severity == Severity::Error)
        .count();

    let plan_cutting_segments: usize = expected_setups.iter().map(count_plan_cutting_moves).sum();
    let gcode_cutting_segments: usize = moves_by_setup
        .values()
        .flat_map(|v| v.iter())
        .filter(|m| is_cutting_move_kind(&m.kind))
        .count();

    let summary = GcodeProgramSummary {
        program_key: program_key.to_string(),
        kind: prog_kind.into(),
        setup_index: if expected_setups.len() == 1 {
            Some(first_setup_idx)
        } else {
            None
        },
        ok: modal_errors == 0 && equivalence_errors == 0,
        total_lines: total_source_lines,
        replayed_moves: events.len(),
        modal_errors,
        equivalence_errors,
        sim_collisions: 0,
        part_gouges: 0,
        max_deviation_mm: r3(max_dev),
        plan_cutting_segments,
        gcode_cutting_segments,
        matched: equivalence_errors == 0 && max_dev <= COMPARE_TOL_MM && divergences.is_empty(),
    };

    let mut out_setups = Vec::new();
    for exp in expected_setups {
        let mut mvs = moves_by_setup.remove(&exp.index).unwrap_or_default();
        for mv in &mut mvs {
            if mv.gcode_line.is_none() && mv.source_line > 0 {
                mv.gcode_line = Some(mv.source_line);
            }
        }
        out_setups.push(SetupMotion {
            index: exp.index,
            title: exp.title.clone(),
            orientation: exp.orientation.clone(),
            work_offset: work_offset_by_setup
                .get(&exp.index)
                .cloned()
                .unwrap_or_else(|| exp.work_offset.clone()),
            work_offsets: Vec::new(),
            station_order: None,
            g52_shift: None,
            datum_comments: Vec::new(),
            soft_jaw: None,
            flipped: exp.flipped,
            setup_pause: exp.setup_pause.clone(),
            engagement_opt: None,
            moves: mvs,
        });
    }
    for (idx, mut mvs) in moves_by_setup {
        for mv in &mut mvs {
            if mv.gcode_line.is_none() && mv.source_line > 0 {
                mv.gcode_line = Some(mv.source_line);
            }
        }
        out_setups.push(SetupMotion {
            index: idx,
            title: format!("Setup {idx}"),
            orientation: "lathe".into(),
            work_offset: work_offset_by_setup
                .get(&idx)
                .cloned()
                .unwrap_or_else(|| "G54".into()),
            work_offsets: Vec::new(),
            station_order: None,
            g52_shift: None,
            datum_comments: Vec::new(),
            soft_jaw: None,
            flipped: false,
            setup_pause: None,
            engagement_opt: None,
            moves: mvs,
        });
    }

    (summary, issues, divergences, out_setups)
}

fn spindle_stopped_msg(op_label: &str, stopped_by_hpc: Option<i32>) -> String {
    if let Some(mcode) = stopped_by_hpc {
        format!(
            "{op_label} executed after Haas HPC M{mcode} without a subsequent S.. M03/M04 spindle restart (M88/M89 stop the spindle on Haas NGC)."
        )
    } else {
        format!("{op_label} executed while spindle is stopped.")
    }
}

fn lathe_tool_thread_side(prog: &ExpandedProgram, tool_name: Option<&str>) -> &'static str {
    let ttype = tool_name
        .and_then(|n| prog.tools.get(n))
        .and_then(|tf| tf.get("type"))
        .and_then(EvalVal::as_str)
        .unwrap_or("od_thread");
    if ttype.starts_with("id") { "id" } else { "od" }
}

/// Parse exact floating-point `H<val>` word from an Okuma `G71` threading line
/// (avoids integer rounding on `ParsedLine.h: Option<i64>` for small metric pitches).
fn parse_okuma_h_word(raw: &str) -> Option<f64> {
    let mut clean = String::with_capacity(raw.len());
    let mut in_paren = false;
    for ch in raw.chars() {
        if ch == ';' && !in_paren {
            break;
        }
        if ch == '(' {
            in_paren = true;
            continue;
        }
        if ch == ')' {
            in_paren = false;
            continue;
        }
        if !in_paren {
            clean.push(ch);
        }
    }
    let bytes = clean.as_bytes();
    let mut i = 0usize;
    while i < bytes.len() {
        if bytes[i].to_ascii_uppercase() == b'H' {
            let mut j = i + 1;
            let start = j;
            if j < bytes.len() && (bytes[j] == b'+' || bytes[j] == b'-') {
                j += 1;
            }
            let mut saw_digit = false;
            while j < bytes.len() && (bytes[j].is_ascii_digit() || bytes[j] == b'.') {
                if bytes[j].is_ascii_digit() {
                    saw_digit = true;
                }
                j += 1;
            }
            if saw_digit {
                if let Ok(v) = clean[start..j].parse::<f64>() {
                    return Some(v);
                }
            }
        }
        i += 1;
    }
    None
}

fn expand_expected_lathe_events(
    prog: &ExpandedProgram,
    setups: &[SetupMotion],
    slot_map: &HashMap<String, ToolSlot>,
    dialect: ControllerDialect,
    machine_opt: Option<&crate::machines::MachineProfile>,
    opts: &LathePostOptions,
    is_combined: bool,
) -> Vec<LatheReplayEvent> {
    let is_siemens = dialect == ControllerDialect::Siemens840d;
    let is_okuma = dialect == ControllerDialect::OkumaOsp;
    let is_iso = matches!(dialect, ControllerDialect::SyntecTurn | ControllerDialect::FanucIso);
    let stock_dia = crate::turning_geom::resolve_turning_stock(&prog.stock, 40.0).envelope_dia_mm;
    let mut out = Vec::new();

    for (s_pos, setup) in setups.iter().enumerate() {
        let exp_s = prog.setups.get(setup.index.saturating_sub(1));
        let (safe_d, safe_z) = match exp_s.and_then(|s| s.safety.get("safe_index")) {
            Some(EvalVal::Tuple(t)) if t.len() == 2 => (
                t[0].as_qty().map(|q| q.value).unwrap_or(stock_dia + 80.0),
                t[1].as_qty().map(|q| q.value).unwrap_or(50.0),
            ),
            _ => (stock_dia + 80.0, 50.0),
        };
        let (mut cd, mut cz) = (safe_d, safe_z);
        let mut mx: Option<String> = None;
        let mut mz: Option<String> = None;

        // Every controller stops between setups unless the setup asked for `pause: none`.
        let expects_setup_pause =
            is_combined && s_pos > 0 && setup.setup_pause.as_deref() != Some("none");
        if expects_setup_pause {
            out.push(LatheReplayEvent::Pause { line: 0 });
        }

        for mv in &setup.moves {
            match mv.kind.as_str() {
                "tool_change" => {
                    if is_iso && opts.use_g28_home {
                        cd = safe_d;
                        cz = safe_z;
                    }
                    let tn = mv.tool_name.as_deref().unwrap_or("TOOL");
                    let slot = slot_map.get(tn).copied().unwrap_or_else(|| ToolSlot::simple(1));
                    let st = slot.tool_number;
                    let off = slot.h_offset();
                    mx = None;
                    mz = None;
                    out.push(LatheReplayEvent::ToolChange {
                        line: mv.source_line,
                        station: st,
                        offset: if is_siemens { 1 } else { off },
                    });
                }
                "pause" | "operator_stop" | "optional_stop" => {
                    mx = None;
                    mz = None;
                    out.push(LatheReplayEvent::Pause { line: mv.source_line });
                }
                "probe_datum_z" | "check_tool" => {
                    mx = None;
                    mz = None;
                }
                "tailstock" => {
                    let act = mv.meta["action"].as_str().unwrap_or("retract");
                    let is_manual = match machine_opt {
                        Some(m) => crate::post_lathe::tailstock_is_manual(mv, m),
                        None => mv.meta["mode"].as_str() == Some("manual"),
                    };
                    if is_manual {
                        mx = None;
                        mz = None;
                    }
                    out.push(LatheReplayEvent::Tailstock {
                        line: mv.source_line,
                        engage: matches!(act, "engage" | "advance" | "in"),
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
                    let has_tnrc = mv
                        .meta
                        .get("tnrc")
                        .and_then(|v| v.as_str())
                        .is_some_and(|s| matches!(s, "G41" | "G42" | "G40"));
                    let fx = mv.dia.map(fmt_modal);
                    let fz = mv.z.map(fmt_modal);
                    let changed = has_tnrc
                        || fx.as_ref().is_some_and(|s| mx.as_deref() != Some(s.as_str()))
                        || fz.as_ref().is_some_and(|s| mz.as_deref() != Some(s.as_str()));
                    if changed {
                        cd = mv.dia.unwrap_or(cd);
                        cz = mv.z.unwrap_or(cz);
                        if let Some(s) = fx { mx = Some(s); }
                        if let Some(s) = fz { mz = Some(s); }
                        let exp_fm = match mv.feed_mode.as_deref() {
                            Some("mm_min") => Some("mm_min"),
                            Some("mm_rev") => Some("mm_rev"),
                            _ => None,
                        };
                        out.push(LatheReplayEvent::Linear { line: mv.source_line, dia: cd, z: cz, feed_mode: exp_fm });
                    }
                }
                "arc_cw" | "arc_ccw" => {
                    cd = mv.dia.unwrap_or(cd);
                    cz = mv.z.unwrap_or(cz);
                    if let Some(d) = mv.dia { mx = Some(fmt_modal(d)); }
                    if let Some(z) = mv.z { mz = Some(fmt_modal(z)); }
                    let exp_fm = match mv.feed_mode.as_deref() {
                        Some("mm_min") => Some("mm_min"),
                        Some("mm_rev") => Some("mm_rev"),
                        _ => None,
                    };
                    out.push(LatheReplayEvent::Arc {
                        line: mv.source_line,
                        cw: mv.kind == "arc_cw",
                        dia: cd,
                        z: cz,
                        r: mv.r,
                        feed_mode: exp_fm,
                    });
                }
                "cycle_drill" | "cycle_peck" => {
                    let depth = mv.meta["depth_mm"].as_f64().unwrap_or(10.0);
                    let z_start = mv.meta["z_start_mm"].as_f64().unwrap_or(0.0);
                    let z_bottom = mv.meta["z_bottom_mm"].as_f64().unwrap_or(-depth);
                    let peck = mv.meta["peck_mm"].as_f64().unwrap_or(0.0);
                    let retract = mv.meta["retract_z_mm"].as_f64().unwrap_or(2.0);
                    let exp_fm = match mv.feed_mode.as_deref() {
                        Some("mm_min") => Some("mm_min"),
                        Some("mm_rev") => Some("mm_rev"),
                        _ => None,
                    };
                    if peck > 0.0 && (is_siemens || is_okuma) {
                        let mut z_cur = 0.0f64;
                        let clearance = 1.0f64;
                        let mut first = true;
                        while z_cur < depth - 1e-6 {
                            let z_next = (z_cur + peck).min(depth);
                            if !first {
                                let z_app = z_start - (z_cur - clearance).max(0.0);
                                out.push(LatheReplayEvent::Rapid {
                                    line: mv.source_line,
                                    dia: cd,
                                    z: z_app,
                                });
                            }
                            out.push(LatheReplayEvent::Linear {
                                line: mv.source_line,
                                dia: cd,
                                z: z_start - z_next,
                                feed_mode: exp_fm,
                            });
                            out.push(LatheReplayEvent::Rapid {
                                line: mv.source_line,
                                dia: cd,
                                z: retract,
                            });
                            first = false;
                            z_cur = z_next;
                        }
                    } else if peck > 0.0 {
                        out.push(LatheReplayEvent::PeckDrill {
                            line: mv.source_line,
                            z: z_bottom,
                            peck_mm: peck,
                            feed_mode: exp_fm,
                        });
                    } else {
                        out.push(LatheReplayEvent::Linear { line: mv.source_line, dia: cd, z: z_bottom, feed_mode: exp_fm });
                        out.push(LatheReplayEvent::Rapid { line: mv.source_line, dia: cd, z: retract });
                    }
                    cz = retract;
                    mx = None;
                    mz = None;
                }
                "cycle_tap" => {
                    let depth = mv.meta["depth_mm"].as_f64().unwrap_or(10.0);
                    let z_bottom = mv.meta["z_bottom_mm"].as_f64().unwrap_or(-depth);
                    out.push(LatheReplayEvent::Tap { line: mv.source_line, z: z_bottom });
                    mx = None;
                    mz = None;
                }
                "cycle_thread" => {
                    let major = mv.meta["major_dia_mm"].as_f64().unwrap_or(20.0);
                    let minor = mv.meta["minor_dia_mm"].as_f64().unwrap_or(major - 1.84);
                    let side = mv.meta["side"].as_str().unwrap_or("od");
                    let final_dia = mv.meta["final_dia_mm"]
                        .as_f64()
                        .unwrap_or(if side == "id" { major } else { minor });
                    let pitch = mv.meta["pitch_mm"].as_f64().unwrap_or(1.5);
                    let z_end = mv.meta["z_end_mm"].as_f64().unwrap_or(-20.0);
                    let z_start = mv.meta["z_start_mm"].as_f64().unwrap_or(cz);
                    let clear_dia = cd.max(major + 2.0);
                    let pass_z_starts: Vec<f64> = mv.meta["pass_z_starts_mm"]
                        .as_array()
                        .map(|a| a.iter().filter_map(|v| v.as_f64()).collect())
                        .unwrap_or_default();
                    let mode = if is_iso {
                        opts.thread_cycle.unwrap_or_else(|| {
                            match mv.meta["cycle"].as_str().unwrap_or("g92") {
                                "g76" | "g76_two_line" => ThreadCycleMode::G76TwoLine,
                                "g76_one_line" => ThreadCycleMode::G76OneLine,
                                _ => ThreadCycleMode::G92,
                            }
                        })
                    } else {
                        ThreadCycleMode::G92
                    };
                    let taper = mv.meta["taper_mm"].as_f64().unwrap_or(0.0);
                    if is_okuma {
                        let total_rad_depth = mv.meta["pass_depths_mm"]
                            .as_array()
                            .and_then(|arr| arr.last())
                            .and_then(|v| v.as_f64())
                            .unwrap_or(0.6134 * pitch);
                        let okuma_final_dia = mv.meta["final_dia_mm"]
                            .as_f64()
                            .unwrap_or(major - 2.0 * total_rad_depth);
                        out.push(LatheReplayEvent::ThreadPass {
                            line: mv.source_line,
                            dia: okuma_final_dia,
                            z: z_end,
                            pitch,
                        });
                    } else if matches!(mode, ThreadCycleMode::G76TwoLine | ThreadCycleMode::G76OneLine) {
                        out.push(LatheReplayEvent::ThreadCycle {
                            line: mv.source_line,
                            final_dia,
                            z: z_end,
                            pitch,
                        });
                    } else if let Some(arr) = mv.meta["pass_depths_mm"].as_array() {
                        let front_z = mv.meta["front_z_mm"].as_f64().unwrap_or(0.0).max(0.0);
                        let mut cur_tz = z_start;
                        for (idx, d) in arr.iter().enumerate() {
                            if let Some(dv) = d.as_f64() {
                                let zp = pass_z_starts.get(idx).copied().unwrap_or(z_start);
                                let pass_dia = if side == "id" {
                                    minor + 2.0 * dv
                                } else {
                                    major - 2.0 * dv
                                };
                                if is_siemens {
                                    if (zp - cur_tz).abs() > 1e-4 {
                                        if zp < front_z - 1e-6 {
                                            out.push(LatheReplayEvent::Linear {
                                                line: mv.source_line,
                                                dia: clear_dia,
                                                z: zp,
                                                feed_mode: Some("mm_rev"),
                                            });
                                        } else {
                                            out.push(LatheReplayEvent::Rapid {
                                                line: mv.source_line,
                                                dia: clear_dia,
                                                z: zp,
                                            });
                                        }
                                    }
                                    let start_pass_dia = if taper.abs() > 1e-6 {
                                        (pass_dia + 2.0 * taper).max(0.2)
                                    } else {
                                        pass_dia
                                    };
                                    out.push(LatheReplayEvent::Rapid {
                                        line: mv.source_line,
                                        dia: start_pass_dia,
                                        z: zp,
                                    });
                                    out.push(LatheReplayEvent::ThreadPass {
                                        line: mv.source_line,
                                        dia: pass_dia,
                                        z: z_end,
                                        pitch,
                                    });
                                    out.push(LatheReplayEvent::Rapid {
                                        line: mv.source_line,
                                        dia: clear_dia,
                                        z: z_end,
                                    });
                                    out.push(LatheReplayEvent::Rapid {
                                        line: mv.source_line,
                                        dia: clear_dia,
                                        z: z_start,
                                    });
                                    cur_tz = z_start;
                                } else {
                                    if (zp - cur_tz).abs() > 1e-4 {
                                        if zp < front_z - 1e-6 {
                                            out.push(LatheReplayEvent::Linear {
                                                line: mv.source_line,
                                                dia: cd,
                                                z: zp,
                                                feed_mode: Some("mm_rev"),
                                            });
                                        } else {
                                            out.push(LatheReplayEvent::Rapid {
                                                line: mv.source_line,
                                                dia: cd,
                                                z: zp,
                                            });
                                        }
                                        cur_tz = zp;
                                    }
                                    out.push(LatheReplayEvent::ThreadPass {
                                        line: mv.source_line,
                                        dia: pass_dia,
                                        z: z_end,
                                        pitch,
                                    });
                                }
                            }
                        }
                        if !is_siemens {
                            cz = cur_tz;
                        }
                    }
                    if is_siemens {
                        cd = clear_dia;
                        cz = z_start;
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
    divergences: &mut Vec<GcodeDivergence>,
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
                            "Lathe tool call mismatch: G-code emitted station {as_} offset {ao}, expected station {es} offset {eo}."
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
            ) => {
                let d = ((ed - ad).powi(2) + (ez - az).powi(2)).sqrt();
                max_dev = max_dev.max(d);
                if d > COMPARE_TOL_MM && divergences.len() < MAX_COMPARE_DIVERGENCES {
                    divergences.push(GcodeDivergence {
                        setup_index: setup_idx,
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        position_xyz: [r3(*ad * 0.5), 0.0, r3(*az)],
                        deviation_mm: r3(d),
                        reason: format!("Lathe rapid endpoint diverged by {:.3}mm", d),
                    });
                }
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
                LatheReplayEvent::Linear { dia: ed, z: ez, feed_mode: efm, line: src_ln },
                LatheReplayEvent::Linear { dia: ad, z: az, feed_mode: afm, line: gc_ln },
            ) => {
                if let (Some(e), Some(a)) = (efm, afm) {
                    if e != a {
                        reported += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_feed_mode_mismatch".into(),
                            program_key: program_key.into(),
                            gcode_line: *gc_ln,
                            message: format!(
                                "Lathe feed mode mismatch: G-code active mode is '{a}', expected '{e}'."
                            ),
                            hint: Some("Ensure G98/G99 (or G94/G95) matches the programmed feed units.".into()),
                            setup_index: Some(setup_idx),
                            source_line: Some(*src_ln),
                        });
                    }
                }
                let d = ((ed - ad).powi(2) + (ez - az).powi(2)).sqrt();
                max_dev = max_dev.max(d);
                if d > COMPARE_TOL_MM && divergences.len() < MAX_COMPARE_DIVERGENCES {
                    divergences.push(GcodeDivergence {
                        setup_index: setup_idx,
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        position_xyz: [r3(*ad * 0.5), 0.0, r3(*az)],
                        deviation_mm: r3(d),
                        reason: format!("Lathe linear endpoint diverged by {:.3}mm", d),
                    });
                }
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
                LatheReplayEvent::Arc { cw: ecw, dia: ed, z: ez, r: er, feed_mode: efm, line: src_ln },
                LatheReplayEvent::Arc { cw: acw, dia: ad, z: az, r: ar, feed_mode: afm, line: gc_ln },
            ) => {
                if let (Some(e), Some(a)) = (efm, afm) {
                    if e != a {
                        reported += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_feed_mode_mismatch".into(),
                            program_key: program_key.into(),
                            gcode_line: *gc_ln,
                            message: format!(
                                "Lathe arc feed mode mismatch: G-code active mode is '{a}', expected '{e}'."
                            ),
                            hint: Some("Ensure G98/G99 (or G94/G95) matches the programmed feed units.".into()),
                            setup_index: Some(setup_idx),
                            source_line: Some(*src_ln),
                        });
                    }
                }
                if ecw != acw {
                    if divergences.len() < MAX_COMPARE_DIVERGENCES {
                        divergences.push(GcodeDivergence {
                            setup_index: setup_idx,
                            program_key: program_key.into(),
                            gcode_line: *gc_ln,
                            position_xyz: [r3(*ad * 0.5), 0.0, r3(*az)],
                            deviation_mm: r3(((ed - ad).powi(2) + (ez - az).powi(2)).sqrt()),
                            reason: format!(
                                "Lathe arc direction mismatch: {} vs expected {}",
                                if *acw { "G02" } else { "G03" },
                                if *ecw { "G02" } else { "G03" }
                            ),
                        });
                    }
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
                if d.max(dr) > COMPARE_TOL_MM && divergences.len() < MAX_COMPARE_DIVERGENCES {
                    divergences.push(GcodeDivergence {
                        setup_index: setup_idx,
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        position_xyz: [r3(*ad * 0.5), 0.0, r3(*az)],
                        deviation_mm: r3(d.max(dr)),
                        reason: format!("Lathe arc diverged by {:.3}mm", d.max(dr)),
                    });
                }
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
                LatheReplayEvent::PeckDrill { z: ez, peck_mm: ep, feed_mode: efm, line: src_ln },
                LatheReplayEvent::PeckDrill { z: az, peck_mm: ap, feed_mode: afm, line: gc_ln },
            ) => {
                if let (Some(e), Some(a)) = (efm, afm) {
                    if e != a {
                        reported += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_feed_mode_mismatch".into(),
                            program_key: program_key.into(),
                            gcode_line: *gc_ln,
                            message: format!(
                                "Lathe G74 peck drill feed mode mismatch: G-code active mode is '{a}', expected '{e}'."
                            ),
                            hint: Some("Ensure G98/G99 matches the programmed feed units.".into()),
                            setup_index: Some(setup_idx),
                            source_line: Some(*src_ln),
                        });
                    }
                }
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
                            "G74 peck drill mismatch: G-code Z{:.3} peck {:.3}mm vs ClearNC Z{:.3} peck {:.3}mm.",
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
                        message: format!("Lathe tap depth mismatch: G-code Z{:.3} vs ClearNC Z{:.3}.", az, ez),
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
                            "Thread pass mismatch: G-code (X{:.3}, Z{:.3}, pitch {:.3}) vs ClearNC (X{:.3}, Z{:.3}, pitch {:.3}).",
                            ad, az, ap, ed, ez, ep
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (LatheReplayEvent::Pause { .. }, LatheReplayEvent::Pause { .. }) => {}
            (
                LatheReplayEvent::Tailstock { engage: ee, line: src_ln },
                LatheReplayEvent::Tailstock { engage: ae, line: gc_ln },
            ) => {
                if ee != ae {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: "Tailstock engage/retract state in G-code does not match ClearNC.".into(),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (
                LatheReplayEvent::ThreadCycle { final_dia: ed, z: ez, pitch: ep, line: src_ln },
                LatheReplayEvent::ThreadCycle { final_dia: ad, z: az, pitch: ap, line: gc_ln },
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
                            "G76 thread cycle mismatch: G-code (X{:.3}, Z{:.3}, F{:.3}) vs ClearNC (X{:.3}, Z{:.3}, F{:.3}).",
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{compile_program_full, validate_source};
    use std::path::PathBuf;

    fn read_lathe_example() -> String {
        let p = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("examples")
            .join("drive_shaft_lathe.cnc");
        std::fs::read_to_string(p).expect("read drive_shaft_lathe.cnc")
    }

    fn compile_lathe_fixture(
        src: &str,
        controller: &str,
    ) -> (ExpandedProgram, MotionPlan, String) {
        let (_, exp) = validate_source(src);
        let exp = exp.expect("valid lathe source");
        let (opt, _) = crate::optimizer::optimize_program(&exp, Some(true));
        let plan = crate::compiler_lathe::compile_lathe(&opt);
        let (nc, _) = crate::post_lathe::post_lathe(&plan, controller, None, 2001)
            .unwrap_or_else(|e| panic!("post_lathe failed on {controller}: {e}"));
        (opt, plan, nc)
    }

    #[test]
    fn wave1_all_lathe_machines_compile_simulate_and_verify_cleanly() {
        let src = read_lathe_example();
        let wave1_lathes = [
            "dmg_mori_nlx2500_700",
            "dn_solutions_puma2600_2",
            "jyoti_dx200",
            "haas_st20",
            "haas_st25",
            "siemens_828d_lathe",
        ];

        for ctrl in wave1_lathes {
            let m = crate::machines::resolve_machine_for_flavor(ctrl, "lathe")
                .unwrap_or_else(|e| panic!("resolve {ctrl} failed: {e}"));
            crate::machines::validate_machine_profile(&m)
                .unwrap_or_else(|errs| panic!("validate {ctrl} failed: {errs:?}"));

            let res = compile_program_full(&src, Some(ctrl), None, None, Some(true), Some("standard"));
            assert!(
                res.ok,
                "Wave 1 lathe '{ctrl}' failed compilation:\n{}",
                res.validation.format_human()
            );
            let sim = res.simulation.as_ref().expect("simulation missing");
            assert_eq!(sim.collision_count, 0, "'{ctrl}' had sim collisions: {:?}", sim.collisions);
            let gcv = res.gcode_verification.as_ref().expect("gcode_verification missing");
            assert!(
                gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0,
                "'{ctrl}' failed gcode verification: {:?}",
                gcv.issues
            );
            assert!(
                gcv.max_deviation_mm <= 0.005,
                "'{ctrl}' exceeded max deviation: {}",
                gcv.max_deviation_mm
            );

            let CompiledGcode::Single(nc) = res.gcode.as_ref().expect("gcode missing") else {
                panic!("expected single lathe gcode");
            };
            match ctrl {
                "haas_st20" | "haas_st25" => {
                    assert!(nc.contains("G21 G18 G40 G80 G99"), "{ctrl} missing Haas safety header");
                    assert!(nc.contains("G74 Z-89. K6. F0.16"), "{ctrl} must emit native Haas 1-line G74 Z.. K<mm> F..");
                    assert!(!nc.contains("G74 R1."), "{ctrl} must NOT emit Fanuc 2-line G74 R1.");
                    assert!(!nc.contains("Q6000"), "{ctrl} must NOT emit Fanuc micron Q on G74");
                    assert!(!nc.contains("G187"), "{ctrl} must NOT emit mill-only G187");
                    assert!(nc.contains("G53 G00 X0.") && nc.contains("G53 G00 Z0."), "{ctrl} must emit G53 safe index");
                }
                "siemens_828d_lathe" => {
                    assert!(nc.starts_with("%_N_DRIVE_SHAFT_OP1_MPF\n"), "Siemens turning must start with %_N_..._MPF");
                    assert!(nc.contains("G18 G40 G90 G71 G95 DIAMON"), "Siemens turning missing header");
                    assert!(nc.contains("T1 D1 ;"), "Siemens turning must emit T.. D1");
                    assert!(nc.contains("G96 S180 M3 LIMS=2500"), "Siemens turning must emit G96 S.. M3 LIMS=..");
                    assert!(nc.contains("CR="), "Siemens turning must emit CR= arcs");
                    assert!(nc.contains("G33 Z-23. K1.5"), "Siemens turning must emit G33 threading");
                    assert!(nc.contains("SUPA G00 X300. Z300. D0"), "Siemens turning must emit SUPA footer");
                    assert!(!nc.contains("G50 "), "Siemens turning must NOT emit G50");
                    assert!(!nc.contains("G99"), "Siemens turning must NOT emit G99");
                    assert!(!nc.contains("T0101"), "Siemens turning must NOT emit 4-digit T0101");
                    assert!(!nc.trim_end().ends_with('%'), "Siemens .mpf must NOT end with %");
                }
                _ => {
                    assert!(nc.contains("G21 G40 G99 G18"), "{ctrl} missing ISO lathe header");
                    assert!(nc.contains("G74 R1."), "{ctrl} missing Fanuc 2-line G74");
                }
            }
        }
    }

    #[test]
    fn haas_ngc_lathe_hpc_m88_m89_interlock_and_defect_injection() {
        let src = read_lathe_example();
        let (opt, plan, nc) = compile_lathe_fixture(&src, "haas_st20");

        // Baseline Haas ST-20 passes cleanly
        let clean = verify_lathe_gcode(
            &opt,
            &plan,
            &CompiledGcode::Single(nc.clone()),
            "haas_st20",
            None,
            SimResolution::Standard,
        );
        assert!(clean.ok, "Clean Haas ST-20 failed: {:?}", clean.issues);

        // Defect 1: G96 without prior G50 S..
        let no_g50 = nc.replace("G50 S2500\n", "");
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(no_g50), "haas_st20", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G50")));

        // Defect 2: G92 executed while G96 is active
        let css_thread = nc.replacen("G97 S900 M03", "G96 S180 M03", 1);
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(css_thread), "haas_st20", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G92")));

        // Defect 3: Mill-only G187 leaked into Haas Lathe
        let leaked_g187 = nc.replacen("G54\n", "G54\nG187 P2\n", 1);
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(leaked_g187), "haas_st20", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G187")));

        // Defect 4: Fanuc 2-line G74 R1. / G74 Z.. Q6000 leaked onto Haas NGC Lathe
        let fanuc_g74 = nc.replacen("G74 Z-89. K6. F0.16", "G74 R1.\nG74 Z-89. Q6000 F0.16", 1);
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(fanuc_g74), "haas_st20", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G74 R..")));
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("micron Q")));

        // Defect 5: Haas G74 centerline peck with nonzero lateral D shift
        let bad_g74_d = nc.replacen("G74 Z-89. K6. F0.16", "G74 Z-89. K6. D1.5 F0.16", 1);
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(bad_g74_d), "haas_st20", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("lateral D")));

        // Defect 6: G42 left active into tool change / M30
        let leaked_g42 = nc.replacen("G01 X-1.", "G42 G01 X-1.", 1);
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(leaked_g42), "haas_st20", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G42")));

        // Defect 7: Cutting feed after M88 without subsequent S.. M03 spindle restart
        let m88_after_spindle = nc.replacen("M08\n", "M88\n", 1);
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(m88_after_spindle), "haas_st20", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("M88")),
            "Expected M88 spindle-interlock error, got: {:?}",
            rep.issues
        );

        // Defect 8: Cutting feed after M89 without subsequent S.. M03 spindle restart
        let m89_mid_cut = nc.replacen("M08\n", "M89\n", 1);
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(m89_mid_cut), "haas_st20", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("M89")),
            "Expected M89 spindle-interlock error, got: {:?}",
            rep.issues
        );

        // Positive HPC test: verify post_lathe emits M88 BEFORE G50/G96 S.. M03 and M89 on off, passing verifier!
        let mut hpc_plan = plan.clone();
        for s in &mut hpc_plan.setups {
            for mv in &mut s.moves {
                if mv.kind == "coolant" && mv.coolant.as_deref() == Some("flood") {
                    mv.coolant = Some("through_spindle".into());
                }
            }
        }
        let (hpc_nc, _) = crate::post_lathe::post_lathe(&hpc_plan, "haas_st20", None, 2002).unwrap();
        assert!(hpc_nc.contains("M88\nG50 S2500\nG96 S180 M03"), "M88 must precede G50/G96 S.. M03:\n{hpc_nc}");
        assert!(hpc_nc.contains("M89\n"), "HPC off must emit M89");
        let hpc_rep = verify_lathe_gcode(
            &opt,
            &hpc_plan,
            &CompiledGcode::Single(hpc_nc),
            "haas_st20",
            None,
            SimResolution::Standard,
        );
        assert!(hpc_rep.ok, "Haas NGC HPC M88/M89 program failed verification: {:?}", hpc_rep.issues);
    }

    #[test]
    fn siemens_turning_dialect_and_defect_injection() {
        let src = read_lathe_example();
        let (opt, plan, nc) = compile_lathe_fixture(&src, "siemens_828d_lathe");

        // Baseline Siemens 828D Turning passes cleanly
        let clean = verify_lathe_gcode(
            &opt,
            &plan,
            &CompiledGcode::Single(nc.clone()),
            "siemens_828d_lathe",
            None,
            SimResolution::Standard,
        );
        assert!(clean.ok, "Clean Siemens turning failed: {:?}", clean.issues);

        // Defect 1: G96 without LIMS=
        let no_lims = nc.replace(" LIMS=2500", "");
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(no_lims), "siemens_828d_lathe", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("LIMS=")));

        // Defect 2a: Fanuc G50 leaked into Siemens lathe
        let leaked_g50 = nc.replacen("G54\n", "G54\nG50 S2500\n", 1);
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(leaked_g50), "siemens_828d_lathe", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G50")));

        // Defect 2b: Fanuc G99 leaked into Siemens lathe
        let leaked_g99 = nc.replacen("G95", "G99", 1);
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(leaked_g99), "siemens_828d_lathe", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G99")));

        // Defect 2c: 4-digit Fanuc T0101 leaked into Siemens lathe
        let leaked_t0101 = nc.replacen("T1 D1", "T0101 D1", 1);
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(leaked_t0101), "siemens_828d_lathe", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("T0101")));

        // Defect 3: G33 executed while G96 active
        let css_g33 = nc.replacen("G97 S900 M3", "G96 S180 M3 LIMS=2500", 1);
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(css_g33), "siemens_828d_lathe", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G33")));

        // Defect 4: T1 without D1 before cutting
        let no_d1 = nc.replacen("T1 D1", "T1", 1);
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(no_d1), "siemens_828d_lathe", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("D1..D9")));

        // Defect 5: Parenthetical (COMMENT) leaked into Siemens lathe
        let paren_comment = nc.replacen("; SETUP 1:", "(SETUP 1: BAD)\n; SETUP 1:", 1);
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(paren_comment), "siemens_828d_lathe", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC01" && i.message.contains("Parenthetical")));

        // Defect 6: Missing DIAMON before cutting
        let no_diamon = nc.replacen(" DIAMON", "", 1);
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(no_diamon), "siemens_828d_lathe", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("DIAMON")));
    }

    #[test]
    fn haas_and_siemens_lathe_rigid_tapping_post_and_defect_injection() {
        let src = read_lathe_example();
        let (opt, base_plan, _) = compile_lathe_fixture(&src, "haas_st20");

        // Insert a synthetic centerline rigid tap op right after the pilot drill to exercise cycle_tap
        let mut tap_plan = base_plan.clone();
        let drill_pos = tap_plan.setups[0]
            .moves
            .iter()
            .position(|m| m.kind == "cycle_peck")
            .expect("cycle_peck present");
        let mut tap_mv = tap_plan.setups[0].moves[drill_pos].clone();
        tap_mv.kind = "cycle_tap".into();
        tap_mv.op_kind = "tap".into();
        tap_mv.feed = Some(1.5);
        tap_mv.meta = json!({ "depth_mm": 18.0, "peck_mm": 0.0, "retract_z_mm": 2.0 });
        tap_plan.setups[0].moves.insert(drill_pos + 1, tap_mv);

        // 1. Haas NGC Lathe: native G84 + G80 (no M29), rejects leaked M29
        let (haas_nc, _) = crate::post_lathe::post_lathe(&tap_plan, "haas_st20", None, 2010).unwrap();
        assert!(haas_nc.contains("G84 Z-18. F1.5\nG80\n"));
        assert!(!haas_nc.contains("M29"));
        let haas_rep = verify_lathe_gcode(
            &opt,
            &tap_plan,
            &CompiledGcode::Single(haas_nc.clone()),
            "haas_st20",
            None,
            SimResolution::Standard,
        );
        assert!(haas_rep.ok, "Haas tap failed: {:?}", haas_rep.issues);

        let haas_m29 = haas_nc.replacen("G84 Z-18. F1.5", "M29 S1100\nG84 Z-18. F1.5", 1);
        let haas_m29_rep = verify_lathe_gcode(
            &opt,
            &tap_plan,
            &CompiledGcode::Single(haas_m29),
            "haas_st20",
            None,
            SimResolution::Standard,
        );
        assert!(!haas_m29_rep.ok);
        assert!(haas_m29_rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("M29")));

        // 2. Siemens 828D Turning: MCALL CYCLE84(...) + G00 X0. + MCALL, rejects missing closing MCALL
        let (siem_nc, _) = crate::post_lathe::post_lathe(&tap_plan, "siemens_828d_lathe", None, 2010).unwrap();
        assert!(siem_nc.contains("MCALL CYCLE84(5., 0., 2., -18., , 0., 3, , 1.5, 0., 1100., 1100.)\nG00 X0.\nMCALL\n"));
        let siem_rep = verify_lathe_gcode(
            &opt,
            &tap_plan,
            &CompiledGcode::Single(siem_nc.clone()),
            "siemens_828d_lathe",
            None,
            SimResolution::Standard,
        );
        assert!(siem_rep.ok, "Siemens tap failed: {:?}", siem_rep.issues);

        let siem_no_mcall = siem_nc.replacen("G00 X0.\nMCALL\n", "G00 X0.\n", 1);
        let siem_no_mcall_rep = verify_lathe_gcode(
            &opt,
            &tap_plan,
            &CompiledGcode::Single(siem_no_mcall),
            "siemens_828d_lathe",
            None,
            SimResolution::Standard,
        );
        assert!(!siem_no_mcall_rep.ok);
        assert!(siem_no_mcall_rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("MCALL")));
    }

    #[test]
    fn wave2_all_three_lathe_machines_compile_simulate_and_verify_cleanly() {
        let src = read_lathe_example();
        let wave2_lathes = [
            "okuma_lb3000_ex2",
            "jyoti_dx200_siemens",
            "dmg_mori_nlx2500_siemens",
        ];

        for ctrl in wave2_lathes {
            let m = crate::machines::resolve_machine_for_flavor(ctrl, "lathe")
                .unwrap_or_else(|e| panic!("resolve {ctrl} failed: {e}"));
            crate::machines::validate_machine_profile(&m)
                .unwrap_or_else(|errs| panic!("validate {ctrl} failed: {errs:?}"));

            let res = compile_program_full(&src, Some(ctrl), None, None, Some(true), Some("standard"));
            assert!(
                res.ok,
                "Wave 2 lathe '{ctrl}' failed compilation:\n{}",
                res.validation.format_human()
            );
            let sim = res.simulation.as_ref().expect("simulation missing");
            assert_eq!(sim.collision_count, 0, "'{ctrl}' had sim collisions: {:?}", sim.collisions);
            let gcv = res.gcode_verification.as_ref().expect("gcode_verification missing");
            assert!(
                gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0,
                "'{ctrl}' failed gcode verification: {:?}",
                gcv.issues
            );
            assert!(
                gcv.max_deviation_mm <= 0.005,
                "'{ctrl}' exceeded max deviation: {}",
                gcv.max_deviation_mm
            );

            let CompiledGcode::Single(nc) = res.gcode.as_ref().expect("gcode missing") else {
                panic!("expected single lathe gcode");
            };
            match ctrl {
                "okuma_lb3000_ex2" => {
                    assert_eq!(m.file_extension(), ".min");
                    assert!(m.options.tsc_on_mcode.is_none(), "Okuma OSP-L must NOT set tsc_on_mcode (no M51)");
                    assert!(nc.starts_with("$DRIVE_SHAFT_OP1.MIN%\n"), "Okuma .min header missing:\n{nc}");
                    assert!(nc.contains("G140\n"), "Okuma must emit G140 main spindle mode");
                    assert!(nc.contains("G18 G40 G90 G95\n"), "Okuma must emit G18 G40 G90 G95");
                    assert!(nc.contains("T010101 (OD_ROUGH)"), "Okuma must emit 6-digit Tttxxoo tool word");
                    assert!(nc.contains("G50 S2500\n"), "Okuma must emit G50 S.. clamp before G96");
                    assert!(nc.contains("G71 X22.16 Z-23. B60. D0.56 U0.05 H1.84 F1.5 M32 M73"), "Okuma must emit native G71 compound threading:\n{nc}");
                    assert!(!nc.contains("M51"), "Okuma OSP-L must NOT emit M51 coolant");
                    assert!(!nc.contains("G76"), "Okuma OSP-L must NOT emit Fanuc G76");
                    assert!(!nc.contains("G99"), "Okuma OSP-L must NOT emit Fanuc G99");
                    assert!(!nc.contains("G54"), "Okuma OSP-L must NOT emit Fanuc G54 WCS");
                    assert!(nc.trim_end().ends_with("M02"), "Okuma OSP-L must end with M02 (no trailing %)");
                }
                "jyoti_dx200_siemens" | "dmg_mori_nlx2500_siemens" => {
                    assert_eq!(m.file_extension(), ".mpf");
                    assert!(nc.starts_with("%_N_DRIVE_SHAFT_OP1_MPF\n"));
                    assert!(nc.contains("G18 G40 G90 G71 G95 DIAMON"));
                    assert!(nc.contains("T1 D1 ;"));
                    assert!(nc.contains("G96 S180 M3 LIMS=2500"));
                    assert!(nc.contains("CR="));
                    assert!(nc.contains("G33 Z-23. K1.5"));
                    assert!(nc.contains("SUPA G00 X300. Z300. D0"));
                }
                _ => unreachable!(),
            }
        }
    }

    #[test]
    fn okuma_ospl_lathe_defect_injection() {
        let src = read_lathe_example();
        let (opt, plan, nc) = compile_lathe_fixture(&src, "okuma_lb3000_ex2");

        // Clean Okuma OSP-L passes
        let clean = verify_lathe_gcode(
            &opt,
            &plan,
            &CompiledGcode::Single(nc.clone()),
            "okuma_lb3000_ex2",
            None,
            SimResolution::Standard,
        );
        assert!(clean.ok, "Clean Okuma LB3000 failed: {:?}", clean.issues);

        // Defect 1: G96 without prior G50 S..
        let no_g50 = nc.replace("G50 S2500\n", "");
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(no_g50), "okuma_lb3000_ex2", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G50")));

        // Defect 2: Okuma G71 compound threading executed in G96 CSS mode
        let css_g71 = nc.replacen("G97 S900 M03", "G96 S180 M03", 1);
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(css_g71), "okuma_lb3000_ex2", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G71")));

        // Defect 3: Fanuc G71 P100 Q200 roughing block leaked onto Okuma OSP-L
        let fanuc_g71 = nc.replacen("G140\n", "G140\nG71 P100 Q200 U0.4 W0.1 F0.25\n", 1);
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(fanuc_g71), "okuma_lb3000_ex2", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("Fanuc G71 P/Q")));

        // Defect 4: Mill TSC M51 leaked onto Okuma OSP-L
        let leaked_m51 = nc.replacen("M08\n", "M51\n", 1);
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(leaked_m51), "okuma_lb3000_ex2", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("M51")));

        // Defect 5: Fanuc G76 leaked onto Okuma OSP-L
        let leaked_g76 = nc.replacen("G71 X22.16", "G76 X22.16", 1);
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(leaked_g76), "okuma_lb3000_ex2", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G76")));

        // Defect 6: Fanuc G99 leaked onto Okuma OSP-L
        let leaked_g99 = nc.replacen("G95", "G99", 1);
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(leaked_g99), "okuma_lb3000_ex2", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G99")));

        // Defect 7: 4-digit Fanuc T0101 leaked onto Okuma OSP-L
        let short_t = nc.replacen("T010101", "T0101", 1);
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(short_t), "okuma_lb3000_ex2", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("6-digit")));

        // Defect 8: G141 spindle switch while G42 TNRC is active
        let g141_tnrc = nc.replacen("G01 X-1.", "G42 G01 X-1.\nG141\nG40", 1);
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(g141_tnrc), "okuma_lb3000_ex2", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G141")));

        // Defect 9: Missing M02 program end (replaced with M30)
        let no_m02 = nc.replace("M02", "M30");
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(no_m02), "okuma_lb3000_ex2", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC01" && i.message.contains("M02")));

        // Defect 10: Missing $...MIN% header
        let no_hdr = nc.replacen("$DRIVE_SHAFT_OP1.MIN%\n", "", 1);
        let rep = verify_lathe_gcode(&opt, &plan, &CompiledGcode::Single(no_hdr), "okuma_lb3000_ex2", None, SimResolution::Standard);
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC01" && i.message.contains(".MIN%")));
    }

    #[test]
    fn syntec_and_fanuc_reject_g50_above_max_rpm_and_unsafe_turret_index() {
        let src = read_lathe_example();
        for ctrl in ["syntec_22ta", "fanuc_lathe"] {
            let (opt, plan, nc) = compile_lathe_fixture(&src, ctrl);
            let clean = verify_lathe_gcode(
                &opt,
                &plan,
                &CompiledGcode::Single(nc.clone()),
                ctrl,
                None,
                SimResolution::Standard,
            );
            assert!(clean.ok, "{ctrl}: clean lathe program failed: {:?}", clean.issues);

            // 1. G50 S9000 exceeds Syntec 22TA (4000 RPM) & Fanuc ISO (4500 RPM) max_spindle_rpm
            let overspeed = nc.replacen("G50 S2500", "G50 S9000", 1);
            let rep = verify_lathe_gcode(
                &opt,
                &plan,
                &CompiledGcode::Single(overspeed),
                ctrl,
                None,
                SimResolution::Standard,
            );
            assert!(!rep.ok, "{ctrl}: expected G50 overspeed failure");
            assert!(
                rep.issues
                    .iter()
                    .any(|i| i.code == "CNC-GC02" && i.message.contains("max_spindle_rpm")),
                "{ctrl}: expected max_spindle_rpm issue, got: {:?}",
                rep.issues
            );

            // 2. Turret index T0202 without retracting out of workpiece envelope -> MUST REJECT
            let unsafe_idx = nc.replacen(
                "M09\nX180. Z50.\nT0202",
                "M09\nG01 X30. Z-20.\nT0202",
                1,
            );
            assert_ne!(unsafe_idx, nc, "{ctrl}: expected retract pattern before T0202");
            let rep = verify_lathe_gcode(
                &opt,
                &plan,
                &CompiledGcode::Single(unsafe_idx),
                ctrl,
                None,
                SimResolution::Standard,
            );
            assert!(!rep.ok, "{ctrl}: expected unsafe turret index failure");
            assert!(
                rep.issues
                    .iter()
                    .any(|i| i.code == "CNC-GC02" && i.message.contains("unsafe workpiece envelope")),
                "{ctrl}: expected unsafe workpiece envelope issue, got: {:?}",
                rep.issues
            );
        }
    }
}
