//! Multi-Tool Intent Material Removal Planner (`tools: [...]` & `tools: auto`).
//!
//! Allows a machinist to specify **WHAT** material should be removed (a `pocket` or
//! `level_rough` boundary + depth + `leave_wall`/`leave_floor`) and hand ClearNC a pool
//! of candidate milling tools (`tools: [face_63, rough_12, finish_6]` or `tools: auto`).
//!
//! Using integer-exact 2D morphological opening (`i_overlay` via `exact_geom2d`) and
//! ClearNC's real material/cutting physics (`turning_geom` + `process_health` +
//! `adaptive_mill`), this module:
//! 1. Validates multi-tool syntax, tool existence, cutter compatibility, `optimize` policy,
//!    and `finish` flag.
//! 2. Checks geometric reachability, Z-reach, center-cutting/open-air entry, vise/clamp
//!    clearance, and exact incremental area `ΔA_i = Area(Reachable(P, R_i) \ ClearedSoFar)`
//!    for every candidate cutter — automatically skipping redundant or ineligible tools with
//!    crisp machinist-readable reasons.
//! 3. Compares **Plan A (Indexable Face Mill on open plateau + HEM Endmill(s) on remainder)**
//!    vs **Plan B (Solid Endmill(s) only)** under the selected policy (`balanced` default |
//!    `fastest` | `tool_life`) including a 15-second tool-change penalty per additional tool.
//! 4. Expands each multi-tool intent op into first-class ClearNC sub-ops (`pocket`,
//!    `rest_pocket`, optional `profile_inside`) BEFORE `auto_params -> validator -> optimizer
//!    -> compile_mill3 -> simulate -> process_health -> post -> gcode_verify`.

use std::collections::{HashMap, HashSet};
use std::f64::consts::PI;

use serde::{Deserialize, Serialize};

use crate::adaptive_mill::{
    compute_rct_factor, parse_open_sides, resolve_open_pocket_edges, resolve_setup_stock_box_2d,
    tool_is_indexable_face_mill, OpenEdges, OpenSidesSpec, StockBox2D, OPEN_FACE_TOL_MM,
};
use crate::diagnostics::{SourceSpan, ValidationReport};
use crate::exact_geom2d::{
    contour_from_mm, diff_shapes, intersect_shapes, pt_to_mm, rect_region, region_area_mm2,
    region_bbox, region_from_contour, simplify_region, swept_capsule_tol, union_contours,
    union_many_shapes, union_shapes, IntPath, IntRegion,
};
use crate::expander::{
    EvalVal, EvaluatedContour, EvaluatedContourItem, ExpandedOp, ExpandedProgram, ExpandedSetup,
    Transform2D,
};
use crate::geom2d::{contour_to_polygon, dedup_ring, parse_eval_vertices, polygon_bounds, tessellate_loop};
use crate::machines::MachineProfile;
use crate::process_health;
use crate::turning_geom;
use crate::units::{Dimension, Quantity};

/// Tool-change time penalty (seconds) applied per extra tool beyond the first tool.
pub const TOOL_CHANGE_PENALTY_S: f64 = 15.0;
/// Minimum wall clearance (mm) maintained by an indexable face mill from closed vertical walls/islands.
const FACE_MILL_WALL_CLEARANCE_MM: f64 = 1.5;
/// Chordal tolerance (mm) for exact morphological erosion/dilation capsules.
const MORPH_CHORD_TOL_MM: f64 = 0.015;
/// Minimum radial cusp thickness (mm) below which geometric remainder is chordal noise, not real stock.
const MIN_REAL_CUSP_MM: f64 = 0.15;

// ============================================================================
// Public JSON Contract Types (Synced 1:1 with Studio UI `multi_tool_plans`)
// ============================================================================

/// Multi-tool optimization policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MultiToolPolicy {
    Balanced,
    Fastest,
    ToolLife,
}

impl MultiToolPolicy {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Balanced => "balanced",
            Self::Fastest => "fastest",
            Self::ToolLife => "tool_life",
        }
    }

    pub fn parse(raw: &str) -> Option<Self> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "balanced" => Some(Self::Balanced),
            "fastest" => Some(Self::Fastest),
            "tool_life" | "tool-life" => Some(Self::ToolLife),
            _ => None,
        }
    }
}

/// One tool dispatched by the multi-tool planner for a target feature.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MultiToolDispatchEntry {
    pub tool: String,
    pub tool_type: String,
    pub dia_mm: f64,
    /// `"bulk_face"` | `"hem_rough"` | `"rest_rough"` | `"finish_wall"`
    pub role: String,
    pub volume_pct: f64,
    pub est_time_s: f64,
    pub reason: String,
}

/// One candidate tool considered by the multi-tool planner and intentionally skipped.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MultiToolSkipEntry {
    pub tool: String,
    pub tool_type: String,
    pub dia_mm: f64,
    pub reason: String,
}

/// Structured decision report for one expanded multi-tool `pocket` / `level_rough` op.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MultiToolPlanSummary {
    pub source_line: usize,
    pub setup_name: String,
    pub step_title: String,
    pub boundary: String,
    pub policy: String,
    pub depth_mm: f64,
    pub total_volume_cm3: f64,
    pub dispatched: Vec<MultiToolDispatchEntry>,
    pub skipped: Vec<MultiToolSkipEntry>,
    pub est_total_time_s: f64,
    pub est_single_tool_time_s: f64,
    pub time_saved_s: f64,
}

// ============================================================================
// Cutter Compatibility Helpers
// ============================================================================

/// Returns `true` when `ttype` is an indexable face/shell/fly cutter supported by multi-tool ops.
pub fn is_compatible_face_cutter_type(ttype: &str) -> bool {
    matches!(
        ttype.trim().to_ascii_lowercase().as_str(),
        "face_mill" | "shell_mill" | "fly_cutter"
    )
}

/// Returns `true` when `ttype` is a solid endmill supported by multi-tool ops.
pub fn is_compatible_endmill_type(ttype: &str) -> bool {
    matches!(
        ttype.trim().to_ascii_lowercase().as_str(),
        "flat_end_mill"
            | "roughing_end_mill"
            | "bull_nose_end_mill"
            | "bullnose_end_mill"
    )
}

/// Returns `true` when `ttype` is any milling cutter compatible with `tools: [...]` / `tools: auto`.
pub fn is_compatible_multi_tool_type(ttype: &str) -> bool {
    is_compatible_face_cutter_type(ttype) || is_compatible_endmill_type(ttype)
}

/// Returns `true` when `ttype` is a solid endmill supported by helical bore / circle_mill ops.
pub fn is_compatible_bore_endmill_type(ttype: &str) -> bool {
    matches!(
        ttype.trim().to_ascii_lowercase().as_str(),
        "flat_end_mill" | "bull_nose_end_mill" | "bullnose_end_mill"
    )
}

/// Returns `true` when `ttype` is a pilot drill (`twist_drill`, `u_drill`, `indexable_drill`).
pub fn is_compatible_pilot_drill_type(ttype: &str) -> bool {
    matches!(
        ttype.trim().to_ascii_lowercase().as_str(),
        "twist_drill" | "u_drill" | "indexable_drill"
    )
}

/// Returns `true` when `ttype` is a spot or center drill (`spot_drill`, `center_drill`).
pub fn is_compatible_spot_drill_type(ttype: &str) -> bool {
    matches!(
        ttype.trim().to_ascii_lowercase().as_str(),
        "spot_drill" | "center_drill"
    )
}

/// Returns `true` when `op` explicitly requests `entry: auto`.
pub fn is_entry_auto(op: &ExpandedOp) -> bool {
    match op.fields.get("entry") {
        Some(EvalVal::Ident(s) | EvalVal::Str(s)) => s.trim().eq_ignore_ascii_case("auto"),
        _ => false,
    }
}

/// Returns `true` when `op` explicitly requests a non-auto entry mode (`ramp`, `helix`, `plunge`).
fn has_explicit_slot_entry_override(op: &ExpandedOp) -> bool {
    match op.fields.get("entry") {
        Some(EvalVal::Ident(s) | EvalVal::Str(s)) => {
            let low = s.trim().to_ascii_lowercase();
            matches!(low.as_str(), "ramp" | "helix" | "plunge")
        }
        Some(EvalVal::Call { name, .. }) => {
            let low = name.trim().to_ascii_lowercase();
            matches!(low.as_str(), "ramp" | "helix" | "plunge")
        }
        _ => false,
    }
}

/// Returns `true` when `op` is a multi-tool intent op (`pocket`, `level_rough`, `profile_outside`,
/// `bore`, `circle_mill`, `slot` with `tools: ...`, or `slot` with `entry: auto`).
pub fn is_multi_tool_op(op: &ExpandedOp) -> bool {
    if matches!(
        op.kind.as_str(),
        "pocket" | "level_rough" | "profile_outside" | "bore" | "circle_mill" | "slot"
    ) && op.fields.contains_key("tools")
    {
        return true;
    }
    op.kind == "slot" && is_entry_auto(op)
}

// ============================================================================
// Main Planner Entry Point
// ============================================================================

/// Validate and expand all multi-tool `pocket` / `level_rough` ops in `prog` into concrete
/// single-tool ClearNC operations, returning structured decision summaries for Studio/API output.
pub fn plan_multi_tool_ops(
    prog: &mut ExpandedProgram,
    machine: Option<&MachineProfile>,
    report: &mut ValidationReport,
) -> Vec<MultiToolPlanSummary> {
    let has_any = prog.setups.iter().any(|su| {
        su.steps
            .iter()
            .any(|st| st.ops.iter().any(is_multi_tool_op))
    });
    if !has_any {
        return Vec::new();
    }

    let mut summaries: Vec<MultiToolPlanSummary> = Vec::new();
    let mut synthetic_contours: Vec<(String, EvaluatedContour)> = Vec::new();
    let mut seq_counter: usize = 0;

    // Immutable snapshot for read-only stock/contour/setup queries while mutating ops.
    let prog_snap = prog.clone();
    let setup_count = prog.setups.len();

    for setup_idx in 0..setup_count {
        let setup_snap = &prog_snap.setups[setup_idx];
        let step_count = prog.setups[setup_idx].steps.len();
        let mut prior_holes: Vec<PriorHoleRecord> = Vec::new();

        for step_idx in 0..step_count {
            let orig_ops = std::mem::take(&mut prog.setups[setup_idx].steps[step_idx].ops);
            let mut new_ops: Vec<ExpandedOp> = Vec::with_capacity(orig_ops.len());

            let mut idx_in_step = 0usize;
            while idx_in_step < orig_ops.len() {
                let op = &orig_ops[idx_in_step];
                if !is_multi_tool_op(op) {
                    record_prior_holes(&prog_snap, op, &mut prior_holes);
                    new_ops.push(op.clone());
                    idx_in_step += 1;
                    continue;
                }

                // ClearNC #83: Automatic drill-then-enlarge for `bore` / `circle_mill`
                if matches!(op.kind.as_str(), "bore" | "circle_mill") {
                    seq_counter += 1;
                    match plan_multi_tool_bore(
                        &prog_snap,
                        setup_snap,
                        op,
                        machine,
                        &prior_holes,
                        report,
                    ) {
                        Some((expanded_sub_ops, summary)) => {
                            for sop in &expanded_sub_ops {
                                record_prior_holes(&prog_snap, sop, &mut prior_holes);
                            }
                            new_ops.extend(expanded_sub_ops);
                            summaries.push(summary);
                        }
                        None => {
                            let mut failed_op = op.clone();
                            failed_op
                                .fields
                                .insert("_mt_invalid".into(), EvalVal::Bool(true));
                            new_ops.push(failed_op);
                        }
                    }
                    idx_in_step += 1;
                    continue;
                }

                // ClearNC #84: Automatic open-air entry pilot drills for narrow closed `slot`
                if op.kind == "slot" {
                    seq_counter += 1;
                    match plan_slot_entry_or_multi_tool(
                        &prog_snap,
                        setup_snap,
                        op,
                        machine,
                        &prior_holes,
                        report,
                    ) {
                        Some((expanded_sub_ops, summary_opt)) => {
                            for sop in &expanded_sub_ops {
                                record_prior_holes(&prog_snap, sop, &mut prior_holes);
                            }
                            new_ops.extend(expanded_sub_ops);
                            if let Some(summary) = summary_opt {
                                summaries.push(summary);
                            }
                        }
                        None => {
                            let mut failed_op = op.clone();
                            failed_op
                                .fields
                                .insert("_mt_invalid".into(), EvalVal::Bool(true));
                            new_ops.push(failed_op);
                        }
                    }
                    idx_in_step += 1;
                    continue;
                }

                // Coalesce multi-contour `profile_outside` ops sharing the same `_mc_group_id`
                // (>= 2 sibling bosses, sides: all) so bulk stock roughing & rest clearing treat
                // ALL sibling bosses together as protected keep-out islands!
                let mc_group_id = if op.kind == "profile_outside"
                    && crate::adaptive_mill::parse_profile_outside_sides_mask(op).0
                {
                    op.fields
                        .get("_mc_group_id")
                        .and_then(EvalVal::as_str)
                        .map(str::to_string)
                } else {
                    None
                };

                if let Some(ref gid) = mc_group_id {
                    let mut end_idx = idx_in_step + 1;
                    while end_idx < orig_ops.len() {
                        let cand = &orig_ops[end_idx];
                        if cand.kind == "profile_outside"
                            && is_multi_tool_op(cand)
                            && cand.fields.get("_mc_group_id").and_then(EvalVal::as_str)
                                == Some(gid.as_str())
                        {
                            end_idx += 1;
                        } else {
                            break;
                        }
                    }
                    if end_idx - idx_in_step >= 2 {
                        let group_slice = &orig_ops[idx_in_step..end_idx];
                        seq_counter += 1;
                        match plan_multi_boss_profile_outside_group(
                            &prog_snap,
                            setup_snap,
                            group_slice,
                            machine,
                            seq_counter,
                            &mut synthetic_contours,
                            report,
                        ) {
                            Some((expanded_sub_ops, summary)) => {
                                new_ops.extend(expanded_sub_ops);
                                summaries.push(summary);
                            }
                            None => {
                                for gop in group_slice {
                                    let mut failed_op = gop.clone();
                                    failed_op
                                        .fields
                                        .insert("_mt_invalid".into(), EvalVal::Bool(true));
                                    new_ops.push(failed_op);
                                }
                            }
                        }
                        idx_in_step = end_idx;
                        continue;
                    }
                }

                seq_counter += 1;
                match plan_single_multi_tool_op(
                    &prog_snap,
                    setup_snap,
                    op,
                    machine,
                    seq_counter,
                    &mut synthetic_contours,
                    report,
                ) {
                    Some((expanded_sub_ops, summary)) => {
                        new_ops.extend(expanded_sub_ops);
                        summaries.push(summary);
                    }
                    None => {
                        // Validation or eligibility error was already emitted to `report`.
                        // Keep the original op (tagged `_mt_invalid`) so validator skips spurious
                        // cascading `unknown_tool ""` diagnostics.
                        let mut failed_op = op.clone();
                        failed_op
                            .fields
                            .insert("_mt_invalid".into(), EvalVal::Bool(true));
                        new_ops.push(failed_op);
                    }
                }
                idx_in_step += 1;
            }

            // Re-index op_index deterministically within the step.
            for (idx, op) in new_ops.iter_mut().enumerate() {
                op.op_index = idx;
            }
            prog.setups[setup_idx].steps[step_idx].ops = new_ops;
        }
    }

    for (name, cont) in synthetic_contours {
        prog.contours.insert(name, cont);
    }

    summaries
}

// ============================================================================
// Single Multi-Tool Op Planning
// ============================================================================

#[derive(Debug, Clone)]
struct CandidateTool {
    name: String,
    tool_type: String,
    dia_mm: f64,
    radius_mm: f64,
    flutes: f64,
    flute_len_mm: f64,
    reach_mm: f64,
    holder_dia_mm: f64,
    center_cutting: bool,
    is_face_mill: bool,
    decl_order: usize,
    raw: HashMap<String, EvalVal>,
}

#[derive(Debug, Clone)]
struct EndmillChainStep {
    tool_idx: usize,
    role: &'static str,
    delta_area_mm2: f64,
    est_time_s: f64,
    reason: String,
}

#[derive(Debug, Clone)]
struct CandidatePlan {
    face_step: Option<(usize, f64, f64, IntRegion)>, // (tool_idx, face_area_mm2, face_time_s, reachable)
    endmill_steps: Vec<EndmillChainStep>,
    skipped_endmills: Vec<(usize, String)>,
    total_time_s: f64,
}

#[allow(clippy::too_many_arguments)]
fn plan_single_multi_tool_op(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    op: &ExpandedOp,
    machine: Option<&MachineProfile>,
    seq_id: usize,
    synthetic_contours: &mut Vec<(String, EvaluatedContour)>,
    report: &mut ValidationReport,
) -> Option<(Vec<ExpandedOp>, MultiToolPlanSummary)> {
    let s_title = setup.title.as_str();
    let st_title = op.step_title.as_str();
    let mut had_error = false;

    // 1. Ambiguous `tool` + `tools` check
    if op.fields.contains_key("tool") {
        report.add_error(
            "CNC-M15",
            "multi_tool_ambiguous_tool_field",
            format!(
                "Operation '{}' specifies both 'tool' and 'tools' — use either a single 'tool' or a multi-tool 'tools' pool, not both.",
                op.kind
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Remove 'tool:' when using multi-tool 'tools: [...]' or 'tools: auto'."),
        );
        had_error = true;
    }

    // 2. Validate `optimize` enum
    let policy = match op.fields.get("optimize") {
        None => MultiToolPolicy::Balanced,
        Some(v) => match v.as_str().and_then(MultiToolPolicy::parse) {
            Some(p) => p,
            None => {
                report.add_error(
                    "CNC-VAL",
                    "invalid_multi_tool_optimize",
                    format!(
                        "Operation '{}' field 'optimize' must be one of: balanced, fastest, tool_life.",
                        op.kind
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Use `optimize: balanced` (default), `optimize: fastest`, or `optimize: tool_life`."),
                );
                had_error = true;
                MultiToolPolicy::Balanced
            }
        },
    };

    // 3. Validate `finish` bool
    let want_finish = match op.fields.get("finish") {
        None => false,
        Some(EvalVal::Bool(b)) => *b,
        Some(_) => {
            report.add_error(
                "CNC-VAL",
                "invalid_multi_tool_finish",
                format!("Operation '{}' field 'finish' must be a boolean (true or false).", op.kind),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Use `finish: true` or `finish: false`."),
            );
            had_error = true;
            false
        }
    };

    // 4. Parse & validate `tools` pool (`auto` or `[t1, t2, ...]`)
    let mut candidate_names: Vec<String> = Vec::new();
    match op.fields.get("tools") {
        Some(v) if v.as_str().is_some_and(|s| s.eq_ignore_ascii_case("auto")) => {
            for tname in &prog.tools_declared {
                if let Some(tmap) = prog.tools.get(tname) {
                    let ttype = tmap.get("type").and_then(EvalVal::as_str).unwrap_or("");
                    if is_compatible_multi_tool_type(ttype) {
                        candidate_names.push(tname.clone());
                    }
                }
            }
            if candidate_names.is_empty() {
                report.add_error(
                    "CNC-M15",
                    "multi_tool_no_compatible_tools",
                    format!(
                        "Operation '{}' uses 'tools: auto', but no compatible milling cutters (face_mill, shell_mill, fly_cutter, flat_end_mill, roughing_end_mill, bull_nose_end_mill) are declared in 'tools'.",
                        op.kind
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Declare at least one compatible milling cutter in the `tools { ... }` block."),
                );
                had_error = true;
            }
        }
        Some(EvalVal::List(items)) => {
            if items.is_empty() {
                report.add_error(
                    "CNC-M15",
                    "multi_tool_empty_pool",
                    format!("Operation '{}' field 'tools' cannot be an empty list.", op.kind),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Provide at least one milling tool name (e.g. `tools: [rough_12, finish_6]`) or `tools: auto`."),
                );
                had_error = true;
            }
            let mut seen: HashSet<String> = HashSet::new();
            for item in items {
                let Some(tname) = item.as_str() else {
                    report.add_error(
                        "CNC-M15",
                        "multi_tool_invalid_entry",
                        format!("Operation '{}' field 'tools' entries must be tool identifiers.", op.kind),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                    had_error = true;
                    continue;
                };
                if !seen.insert(tname.to_string()) {
                    continue;
                }
                let Some(tmap) = prog.tools.get(tname) else {
                    report.add_error(
                        "CNC-U10",
                        "unknown_tool",
                        format!("Tool '{tname}' referenced in '{}' tools list is not declared in 'tools'.", op.kind),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                    had_error = true;
                    continue;
                };
                let ttype = tmap.get("type").and_then(EvalVal::as_str).unwrap_or("");
                if !is_compatible_multi_tool_type(ttype) {
                    report.add_error(
                        "CNC-M15",
                        "multi_tool_incompatible_cutter",
                        format!(
                            "Tool '{tname}' (type '{ttype}') is not a compatible milling cutter for multi-tool '{}' (allowed: face_mill, shell_mill, fly_cutter, flat_end_mill, roughing_end_mill, bull_nose_end_mill).",
                            op.kind
                        ),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some("Remove drills, taps, probes, and turning inserts from `tools: [...]`."),
                    );
                    had_error = true;
                    continue;
                }
                candidate_names.push(tname.to_string());
            }
        }
        _ => {
            report.add_error(
                "CNC-M15",
                "multi_tool_invalid_tools_field",
                format!(
                    "Operation '{}' field 'tools' must be a list of tool names (`[face_63, rough_12, finish_6]`) or `auto`.",
                    op.kind
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                None,
            );
            had_error = true;
        }
    }

    if had_error {
        return None;
    }

    // 5. Resolve boundary contour & stock box
    let stock_box = resolve_setup_stock_box_2d(prog, setup, None);
    let raw_boundary_name = op
        .fields
        .get("boundary")
        .or_else(|| op.fields.get("contour"))
        .and_then(EvalVal::as_str)
        .map(str::to_string);

    let (boundary_name, boundary_cont, boundary_is_synthetic_stock) = match raw_boundary_name {
        Some(ref bname) => match prog.contours.get(bname) {
            Some(c) => (bname.clone(), c.clone(), false),
            None => {
                report.add_error(
                    "CNC-U11",
                    "unknown_contour",
                    format!("Contour '{bname}' referenced by '{}' is not declared.", op.kind),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    None,
                );
                return None;
            }
        },
        None if op.kind == "level_rough" => {
            let Some(sb) = stock_box else {
                report.add_error(
                    "CNC-M15",
                    "multi_tool_missing_boundary",
                    "Multi-tool 'level_rough' requires a 'boundary' contour or rectangular stock.",
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    None,
                );
                return None;
            };
            let cname = format!("__mt_stock_L{}_{}", op.span.line, seq_id);
            let cont = rect_evaluated_contour(&cname, sb.x_min, sb.y_min, sb.x_max, sb.y_max, op.span);
            synthetic_contours.push((cname.clone(), cont.clone()));
            (cname, cont, true)
        }
        None => {
            let field_name = if op.kind == "profile_outside" {
                "contour"
            } else {
                "boundary"
            };
            report.add_error(
                "CNC-M15",
                "multi_tool_missing_boundary",
                format!("Operation '{}' with 'tools' requires a '{field_name}' contour.", op.kind),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                None,
            );
            return None;
        }
    };

    // 6. Resolve Z bounds and allowances
    let z_top = q_mm(op.fields.get("z_top")).unwrap_or(0.0);
    let z_bottom = q_mm(op.fields.get("z_bottom"))
        .or_else(|| q_mm(op.fields.get("depth")).map(|d| z_top - d.abs()))
        .unwrap_or(-10.0);
    let user_leave_stock = q_mm(op.fields.get("leave_stock")).unwrap_or(0.0).max(0.0);
    let user_leave_wall = q_mm(op.fields.get("leave_wall"))
        .unwrap_or(user_leave_stock)
        .max(0.0);
    let user_leave_floor = q_mm(op.fields.get("leave_floor"))
        .unwrap_or(user_leave_stock)
        .max(0.0);

    // When `finish: true`, ensure roughing leaves a safe 0.25mm radial wall allowance if user left 0mm.
    let rough_leave_wall = if want_finish && user_leave_wall < 0.05 {
        0.25
    } else {
        user_leave_wall
    };
    let finish_leave_floor = user_leave_floor;
    let target_bot = z_bottom + user_leave_floor;
    let cut_depth_mm = (z_top - target_bot).abs().max(0.1);
    let full_depth_mm = (z_top - z_bottom).abs().max(cut_depth_mm);

    // 7. Build CandidateTool metadata
    let decl_order_map: HashMap<&str, usize> = prog
        .tools_declared
        .iter()
        .enumerate()
        .map(|(i, n)| (n.as_str(), i))
        .collect();

    let mut candidates: Vec<CandidateTool> = Vec::with_capacity(candidate_names.len());
    for name in &candidate_names {
        let tmap = &prog.tools[name];
        let tool_type = tmap
            .get("type")
            .and_then(EvalVal::as_str)
            .unwrap_or("flat_end_mill")
            .to_string();
        let dia_mm = q_mm(tmap.get("dia")).unwrap_or(10.0).max(0.5);
        let is_fm = is_compatible_face_cutter_type(&tool_type) || tool_is_indexable_face_mill(tmap);
        let flutes = q_count(tmap.get("flutes"))
            .unwrap_or_else(|| if is_fm { 5.0 } else { 4.0 })
            .max(1.0);
        let flute_len_mm = q_mm(tmap.get("flute_len"))
            .unwrap_or_else(|| if is_fm { 6.0 } else { dia_mm * 2.5 });
        let reach_mm = q_mm(tmap.get("reach"))
            .or_else(|| q_mm(tmap.get("max_reach")))
            .unwrap_or_else(|| if is_fm { 45.0 } else { flute_len_mm * 1.15 });
        let holder_dia_mm = q_mm(tmap.get("holder_dia")).unwrap_or(dia_mm);
        let center_cutting = tmap
            .get("center_cutting")
            .and_then(EvalVal::as_bool)
            .unwrap_or(!is_fm);

        candidates.push(CandidateTool {
            name: name.clone(),
            tool_type,
            dia_mm,
            radius_mm: dia_mm * 0.5,
            flutes,
            flute_len_mm,
            reach_mm,
            holder_dia_mm,
            center_cutting,
            is_face_mill: is_fm,
            decl_order: *decl_order_map.get(name.as_str()).unwrap_or(&999),
            raw: tmap.clone(),
        });
    }

    if op.kind == "profile_outside" {
        return plan_multi_tool_profile_outside(
            prog,
            setup,
            op,
            machine,
            policy,
            want_finish,
            stock_box,
            boundary_name,
            &boundary_cont,
            z_top,
            z_bottom,
            rough_leave_wall,
            user_leave_floor,
            finish_leave_floor,
            cut_depth_mm,
            full_depth_mm,
            &candidates,
            report,
        );
    }

    // 8. Build exact 2D target polygon P = (boundary \ islands) ∩ stock_box
    let island_contours: Vec<&EvaluatedContour> = match op.fields.get("islands") {
        Some(EvalVal::List(list)) => list
            .iter()
            .filter_map(EvalVal::as_str)
            .filter_map(|n| prog.contours.get(n))
            .collect(),
        _ => Vec::new(),
    };
    let boundary_world_pts = high_res_contour_world_pts(&boundary_cont, &op.transform)?;
    let boundary_region = region_from_contour(contour_from_mm(&boundary_world_pts));
    if boundary_region.is_empty() {
        report.add_error(
            "CNC-M15",
            "multi_tool_empty_boundary",
            format!("Boundary contour '{}' has zero area.", boundary_name),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            None,
        );
        return None;
    }

    let mut islands_region: IntRegion = Vec::new();
    for ic in &island_contours {
        if let Some(ipts) = high_res_contour_world_pts(ic, &op.transform) {
            let ireg = region_from_contour(contour_from_mm(&ipts));
            if !ireg.is_empty() {
                islands_region = union_shapes(&islands_region, &ireg);
            }
        }
    }

    let mut target_p = if islands_region.is_empty() {
        boundary_region.clone()
    } else {
        diff_shapes(&boundary_region, &islands_region)
    };
    if let Some(sb) = stock_box {
        let stock_reg = rect_region(sb.x_min, sb.y_min, sb.x_max, sb.y_max);
        let clipped = intersect_shapes(&target_p, &stock_reg);
        if region_area_mm2(&clipped) > 1.0 {
            target_p = clipped;
        }
    }
    let total_area_mm2 = region_area_mm2(&target_p);
    if total_area_mm2 < 1.0 {
        report.add_error(
            "CNC-M15",
            "multi_tool_empty_target",
            format!("Target pocket '{}' has negligible uncut area ({total_area_mm2:.2} mm²).", boundary_name),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            None,
        );
        return None;
    }

    let total_volume_cm3 = (total_area_mm2 * full_depth_mm) / 1000.0;

    // Resolve vise jaw_top_z to filter out jaw-blocked open sides (exact match with adaptive_mill)
    let jaw_top_z = q_mm(setup.workholding.get("jaw_top_z"));
    let filter_open_for_jaw = |mut oe: OpenEdges| -> OpenEdges {
        if let Some(jtz) = jaw_top_z {
            if target_bot <= jtz + 0.5 {
                oe.pos_y = false;
                oe.neg_y = false;
            }
        }
        oe
    };

    // Detect general open edges (using smallest tool diameter for geometric open-pocket detection)
    let min_cand_dia = candidates
        .iter()
        .map(|c| c.dia_mm)
        .fold(f64::INFINITY, f64::min)
        .max(1.0);
    let general_open = if boundary_is_synthetic_stock {
        filter_open_for_jaw(OpenEdges {
            neg_x: true,
            pos_x: true,
            neg_y: true,
            pos_y: true,
        })
    } else {
        stock_box
            .map(|sb| {
                filter_open_for_jaw(resolve_open_pocket_edges(
                    op,
                    &boundary_cont,
                    &op.transform,
                    sb,
                    min_cand_dia,
                    rough_leave_wall,
                ))
            })
            .unwrap_or_default()
    };

    // Build roughable target region (P minus `rough_leave_wall` on closed walls/islands)
    let max_cand_r = candidates
        .iter()
        .map(|c| c.radius_mm)
        .fold(10.0_f64, f64::max);
    let general_ext = build_open_extended_region(
        &boundary_world_pts,
        &boundary_region,
        &islands_region,
        stock_box,
        general_open,
        (max_cand_r * 2.5 + 25.0).max(50.0),
    );
    let rough_target_p = if rough_leave_wall > 1e-4 {
        intersect_shapes(&erode_region(&general_ext, rough_leave_wall), &target_p)
    } else {
        target_p.clone()
    };
    let rough_target_area_mm2 = region_area_mm2(&rough_target_p).max(1.0);

    // 9. Classify candidate tools & evaluate per-tool geometric eligibility
    let mut skipped: Vec<MultiToolSkipEntry> = Vec::new();
    let mut eligible_face_mills: Vec<(usize, IntRegion, f64, OpenEdges, f64)> = Vec::new(); // (idx, reachable, area, open_edges, wall_clear)
    let mut eligible_endmills: Vec<(usize, IntRegion, f64)> = Vec::new(); // (idx, reachable, area)
    let mut finish_eligible_endmills: Vec<usize> = Vec::new();

    let explicit_plunge = matches!(
        op.fields.get("entry").and_then(EvalVal::as_str),
        Some(s) if s.eq_ignore_ascii_case("plunge")
    );

    for (idx, cand) in candidates.iter().enumerate() {
        // Check Z-reach
        if cand.reach_mm + 1e-4 < cut_depth_mm {
            skipped.push(MultiToolSkipEntry {
                tool: cand.name.clone(),
                tool_type: cand.tool_type.clone(),
                dia_mm: r2(cand.dia_mm),
                reason: format!(
                    "reach {:.1}mm < cut depth {:.1}mm",
                    cand.reach_mm, cut_depth_mm
                ),
            });
            continue;
        }

        if cand.is_face_mill {
            // Indexable face mill: MUST have open-air horizontal entry!
            let fm_open = if boundary_is_synthetic_stock {
                general_open
            } else {
                stock_box
                    .map(|sb| {
                        filter_open_for_jaw(resolve_open_pocket_edges(
                            op,
                            &boundary_cont,
                            &op.transform,
                            sb,
                            cand.dia_mm,
                            rough_leave_wall + FACE_MILL_WALL_CLEARANCE_MM,
                        ))
                    })
                    .unwrap_or_default()
            };

            if !fm_open.any() {
                let reason = if !general_open.any() {
                    "Enclosed pocket has no open-air entry for non-center-cutting face mill".to_string()
                } else {
                    format!(
                        "Ø{:.0}mm face mill cannot horizontally enter narrow open pocket",
                        cand.dia_mm
                    )
                };
                skipped.push(MultiToolSkipEntry {
                    tool: cand.name.clone(),
                    tool_type: cand.tool_type.clone(),
                    dia_mm: r2(cand.dia_mm),
                    reason,
                });
                continue;
            }

            // Extra wall clearance if holder/arbor diameter exceeds cutter diameter below flute_len
            let holder_extra = if cut_depth_mm > cand.flute_len_mm + 0.5
                && cand.holder_dia_mm > cand.dia_mm + 0.5
            {
                (cand.holder_dia_mm - cand.dia_mm) * 0.5 + 1.0
            } else {
                0.0
            };
            let wall_clear = FACE_MILL_WALL_CLEARANCE_MM + holder_extra;
            let fm_ext = build_open_extended_region(
                &boundary_world_pts,
                &boundary_region,
                &islands_region,
                stock_box,
                fm_open,
                (cand.radius_mm * 2.5 + 25.0).max(50.0),
            );
            let reachable = compute_reachable_region(
                &rough_target_p,
                &fm_ext,
                cand.radius_mm,
                rough_leave_wall + wall_clear,
            );
            let reach_area = region_area_mm2(&reachable);
            if reach_area < 1.0 {
                skipped.push(MultiToolSkipEntry {
                    tool: cand.name.clone(),
                    tool_type: cand.tool_type.clone(),
                    dia_mm: r2(cand.dia_mm),
                    reason: format!(
                        "Ø{:.0}mm face mill does not fit safely clear of pocket walls",
                        cand.dia_mm
                    ),
                });
                continue;
            }
            eligible_face_mills.push((idx, reachable, reach_area, fm_open, wall_clear));
        } else {
            // Solid endmill
            if !general_open.any() && !cand.center_cutting && explicit_plunge {
                skipped.push(MultiToolSkipEntry {
                    tool: cand.name.clone(),
                    tool_type: cand.tool_type.clone(),
                    dia_mm: r2(cand.dia_mm),
                    reason: "Non-center-cutting endmill cannot plunge vertically into enclosed pocket"
                        .to_string(),
                });
                continue;
            }

            let em_open = if boundary_is_synthetic_stock {
                general_open
            } else {
                stock_box
                    .map(|sb| {
                        filter_open_for_jaw(resolve_open_pocket_edges(
                            op,
                            &boundary_cont,
                            &op.transform,
                            sb,
                            cand.dia_mm,
                            rough_leave_wall,
                        ))
                    })
                    .unwrap_or_default()
            };
            let em_ext = build_open_extended_region(
                &boundary_world_pts,
                &boundary_region,
                &islands_region,
                stock_box,
                em_open,
                (cand.radius_mm * 2.5 + 25.0).max(40.0),
            );
            let reachable = compute_reachable_region(
                &rough_target_p,
                &em_ext,
                cand.radius_mm,
                rough_leave_wall,
            );
            let reach_area = region_area_mm2(&reachable);
            if reach_area < 1.0 {
                skipped.push(MultiToolSkipEntry {
                    tool: cand.name.clone(),
                    tool_type: cand.tool_type.clone(),
                    dia_mm: r2(cand.dia_mm),
                    reason: format!(
                        "Ø{:.1}mm cutter does not fit inside pocket geometry",
                        cand.dia_mm
                    ),
                });
                continue;
            }
            eligible_endmills.push((idx, reachable, reach_area));
            if cand.reach_mm + 1e-4 >= full_depth_mm {
                finish_eligible_endmills.push(idx);
            }
        }
    }

    if eligible_face_mills.is_empty() && eligible_endmills.is_empty() {
        let reasons: Vec<String> = skipped
            .iter()
            .map(|s| format!("{}: {}", s.tool, s.reason))
            .collect();
        report.add_error(
            "CNC-M15",
            "multi_tool_no_eligible_tools",
            format!(
                "No candidate tool in '{}' is eligible for boundary '{}' (depth {:.1}mm): {}.",
                op.kind,
                boundary_name,
                cut_depth_mm,
                reasons.join("; ")
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Add a milling cutter with sufficient reach and diameter to fit this feature."),
        );
        return None;
    }

    // Sort eligible endmills largest diameter -> smallest diameter.
    // Tie-break at equal diameter: prefer roughing_end_mill first, then declaration order.
    eligible_endmills.sort_by(|a, b| {
        let ca = &candidates[a.0];
        let cb = &candidates[b.0];
        cb.dia_mm
            .total_cmp(&ca.dia_mm)
            .then_with(|| {
                let a_rough = ca.tool_type == "roughing_end_mill";
                let b_rough = cb.tool_type == "roughing_end_mill";
                b_rough.cmp(&a_rough)
            })
            .then_with(|| ca.decl_order.cmp(&cb.decl_order))
    });

    // 10. Build Plan B (Solid Endmills only)
    let phys_ctx = PhysicsContext::new(prog, setup, op, machine);
    let plan_b = if !eligible_endmills.is_empty() {
        Some(build_endmill_plan(
            &candidates,
            &eligible_endmills,
            None,
            rough_target_area_mm2,
            cut_depth_mm,
            general_open.any(),
            &phys_ctx,
        ))
    } else {
        None
    };

    // 11. Build best Plan A (Indexable Face Mill on open plateau + HEM Endmill(s) on remainder)
    let mut best_plan_a: Option<(CandidatePlan, usize, f64, OpenEdges, f64)> = None;
    let mut face_mill_eval_info: Vec<(usize, f64, f64, f64)> = Vec::new(); // (idx, area, area_pct, plan_a_time)

    for (fm_idx, fm_reach, fm_area, fm_open, wall_clear) in &eligible_face_mills {
        let fm_cand = &candidates[*fm_idx];
        let fm_time = estimate_cut_time_s(
            fm_cand,
            *fm_area,
            cut_depth_mm,
            true,
            false,
            &phys_ctx,
        );
        let plan_a = build_endmill_plan(
            &candidates,
            &eligible_endmills,
            Some((*fm_idx, *fm_area, fm_time, fm_reach.clone())),
            rough_target_area_mm2,
            cut_depth_mm,
            general_open.any(),
            &phys_ctx,
        );
        let area_pct = (*fm_area / rough_target_area_mm2 * 100.0).clamp(0.0, 100.0);
        face_mill_eval_info.push((*fm_idx, *fm_area, area_pct, plan_a.total_time_s));

        let is_better = match &best_plan_a {
            None => true,
            Some((prev_plan, _, prev_area, _, _)) => match policy {
                MultiToolPolicy::ToolLife => *fm_area > *prev_area + 1e-3,
                MultiToolPolicy::Fastest | MultiToolPolicy::Balanced => {
                    plan_a.total_time_s < prev_plan.total_time_s - 1e-3
                }
            },
        };
        if is_better {
            best_plan_a = Some((plan_a, *fm_idx, *fm_area, *fm_open, *wall_clear));
        }
    }

    // 12. Policy Selection: Plan A vs Plan B (`balanced` | `fastest` | `tool_life`)
    let (chosen_plan, chosen_fm_meta) = match (best_plan_a, plan_b) {
        (Some((pa, fm_idx, fm_area, fm_open, wall_clear)), Some(pb)) => {
            let fm_area_pct = (fm_area / rough_target_area_mm2 * 100.0).clamp(0.0, 100.0);
            let pick_a = match policy {
                MultiToolPolicy::Balanced => {
                    fm_area_pct >= 25.0
                        && fm_area >= 600.0
                        && pa.total_time_s <= pb.total_time_s * 1.15
                }
                MultiToolPolicy::Fastest => pa.total_time_s < pb.total_time_s,
                MultiToolPolicy::ToolLife => fm_area_pct >= 15.0 && fm_area >= 400.0,
            };

            if pick_a {
                // Any OTHER eligible face mills not chosen get recorded as skipped
                for &(other_idx, _, _, _) in &face_mill_eval_info {
                    if other_idx != fm_idx {
                        let oc = &candidates[other_idx];
                        skipped.push(MultiToolSkipEntry {
                            tool: oc.name.clone(),
                            tool_type: oc.tool_type.clone(),
                            dia_mm: r2(oc.dia_mm),
                            reason: format!(
                                "Face mill '{}' already clears the open plateau more efficiently",
                                candidates[fm_idx].name
                            ),
                        });
                    }
                }
                (pa, Some((fm_idx, fm_open, wall_clear)))
            } else {
                // Record exact quantitative skip reason for each eligible face mill
                let primary_em_name = pb
                    .endmill_steps
                    .first()
                    .map(|s| candidates[s.tool_idx].name.as_str())
                    .unwrap_or("endmill");
                for &(other_idx, area, area_pct, pa_time) in &face_mill_eval_info {
                    let fc = &candidates[other_idx];
                    let reason = match policy {
                        MultiToolPolicy::Fastest => format!(
                            "Faster without face mill ({:.0}s vs {:.0}s with tool change) — '{}' clears full volume in fewer tools",
                            pb.total_time_s, pa_time, primary_em_name
                        ),
                        MultiToolPolicy::ToolLife => format!(
                            "Open zone too small ({:.0}% / {:.0} mm² < 15% & 400 mm² threshold) — '{}' clears full volume",
                            area_pct, area, primary_em_name
                        ),
                        MultiToolPolicy::Balanced => {
                            if area_pct < 25.0 || area < 600.0 {
                                format!(
                                    "Narrow open zone ({:.0}% area) — '{}' HEM clears full volume faster in fewer tools",
                                    area_pct, primary_em_name
                                )
                            } else {
                                format!(
                                    "Slower with tool change ({:.0}s vs {:.0}s, >15% overhead) — '{}' HEM clears full volume faster",
                                    pa_time, pb.total_time_s, primary_em_name
                                )
                            }
                        }
                    };
                    skipped.push(MultiToolSkipEntry {
                        tool: fc.name.clone(),
                        tool_type: fc.tool_type.clone(),
                        dia_mm: r2(fc.dia_mm),
                        reason,
                    });
                }
                (pb, None)
            }
        }
        (Some((pa, fm_idx, _, fm_open, wall_clear)), None) => {
            for &(other_idx, _, _, _) in &face_mill_eval_info {
                if other_idx != fm_idx {
                    let oc = &candidates[other_idx];
                    skipped.push(MultiToolSkipEntry {
                        tool: oc.name.clone(),
                        tool_type: oc.tool_type.clone(),
                        dia_mm: r2(oc.dia_mm),
                        reason: format!(
                            "Face mill '{}' already clears the open plateau more efficiently",
                            candidates[fm_idx].name
                        ),
                    });
                }
            }
            (pa, Some((fm_idx, fm_open, wall_clear)))
        }
        (None, Some(pb)) => (pb, None),
        (None, None) => return None,
    };

    // Select optional finish tool when `finish: true`
    let finish_tool_idx: Option<usize> = if want_finish {
        let mut fin_cands = finish_eligible_endmills.clone();
        fin_cands.sort_by(|&a, &b| {
            let ca = &candidates[a];
            let cb = &candidates[b];
            ca.dia_mm
                .total_cmp(&cb.dia_mm)
                .then_with(|| {
                    // Prefer flat_end_mill / bull_nose over roughing_end_mill for finishing walls!
                    let a_fin = ca.tool_type != "roughing_end_mill";
                    let b_fin = cb.tool_type != "roughing_end_mill";
                    b_fin.cmp(&a_fin)
                })
                .then_with(|| ca.decl_order.cmp(&cb.decl_order))
        });
        fin_cands.first().copied()
    } else {
        None
    };

    // Add skipped endmills (unless they are dispatched as the dedicated finish pass!)
    for (em_idx, reason) in &chosen_plan.skipped_endmills {
        if finish_tool_idx == Some(*em_idx) {
            continue;
        }
        let ec = &candidates[*em_idx];
        skipped.push(MultiToolSkipEntry {
            tool: ec.name.clone(),
            tool_type: ec.tool_type.clone(),
            dia_mm: r2(ec.dia_mm),
            reason: reason.clone(),
        });
    }

    // 13. Emit Concrete First-Class ClearNC Sub-Ops & Build Dispatch Summary
    let mut sub_ops: Vec<ExpandedOp> = Vec::new();
    let mut dispatched: Vec<MultiToolDispatchEntry> = Vec::new();
    let mut last_tool_name: Option<String> = None;

    // 13a. Optional Indexable Face Mill sub-op
    if let (Some((fm_idx, fm_area, fm_time, fm_reachable)), Some((_, fm_open, wall_clear))) =
        (&chosen_plan.face_step, chosen_fm_meta)
    {
        let fm = &candidates[*fm_idx];
        let vol_pct = (*fm_area / rough_target_area_mm2 * 100.0).clamp(0.0, 100.0);

        // Register safe clipped contour `__mt_face_L{line}` for the face mill open plateau.
        // When there are NO islands and NO narrow bays (simple open plateau), use the safe
        // inset boundary so open_pocket_levels has crisp straight walls; otherwise use the
        // exact reachable plateau outer polygon(s) so islands and narrow bays are cleanly excluded!
        let face_contour_name = format!("__mt_face_L{}_{}", op.span.line, seq_id);
        let face_cont = build_face_plateau_contour(
            &face_contour_name,
            fm_reachable,
            &boundary_world_pts,
            &islands_region,
            stock_box,
            fm_open,
            rough_leave_wall + wall_clear,
            op.span,
        );
        let use_synthetic = face_cont.is_some();
        if let Some(fc) = face_cont {
            synthetic_contours.push((face_contour_name.clone(), fc));
        }

        let mut fm_op = clone_clean_base_op(op, "pocket");
        fm_op.fields.insert("tool".into(), EvalVal::Ident(fm.name.clone()));
        if use_synthetic {
            fm_op
                .fields
                .insert("boundary".into(), EvalVal::Ident(face_contour_name));
            fm_op.fields.remove("contour");
            fm_op.fields.remove("islands");
            // Synthetic plateau contour is already in world coordinates and already inset by
            // `rough_leave_wall + wall_clear` from every closed wall & island.
            fm_op.fields.insert("leave_wall".into(), EvalVal::Qty(Quantity::mm(0.0)));
            fm_op.transform = Transform2D {
                dz: op.transform.dz,
                label: op.transform.label.clone(),
                ..Transform2D::default()
            };
        } else {
            fm_op
                .fields
                .insert("boundary".into(), EvalVal::Ident(boundary_name.clone()));
            fm_op.fields.remove("contour");
            fm_op.fields.insert(
                "leave_wall".into(),
                EvalVal::Qty(Quantity::mm(r3(rough_leave_wall + wall_clear))),
            );
        }
        fm_op
            .fields
            .insert("leave_floor".into(), EvalVal::Qty(Quantity::mm(r3(user_leave_floor))));
        fm_op.fields.insert("z_top".into(), EvalVal::Qty(Quantity::mm(r3(z_top))));
        fm_op
            .fields
            .insert("z_bottom".into(), EvalVal::Qty(Quantity::mm(r3(z_bottom))));
        fm_op.fields.remove("depth");
        fm_op
            .fields
            .insert("open_sides".into(), open_edges_to_eval_val(fm_open));
        // Face-mill safe radial step-over (65% D, clamped to tool max_step_over) & axial depth
        let fm_so = q_pct_or_mm_to_pct(fm.raw.get("max_step_over"), fm.dia_mm)
            .map(|m| m.min(65.0))
            .unwrap_or(65.0)
            .clamp(30.0, 75.0);
        fm_op.fields.insert(
            "step_over".into(),
            EvalVal::Qty(Quantity::new(fm_so.round(), Dimension::Percent)),
        );
        let fm_ap = choose_face_mill_step_down(fm, cut_depth_mm, &phys_ctx);
        fm_op
            .fields
            .insert("step_down".into(), EvalVal::Qty(Quantity::mm(r2(fm_ap))));
        // Tag micro_lift cleanly for open peeling
        fm_op.fields.remove("strategy");

        sub_ops.push(fm_op);
        last_tool_name = Some(fm.name.clone());

        let reason = match policy {
            MultiToolPolicy::ToolLife => format!(
                "Open plateau ({:.1}% area) — maximizes indexable insert usage to protect endmills",
                vol_pct
            ),
            MultiToolPolicy::Fastest => format!(
                "Open plateau ({:.1}% area) — highest MRR bulk removal",
                vol_pct
            ),
            MultiToolPolicy::Balanced => format!(
                "Open plateau ({:.1}% area) — saves solid-carbide endmill wear",
                vol_pct
            ),
        };
        dispatched.push(MultiToolDispatchEntry {
            tool: fm.name.clone(),
            tool_type: fm.tool_type.clone(),
            dia_mm: r2(fm.dia_mm),
            role: "bulk_face".to_string(),
            volume_pct: r1(vol_pct),
            est_time_s: r1(*fm_time),
            reason,
        });
    }

    // 13b. Endmill chain (primary HEM rougher + smaller corner/channel rest endmills)
    for (step_i, em_step) in chosen_plan.endmill_steps.iter().enumerate() {
        let em = &candidates[em_step.tool_idx];
        let vol_pct = (em_step.delta_area_mm2 / rough_target_area_mm2 * 100.0).clamp(0.0, 100.0);
        let has_prior_tool = last_tool_name.is_some();

        let sub_kind = if has_prior_tool { "rest_pocket" } else { "pocket" };
        let mut em_op = clone_clean_base_op(op, sub_kind);
        em_op.fields.insert("tool".into(), EvalVal::Ident(em.name.clone()));
        em_op
            .fields
            .insert("boundary".into(), EvalVal::Ident(boundary_name.clone()));
        em_op.fields.remove("contour");
        em_op.fields.insert("z_top".into(), EvalVal::Qty(Quantity::mm(r3(z_top))));
        em_op
            .fields
            .insert("z_bottom".into(), EvalVal::Qty(Quantity::mm(r3(z_bottom))));
        em_op.fields.remove("depth");
        em_op.fields.insert(
            "leave_wall".into(),
            EvalVal::Qty(Quantity::mm(r3(rough_leave_wall))),
        );
        em_op.fields.insert(
            "leave_floor".into(),
            EvalVal::Qty(Quantity::mm(r3(user_leave_floor))),
        );

        if let Some(ref prev_name) = last_tool_name {
            em_op
                .fields
                .insert("from_tool".into(), EvalVal::Ident(prev_name.clone()));
            // Remove pocket-only fields not valid on rest_pocket
            em_op.fields.remove("strategy");
            em_op.fields.remove("open_sides");
            em_op.fields.remove("micro_lift");
            em_op.fields.remove("max_engagement");
            em_op.fields.remove("chip_thinning");
            em_op.fields.remove("comp_mode");
            em_op.fields.remove("plunge_feed");
            em_op.fields.remove("verify_size");
            em_op.fields.remove("in_process_probe");
        } else if step_i == 0 && general_open.any() && !em_op.fields.contains_key("open_sides") {
            let em_open = if boundary_is_synthetic_stock {
                general_open
            } else {
                stock_box
                    .map(|sb| {
                        filter_open_for_jaw(resolve_open_pocket_edges(
                            op,
                            &boundary_cont,
                            &op.transform,
                            sb,
                            em.dia_mm,
                            rough_leave_wall,
                        ))
                    })
                    .unwrap_or_default()
            };
            if em_open.any() {
                em_op
                    .fields
                    .insert("open_sides".into(), open_edges_to_eval_val(em_open));
            }
        }

        sub_ops.push(em_op);
        last_tool_name = Some(em.name.clone());

        dispatched.push(MultiToolDispatchEntry {
            tool: em.name.clone(),
            tool_type: em.tool_type.clone(),
            dia_mm: r2(em.dia_mm),
            role: em_step.role.to_string(),
            volume_pct: r1(vol_pct),
            est_time_s: r1(em_step.est_time_s),
            reason: em_step.reason.clone(),
        });
    }

    // 13c. Optional Finish Wall Pass (`finish: true`)
    let mut extra_finish_time_s = 0.0;
    let mut finish_tool_change_s = 0.0;
    if let Some(fin_idx) = finish_tool_idx {
        let fin = &candidates[fin_idx];
        let mut fin_op = clone_clean_base_op(op, "profile_inside");
        fin_op.fields.insert("tool".into(), EvalVal::Ident(fin.name.clone()));
        fin_op
            .fields
            .insert("contour".into(), EvalVal::Ident(boundary_name.clone()));
        fin_op.fields.remove("boundary");
        fin_op.fields.remove("islands");
        fin_op.fields.remove("strategy");
        fin_op.fields.remove("open_sides");
        fin_op.fields.remove("micro_lift");
        fin_op.fields.remove("max_engagement");
        fin_op.fields.remove("chip_thinning");
        fin_op.fields.remove("plunge_feed");
        fin_op.fields.remove("entry");
        fin_op.fields.insert("z_top".into(), EvalVal::Qty(Quantity::mm(r3(z_top))));
        fin_op
            .fields
            .insert("z_bottom".into(), EvalVal::Qty(Quantity::mm(r3(z_bottom))));
        fin_op.fields.remove("depth");
        fin_op
            .fields
            .insert("leave_wall".into(), EvalVal::Qty(Quantity::mm(0.0)));
        fin_op.fields.insert(
            "leave_floor".into(),
            EvalVal::Qty(Quantity::mm(r3(finish_leave_floor))),
        );
        fin_op
            .fields
            .insert("comp_mode".into(), EvalVal::Ident("wear".into()));

        // Estimate finish wall pass time from contour perimeter
        let perim_mm = contour_perimeter_mm(&boundary_world_pts);
        let fin_time = estimate_finish_wall_time_s(fin, perim_mm, full_depth_mm, &phys_ctx);
        extra_finish_time_s = fin_time;
        if last_tool_name.as_deref() != Some(fin.name.as_str()) {
            finish_tool_change_s = TOOL_CHANGE_PENALTY_S;
        }

        sub_ops.push(fin_op);
        dispatched.push(MultiToolDispatchEntry {
            tool: fin.name.clone(),
            tool_type: fin.tool_type.clone(),
            dia_mm: r2(fin.dia_mm),
            role: "finish_wall".to_string(),
            volume_pct: 0.0,
            est_time_s: r1(fin_time),
            reason: format!(
                "Full-depth wall finish pass (leave_wall: 0mm, wear comp) clearing {:.2}mm allowance",
                rough_leave_wall
            ),
        });
    }

    // 14. Normalize volume_pct across roughing/rest tools so percentages sum cleanly to ~100%
    let rough_pct_sum: f64 = dispatched
        .iter()
        .filter(|d| d.role != "finish_wall")
        .map(|d| d.volume_pct)
        .sum();
    if rough_pct_sum > 1e-3 && (rough_pct_sum - 100.0).abs() > 0.2 {
        for d in &mut dispatched {
            if d.role != "finish_wall" {
                d.volume_pct = r1((d.volume_pct / rough_pct_sum) * 100.0);
            }
        }
    }

    // 15. Compute honest single-tool baseline (smallest dispatched roughing/rest tool cutting full volume)
    let est_total_time_s = r1(chosen_plan.total_time_s + extra_finish_time_s + finish_tool_change_s);
    let unique_rough_tools: usize = {
        let mut s = HashSet::new();
        for d in &dispatched {
            if d.role != "finish_wall" {
                s.insert(d.tool.as_str());
            }
        }
        s.len()
    };
    let est_single_tool_time_s = if unique_rough_tools <= 1 && finish_tool_change_s < 1e-3 {
        est_total_time_s
    } else {
        let smallest_rough_idx = chosen_plan
            .endmill_steps
            .last()
            .map(|s| s.tool_idx)
            .or_else(|| chosen_plan.face_step.as_ref().map(|f| f.0));
        match smallest_rough_idx {
            Some(idx) => {
                let single_rough = estimate_cut_time_s(
                    &candidates[idx],
                    rough_target_area_mm2,
                    cut_depth_mm,
                    general_open.any(),
                    false,
                    &phys_ctx,
                );
                r1((single_rough + extra_finish_time_s).max(est_total_time_s))
            }
            None => est_total_time_s,
        }
    };
    let time_saved_s = r1((est_single_tool_time_s - est_total_time_s).max(0.0));

    let summary = MultiToolPlanSummary {
        source_line: op.span.line,
        setup_name: setup.title.clone(),
        step_title: op.step_title.clone(),
        boundary: boundary_name,
        policy: policy.as_str().to_string(),
        depth_mm: r2(full_depth_mm),
        total_volume_cm3: r2(total_volume_cm3),
        dispatched,
        skipped,
        est_total_time_s,
        est_single_tool_time_s,
        time_saved_s,
    };

    Some((sub_ops, summary))
}

/// Multi-tool planner for `profile_outside` (`tools: [...]` or `tools: auto`):
/// computes exact removable exterior radial stock `stock_rect \ (contour + leave_wall)`,
/// dispatches the largest eligible HEM endmill to peel heavy outside stock, dispatches
/// smaller endmill(s) only when concave outside corners leave real geometric cusps, and
/// appends a clean `profile_outside` wall finish pass (`leave_wall: 0mm, comp_mode: wear`)
/// when `finish: true`.
#[allow(clippy::too_many_arguments)]
fn plan_multi_tool_profile_outside(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    op: &ExpandedOp,
    machine: Option<&MachineProfile>,
    policy: MultiToolPolicy,
    want_finish: bool,
    stock_box: Option<StockBox2D>,
    boundary_name: String,
    boundary_cont: &EvaluatedContour,
    z_top: f64,
    z_bottom: f64,
    rough_leave_wall: f64,
    user_leave_floor: f64,
    finish_leave_floor: f64,
    cut_depth_mm: f64,
    full_depth_mm: f64,
    candidates: &[CandidateTool],
    report: &mut ValidationReport,
) -> Option<(Vec<ExpandedOp>, MultiToolPlanSummary)> {
    let s_title = setup.title.as_str();
    let st_title = op.step_title.as_str();

    let Some(sb) = stock_box else {
        report.add_error(
            "CNC-M15",
            "multi_tool_missing_stock",
            "Multi-tool 'profile_outside' requires a rectangular stock block to compute removable exterior stock.",
            Some(op.span),
            Some(s_title),
            Some(st_title),
            None,
        );
        return None;
    };

    let contour_world_pts = high_res_contour_world_pts(boundary_cont, &op.transform)?;
    let contour_region = region_from_contour(contour_from_mm(&contour_world_pts));
    if contour_region.is_empty() {
        report.add_error(
            "CNC-M15",
            "multi_tool_empty_boundary",
            format!("Contour '{}' has zero area.", boundary_name),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            None,
        );
        return None;
    }

    let stock_reg = rect_region(sb.x_min, sb.y_min, sb.x_max, sb.y_max);
    let part_with_alw = if rough_leave_wall > 1e-4 {
        dilate_region(&contour_region, rough_leave_wall)
    } else {
        contour_region.clone()
    };

    let mut target_p = diff_shapes(&stock_reg, &contour_region);
    let mut rough_target_p = diff_shapes(&stock_reg, &part_with_alw);

    // Honor partial `sides:` selection if specified.
    let (sides_all, sides_mask) = crate::adaptive_mill::parse_profile_outside_sides_mask(op);
    if !sides_all {
        if let Some((bx0, bx1, by0, by1)) = polygon_bounds(&contour_world_pts) {
            let mut side_regions: Vec<IntRegion> = Vec::new();
            if sides_mask[0] && by0 > sb.y_min + 1e-3 {
                side_regions.push(rect_region(sb.x_min, sb.y_min, sb.x_max, by0));
            }
            if sides_mask[1] && bx0 > sb.x_min + 1e-3 {
                side_regions.push(rect_region(sb.x_min, sb.y_min, bx0, sb.y_max));
            }
            if sides_mask[2] && sb.y_max > by1 + 1e-3 {
                side_regions.push(rect_region(sb.x_min, by1, sb.x_max, sb.y_max));
            }
            if sides_mask[3] && sb.x_max > bx1 + 1e-3 {
                side_regions.push(rect_region(bx1, sb.y_min, sb.x_max, sb.y_max));
            }
            if !side_regions.is_empty() {
                let side_clip = union_many_shapes(&side_regions);
                target_p = intersect_shapes(&target_p, &side_clip);
                rough_target_p = intersect_shapes(&rough_target_p, &side_clip);
            }
        }
    }

    let total_area_mm2 = region_area_mm2(&target_p);
    if total_area_mm2 < 1.0 {
        report.add_error(
            "CNC-M15",
            "multi_tool_empty_target",
            format!(
                "Target outer profile '{}' has negligible removable exterior stock ({total_area_mm2:.2} mm²).",
                boundary_name
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            None,
        );
        return None;
    }
    let rough_target_area_mm2 = region_area_mm2(&rough_target_p).max(1.0);
    let total_volume_cm3 = (total_area_mm2 * full_depth_mm) / 1000.0;

    // Evaluate candidate cutters for exterior profiling
    let mut skipped: Vec<MultiToolSkipEntry> = Vec::new();
    let mut eligible_endmills: Vec<(usize, IntRegion, f64)> = Vec::new();
    let mut finish_eligible_endmills: Vec<usize> = Vec::new();

    for (idx, cand) in candidates.iter().enumerate() {
        if cand.reach_mm + 1e-4 < cut_depth_mm {
            skipped.push(MultiToolSkipEntry {
                tool: cand.name.clone(),
                tool_type: cand.tool_type.clone(),
                dia_mm: r2(cand.dia_mm),
                reason: format!(
                    "reach {:.1}mm < cut depth {:.1}mm",
                    cand.reach_mm, cut_depth_mm
                ),
            });
            continue;
        }
        if cand.is_face_mill {
            skipped.push(MultiToolSkipEntry {
                tool: cand.name.clone(),
                tool_type: cand.tool_type.clone(),
                dia_mm: r2(cand.dia_mm),
                reason: "Indexable face mill not eligible for outer contour profiling — solid endmill required"
                    .to_string(),
            });
            continue;
        }

        let pad = (cand.radius_mm * 2.5 + 25.0).max(40.0);
        let outer_box = rect_region(
            sb.x_min - pad,
            sb.y_min - pad,
            sb.x_max + pad,
            sb.y_max + pad,
        );
        let outer_ext = diff_shapes(&outer_box, &part_with_alw);
        let centers = erode_region(&outer_ext, cand.radius_mm);
        let reachable = if region_area_mm2(&centers) < 1e-4 {
            Vec::new()
        } else {
            let swept = dilate_region(&centers, cand.radius_mm);
            intersect_shapes(&swept, &rough_target_p)
        };
        let reach_area = region_area_mm2(&reachable);
        if reach_area < 1.0 {
            skipped.push(MultiToolSkipEntry {
                tool: cand.name.clone(),
                tool_type: cand.tool_type.clone(),
                dia_mm: r2(cand.dia_mm),
                reason: format!(
                    "Ø{:.1}mm cutter cannot reach exterior stock around contour '{}'",
                    cand.dia_mm, boundary_name
                ),
            });
            continue;
        }
        eligible_endmills.push((idx, reachable, reach_area));
        if cand.reach_mm + 1e-4 >= full_depth_mm {
            finish_eligible_endmills.push(idx);
        }
    }

    if eligible_endmills.is_empty() {
        let reasons: Vec<String> = skipped
            .iter()
            .map(|s| format!("{}: {}", s.tool, s.reason))
            .collect();
        report.add_error(
            "CNC-M15",
            "multi_tool_no_eligible_tools",
            format!(
                "No candidate solid endmill in 'profile_outside' is eligible for contour '{}' (depth {:.1}mm): {}.",
                boundary_name,
                cut_depth_mm,
                reasons.join("; ")
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Add a solid endmill with sufficient reach to profile this outer contour."),
        );
        return None;
    }

    // Sort eligible endmills largest diameter -> smallest diameter
    eligible_endmills.sort_by(|a, b| {
        let ca = &candidates[a.0];
        let cb = &candidates[b.0];
        cb.dia_mm
            .total_cmp(&ca.dia_mm)
            .then_with(|| {
                let a_rough = ca.tool_type == "roughing_end_mill";
                let b_rough = cb.tool_type == "roughing_end_mill";
                b_rough.cmp(&a_rough)
            })
            .then_with(|| ca.decl_order.cmp(&cb.decl_order))
    });

    let phys_ctx = PhysicsContext::new(prog, setup, op, machine);
    let chosen_plan = build_endmill_plan(
        candidates,
        &eligible_endmills,
        None,
        rough_target_area_mm2,
        cut_depth_mm,
        true,
        &phys_ctx,
    );

    // Optional finish wall tool when `finish: true`
    let finish_tool_idx: Option<usize> = if want_finish {
        let mut fin_cands = finish_eligible_endmills;
        fin_cands.sort_by(|&a, &b| {
            let ca = &candidates[a];
            let cb = &candidates[b];
            ca.dia_mm
                .total_cmp(&cb.dia_mm)
                .then_with(|| {
                    let a_fin = ca.tool_type != "roughing_end_mill";
                    let b_fin = cb.tool_type != "roughing_end_mill";
                    b_fin.cmp(&a_fin)
                })
                .then_with(|| ca.decl_order.cmp(&cb.decl_order))
        });
        fin_cands.first().copied()
    } else {
        None
    };

    for (em_idx, reason) in &chosen_plan.skipped_endmills {
        if finish_tool_idx == Some(*em_idx) {
            continue;
        }
        let ec = &candidates[*em_idx];
        skipped.push(MultiToolSkipEntry {
            tool: ec.name.clone(),
            tool_type: ec.tool_type.clone(),
            dia_mm: r2(ec.dia_mm),
            reason: reason.replace("pocket geometry", "outer contour geometry"),
        });
    }

    let user_explicit_conventional = matches!(
        crate::adaptive_mill::parse_profile_strategy(op.fields.get("strategy")),
        Ok(crate::adaptive_mill::ProfileStrategy::Conventional)
    );

    let mut sub_ops: Vec<ExpandedOp> = Vec::new();
    let mut dispatched: Vec<MultiToolDispatchEntry> = Vec::new();
    let mut last_tool_name: Option<String> = None;
    let mut prev_em_rad: Option<f64> = None;

    for (step_i, em_step) in chosen_plan.endmill_steps.iter().enumerate() {
        let em = &candidates[em_step.tool_idx];
        let vol_pct = (em_step.delta_area_mm2 / rough_target_area_mm2 * 100.0).clamp(0.0, 100.0);

        let mut em_op = clone_clean_base_op(op, "profile_outside");
        em_op.fields.insert("tool".into(), EvalVal::Ident(em.name.clone()));
        em_op
            .fields
            .insert("contour".into(), EvalVal::Ident(boundary_name.clone()));
        em_op.fields.remove("boundary");
        em_op.fields.insert("z_top".into(), EvalVal::Qty(Quantity::mm(r3(z_top))));
        em_op
            .fields
            .insert("z_bottom".into(), EvalVal::Qty(Quantity::mm(r3(z_bottom))));
        em_op.fields.remove("depth");
        em_op.fields.insert(
            "leave_wall".into(),
            EvalVal::Qty(Quantity::mm(r3(rough_leave_wall))),
        );
        em_op.fields.insert(
            "leave_floor".into(),
            EvalVal::Qty(Quantity::mm(r3(user_leave_floor))),
        );

        if step_i == 0 {
            if !user_explicit_conventional {
                em_op
                    .fields
                    .insert("strategy".into(), EvalVal::Ident("hem".into()));
            }
        } else {
            // Concave outside corner rest-clearing pass: only clear the remaining corner cusp.
            em_op.fields.remove("strategy");
            if let Some(pr) = prev_em_rad {
                let cusp_mm = ((pr - em.radius_mm) * 0.45 + 0.5).clamp(0.5, em.dia_mm * 0.5);
                em_op
                    .fields
                    .insert("radial_stock".into(), EvalVal::Qty(Quantity::mm(r2(cusp_mm))));
            }
        }

        let reason = if step_i == 0 {
            format!(
                "Primary HEM outside-in peeling ({:.1}% of outer stock volume)",
                vol_pct
            )
        } else {
            format!(
                "Rest-clears concave outer corners ({:.1}% area, {:.1} mm²)",
                vol_pct, em_step.delta_area_mm2
            )
        };

        sub_ops.push(em_op);
        last_tool_name = Some(em.name.clone());
        prev_em_rad = Some(em.radius_mm);

        dispatched.push(MultiToolDispatchEntry {
            tool: em.name.clone(),
            tool_type: em.tool_type.clone(),
            dia_mm: r2(em.dia_mm),
            role: em_step.role.to_string(),
            volume_pct: r1(vol_pct),
            est_time_s: r1(em_step.est_time_s),
            reason,
        });
    }

    // Optional clean finish wall pass (`finish: true`)
    let mut extra_finish_time_s = 0.0;
    let mut finish_tool_change_s = 0.0;
    if let Some(fin_idx) = finish_tool_idx {
        let fin = &candidates[fin_idx];
        let mut fin_op = clone_clean_base_op(op, "profile_outside");
        fin_op
            .fields
            .insert("tool".into(), EvalVal::Ident(fin.name.clone()));
        fin_op
            .fields
            .insert("contour".into(), EvalVal::Ident(boundary_name.clone()));
        fin_op.fields.remove("boundary");
        fin_op.fields.remove("strategy");
        fin_op.fields.remove("chip_thinning");
        fin_op.fields.remove("step_over");
        fin_op.fields.remove("step_down");
        fin_op.fields.remove("speed");
        fin_op.fields.remove("feed");
        fin_op.fields.remove("radial_stock");
        fin_op
            .fields
            .insert("z_top".into(), EvalVal::Qty(Quantity::mm(r3(z_top))));
        fin_op
            .fields
            .insert("z_bottom".into(), EvalVal::Qty(Quantity::mm(r3(z_bottom))));
        fin_op.fields.remove("depth");
        fin_op
            .fields
            .insert("leave_wall".into(), EvalVal::Qty(Quantity::mm(0.0)));
        fin_op.fields.insert(
            "leave_floor".into(),
            EvalVal::Qty(Quantity::mm(r3(finish_leave_floor))),
        );
        fin_op
            .fields
            .insert("comp_mode".into(), EvalVal::Ident("wear".into()));

        let perim_mm = contour_perimeter_mm(&contour_world_pts);
        let fin_time = estimate_finish_wall_time_s(fin, perim_mm, full_depth_mm, &phys_ctx);
        extra_finish_time_s = fin_time;
        if last_tool_name.as_deref() != Some(fin.name.as_str()) {
            finish_tool_change_s = TOOL_CHANGE_PENALTY_S;
        }

        sub_ops.push(fin_op);
        dispatched.push(MultiToolDispatchEntry {
            tool: fin.name.clone(),
            tool_type: fin.tool_type.clone(),
            dia_mm: r2(fin.dia_mm),
            role: "finish_wall".to_string(),
            volume_pct: 0.0,
            est_time_s: r1(fin_time),
            reason: format!(
                "Full-depth outer wall finish pass (leave_wall: 0mm, wear comp) clearing {:.2}mm allowance",
                rough_leave_wall
            ),
        });
    }

    // Normalize roughing/rest volume_pct to ~100%
    let rough_pct_sum: f64 = dispatched
        .iter()
        .filter(|d| d.role != "finish_wall")
        .map(|d| d.volume_pct)
        .sum();
    if rough_pct_sum > 1e-3 && (rough_pct_sum - 100.0).abs() > 0.2 {
        for d in &mut dispatched {
            if d.role != "finish_wall" {
                d.volume_pct = r1((d.volume_pct / rough_pct_sum) * 100.0);
            }
        }
    }

    let est_total_time_s = r1(chosen_plan.total_time_s + extra_finish_time_s + finish_tool_change_s);
    let unique_rough_tools: usize = {
        let mut s = HashSet::new();
        for d in &dispatched {
            if d.role != "finish_wall" {
                s.insert(d.tool.as_str());
            }
        }
        s.len()
    };
    let est_single_tool_time_s = if unique_rough_tools <= 1 && finish_tool_change_s < 1e-3 {
        est_total_time_s
    } else {
        let smallest_rough_idx = finish_tool_idx
            .or_else(|| chosen_plan.endmill_steps.last().map(|s| s.tool_idx));
        match smallest_rough_idx {
            Some(idx) => {
                let single_rough = estimate_cut_time_s(
                    &candidates[idx],
                    rough_target_area_mm2,
                    cut_depth_mm,
                    true,
                    false,
                    &phys_ctx,
                );
                r1((single_rough + extra_finish_time_s).max(est_total_time_s))
            }
            None => est_total_time_s,
        }
    };
    let time_saved_s = r1((est_single_tool_time_s - est_total_time_s).max(0.0));

    let summary = MultiToolPlanSummary {
        source_line: op.span.line,
        setup_name: setup.title.clone(),
        step_title: op.step_title.clone(),
        boundary: boundary_name,
        policy: policy.as_str().to_string(),
        depth_mm: r2(full_depth_mm),
        total_volume_cm3: r2(total_volume_cm3),
        dispatched,
        skipped,
        est_total_time_s,
        est_single_tool_time_s,
        time_saved_s,
    };

    Some((sub_ops, summary))
}

/// Multi-tool planner for a multi-contour `profile_outside` group (`contour: [boss_a, boss_b, ...]`,
/// `tools: [...]` or `tools: auto`):
/// 1. Validates the tool pool, sibling boss contours, and exact inter-boss clearance (`CNC-M25`)
///    against the smallest qualifying solid endmill.
/// 2. Builds an open-perimeter stock clearing pocket (`boundary: __mc_stock_..., islands: [b1, b2, ...]`,
///    `open_sides: ["+x", "-x", "+y", "-y"]`) so larger cutters clear all reachable exterior stock
///    around ALL sibling bosses without ever gouging ANY boss, while smaller cutters rest-clear
///    narrow inter-boss channels & corner cusps (`rest_pocket`).
/// 3. When `finish: true`, appends one clean `profile_outside` wall finish pass (`leave_wall: 0mm`,
///    `comp_mode: wear`) per sibling boss (preserving `_mc_group_id`, `_mc_contour`, `_mc_siblings`).
#[allow(clippy::too_many_arguments)]
fn plan_multi_boss_profile_outside_group(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    group_ops: &[ExpandedOp],
    machine: Option<&MachineProfile>,
    seq_id: usize,
    synthetic_contours: &mut Vec<(String, EvaluatedContour)>,
    report: &mut ValidationReport,
) -> Option<(Vec<ExpandedOp>, MultiToolPlanSummary)> {
    let op = group_ops.first()?;
    let s_title = setup.title.as_str();
    let st_title = op.step_title.as_str();
    let mut had_error = false;

    // 1. Ambiguous `tool` + `tools` check
    if op.fields.contains_key("tool") {
        report.add_error(
            "CNC-M15",
            "multi_tool_ambiguous_tool_field",
            "Operation 'profile_outside' specifies both 'tool' and 'tools' — use either a single 'tool' or a multi-tool 'tools' pool, not both.",
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Remove 'tool:' when using multi-tool 'tools: [...]' or 'tools: auto'."),
        );
        had_error = true;
    }

    // 2. Validate `optimize` enum
    let policy = match op.fields.get("optimize") {
        None => MultiToolPolicy::Balanced,
        Some(v) => match v.as_str().and_then(MultiToolPolicy::parse) {
            Some(p) => p,
            None => {
                report.add_error(
                    "CNC-VAL",
                    "invalid_multi_tool_optimize",
                    "Operation 'profile_outside' field 'optimize' must be one of: balanced, fastest, tool_life.",
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Use `optimize: balanced` (default), `optimize: fastest`, or `optimize: tool_life`."),
                );
                had_error = true;
                MultiToolPolicy::Balanced
            }
        },
    };

    // 3. Validate `finish` bool
    let want_finish = match op.fields.get("finish") {
        None => false,
        Some(EvalVal::Bool(b)) => *b,
        Some(_) => {
            report.add_error(
                "CNC-VAL",
                "invalid_multi_tool_finish",
                "Operation 'profile_outside' field 'finish' must be a boolean (true or false).",
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Use `finish: true` or `finish: false`."),
            );
            had_error = true;
            false
        }
    };

    // 4. Parse & validate `tools` pool
    let mut candidate_names: Vec<String> = Vec::new();
    match op.fields.get("tools") {
        Some(v) if v.as_str().is_some_and(|s| s.eq_ignore_ascii_case("auto")) => {
            for tname in &prog.tools_declared {
                if let Some(tmap) = prog.tools.get(tname) {
                    let ttype = tmap.get("type").and_then(EvalVal::as_str).unwrap_or("");
                    if is_compatible_multi_tool_type(ttype) {
                        candidate_names.push(tname.clone());
                    }
                }
            }
            if candidate_names.is_empty() {
                report.add_error(
                    "CNC-M15",
                    "multi_tool_no_compatible_tools",
                    "Operation 'profile_outside' uses 'tools: auto', but no compatible milling cutters are declared in 'tools'.",
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Declare at least one compatible solid endmill in the `tools { ... }` block."),
                );
                had_error = true;
            }
        }
        Some(EvalVal::List(items)) => {
            if items.is_empty() {
                report.add_error(
                    "CNC-M15",
                    "multi_tool_empty_pool",
                    "Operation 'profile_outside' field 'tools' cannot be an empty list.",
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Provide at least one milling tool name (e.g. `tools: [rough_12, finish_6]`) or `tools: auto`."),
                );
                had_error = true;
            }
            let mut seen: HashSet<String> = HashSet::new();
            for item in items {
                let Some(tname) = item.as_str() else {
                    report.add_error(
                        "CNC-M15",
                        "multi_tool_invalid_entry",
                        "Operation 'profile_outside' field 'tools' entries must be tool identifiers.",
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                    had_error = true;
                    continue;
                };
                if !seen.insert(tname.to_string()) {
                    continue;
                }
                let Some(tmap) = prog.tools.get(tname) else {
                    report.add_error(
                        "CNC-U10",
                        "unknown_tool",
                        format!("Tool '{tname}' referenced in 'profile_outside' tools list is not declared in 'tools'."),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                    had_error = true;
                    continue;
                };
                let ttype = tmap.get("type").and_then(EvalVal::as_str).unwrap_or("");
                if !is_compatible_multi_tool_type(ttype) {
                    report.add_error(
                        "CNC-M15",
                        "multi_tool_incompatible_cutter",
                        format!(
                            "Tool '{tname}' (type '{ttype}') is not a compatible milling cutter for multi-tool 'profile_outside'."
                        ),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some("Remove drills, taps, probes, and turning inserts from `tools: [...]`."),
                    );
                    had_error = true;
                    continue;
                }
                candidate_names.push(tname.to_string());
            }
        }
        _ => {
            report.add_error(
                "CNC-M15",
                "multi_tool_invalid_tools_field",
                "Operation 'profile_outside' field 'tools' must be a list of tool names (`[rough_12, finish_6]`) or `auto`.",
                Some(op.span),
                Some(s_title),
                Some(st_title),
                None,
            );
            had_error = true;
        }
    }

    // 5. Resolve all sibling boss contours
    let mut bosses: Vec<(String, &ExpandedOp, &EvaluatedContour, Vec<(f64, f64)>, IntRegion)> = Vec::new();
    for gop in group_ops {
        let Some(cname) = gop.fields.get("contour").and_then(EvalVal::as_str) else {
            had_error = true;
            continue;
        };
        let Some(cont) = prog.contours.get(cname) else {
            report.add_error(
                "CNC-U12",
                "unknown_contour",
                format!("Contour '{cname}' referenced by 'profile_outside' is not declared."),
                Some(gop.span),
                Some(s_title),
                Some(st_title),
                Some("Check contour spelling or declare `contour {name} { ... }` before use."),
            );
            had_error = true;
            continue;
        };
        let Some(wpts) = high_res_contour_world_pts(cont, &gop.transform) else {
            had_error = true;
            continue;
        };
        let reg = region_from_contour(contour_from_mm(&wpts));
        if reg.is_empty() {
            report.add_error(
                "CNC-M15",
                "multi_tool_empty_boundary",
                format!("Contour '{cname}' has zero area."),
                Some(gop.span),
                Some(s_title),
                Some(st_title),
                None,
            );
            had_error = true;
            continue;
        }
        bosses.push((cname.to_string(), gop, cont, wpts, reg));
    }

    if had_error || bosses.len() < 2 {
        return None;
    }

    let Some(sb) = resolve_setup_stock_box_2d(prog, setup, None) else {
        report.add_error(
            "CNC-M15",
            "multi_tool_missing_stock",
            "Multi-tool multi-contour 'profile_outside' requires a rectangular stock block.",
            Some(op.span),
            Some(s_title),
            Some(st_title),
            None,
        );
        return None;
    };

    // 6. Resolve Z bounds and allowances
    let z_top = q_mm(op.fields.get("z_top")).unwrap_or(0.0);
    let z_bottom = q_mm(op.fields.get("z_bottom"))
        .or_else(|| q_mm(op.fields.get("depth")).map(|d| z_top - d.abs()))
        .unwrap_or(-10.0);
    let user_leave_stock = q_mm(op.fields.get("leave_stock")).unwrap_or(0.0).max(0.0);
    let user_leave_wall = q_mm(op.fields.get("leave_wall"))
        .unwrap_or(user_leave_stock)
        .max(0.0);
    let user_leave_floor = q_mm(op.fields.get("leave_floor"))
        .unwrap_or(user_leave_stock)
        .max(0.0);
    let rough_leave_wall = if want_finish && user_leave_wall < 0.05 {
        0.25
    } else {
        user_leave_wall
    };
    let finish_leave_floor = user_leave_floor;
    let target_bot = z_bottom + user_leave_floor;
    let cut_depth_mm = (z_top - target_bot).abs().max(0.1);
    let full_depth_mm = (z_top - z_bottom).abs().max(cut_depth_mm);

    // 7. Build candidate tool pool
    let decl_order_map: HashMap<&str, usize> = prog
        .tools_declared
        .iter()
        .enumerate()
        .map(|(i, n)| (n.as_str(), i))
        .collect();
    let mut candidates: Vec<CandidateTool> = Vec::with_capacity(candidate_names.len());
    for name in &candidate_names {
        let tmap = &prog.tools[name];
        let tool_type = tmap
            .get("type")
            .and_then(EvalVal::as_str)
            .unwrap_or("flat_end_mill")
            .to_string();
        let dia_mm = q_mm(tmap.get("dia")).unwrap_or(10.0).max(0.5);
        let is_fm = is_compatible_face_cutter_type(&tool_type) || tool_is_indexable_face_mill(tmap);
        let flutes = q_count(tmap.get("flutes"))
            .unwrap_or_else(|| if is_fm { 5.0 } else { 4.0 })
            .max(1.0);
        let flute_len_mm = q_mm(tmap.get("flute_len"))
            .unwrap_or_else(|| if is_fm { 6.0 } else { dia_mm * 2.5 });
        let reach_mm = q_mm(tmap.get("reach"))
            .or_else(|| q_mm(tmap.get("max_reach")))
            .unwrap_or_else(|| if is_fm { 45.0 } else { flute_len_mm * 1.15 });
        let holder_dia_mm = q_mm(tmap.get("holder_dia")).unwrap_or(dia_mm);
        let center_cutting = tmap
            .get("center_cutting")
            .and_then(EvalVal::as_bool)
            .unwrap_or(!is_fm);

        candidates.push(CandidateTool {
            name: name.clone(),
            tool_type,
            dia_mm,
            radius_mm: dia_mm * 0.5,
            flutes,
            flute_len_mm,
            reach_mm,
            holder_dia_mm,
            center_cutting,
            is_face_mill: is_fm,
            decl_order: *decl_order_map.get(name.as_str()).unwrap_or(&999),
            raw: tmap.clone(),
        });
    }

    // 8. Exact combined 2D stock-minus-all-bosses target region
    let stock_reg = rect_region(sb.x_min, sb.y_min, sb.x_max, sb.y_max);
    let boss_regs: Vec<IntRegion> = bosses.iter().map(|b| b.4.clone()).collect();
    let bosses_union = union_many_shapes(&boss_regs);
    let bosses_with_alw = if rough_leave_wall > 1e-4 {
        dilate_region(&bosses_union, rough_leave_wall)
    } else {
        bosses_union.clone()
    };
    let target_p = diff_shapes(&stock_reg, &bosses_union);
    let rough_target_p = diff_shapes(&stock_reg, &bosses_with_alw);

    let total_area_mm2 = region_area_mm2(&target_p);
    if total_area_mm2 < 1.0 {
        report.add_error(
            "CNC-M15",
            "multi_tool_empty_target",
            "Multi-contour 'profile_outside' has negligible removable exterior stock around sibling bosses.",
            Some(op.span),
            Some(s_title),
            Some(st_title),
            None,
        );
        return None;
    }
    let rough_target_area_mm2 = region_area_mm2(&rough_target_p).max(1.0);
    let total_volume_cm3 = (total_area_mm2 * full_depth_mm) / 1000.0;

    // 9. Evaluate candidate endmills for combined multi-boss reachability
    let mut skipped: Vec<MultiToolSkipEntry> = Vec::new();
    let mut eligible_endmills: Vec<(usize, IntRegion, f64)> = Vec::new();
    let mut finish_eligible_endmills: Vec<usize> = Vec::new();

    for (idx, cand) in candidates.iter().enumerate() {
        if cand.reach_mm + 1e-4 < cut_depth_mm {
            skipped.push(MultiToolSkipEntry {
                tool: cand.name.clone(),
                tool_type: cand.tool_type.clone(),
                dia_mm: r2(cand.dia_mm),
                reason: format!("reach {:.1}mm < cut depth {:.1}mm", cand.reach_mm, cut_depth_mm),
            });
            continue;
        }
        if cand.is_face_mill {
            skipped.push(MultiToolSkipEntry {
                tool: cand.name.clone(),
                tool_type: cand.tool_type.clone(),
                dia_mm: r2(cand.dia_mm),
                reason: "Indexable face mill not eligible for outer contour profiling — solid endmill required".to_string(),
            });
            continue;
        }
        let pad = (cand.radius_mm * 2.5 + 25.0).max(40.0);
        let outer_box = rect_region(
            sb.x_min - pad,
            sb.y_min - pad,
            sb.x_max + pad,
            sb.y_max + pad,
        );
        let outer_ext = diff_shapes(&outer_box, &bosses_with_alw);
        let centers = erode_region(&outer_ext, cand.radius_mm);
        let reachable = if region_area_mm2(&centers) < 1e-4 {
            Vec::new()
        } else {
            let swept = dilate_region(&centers, cand.radius_mm);
            intersect_shapes(&swept, &rough_target_p)
        };
        let reach_area = region_area_mm2(&reachable);
        if reach_area < 1.0 {
            skipped.push(MultiToolSkipEntry {
                tool: cand.name.clone(),
                tool_type: cand.tool_type.clone(),
                dia_mm: r2(cand.dia_mm),
                reason: format!(
                    "Ø{:.1}mm cutter cannot reach exterior stock around sibling bosses",
                    cand.dia_mm
                ),
            });
            continue;
        }
        eligible_endmills.push((idx, reachable, reach_area));
        if cand.reach_mm + 1e-4 >= full_depth_mm {
            finish_eligible_endmills.push(idx);
        }
    }

    if eligible_endmills.is_empty() {
        let reasons: Vec<String> = skipped
            .iter()
            .map(|s| format!("{}: {}", s.tool, s.reason))
            .collect();
        report.add_error(
            "CNC-M15",
            "multi_tool_no_eligible_tools",
            format!(
                "No candidate solid endmill in multi-contour 'profile_outside' is eligible (depth {:.1}mm): {}.",
                cut_depth_mm,
                reasons.join("; ")
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Add a solid endmill with sufficient reach to clear the exterior stock around these bosses."),
        );
        return None;
    }

    // 10. CNC-M25 Sibling-Boss Clearance Check using the smallest qualifying tool in the pool!
    let smallest_cand = eligible_endmills
        .iter()
        .map(|(i, _, _)| &candidates[*i])
        .min_by(|a, b| a.dia_mm.total_cmp(&b.dia_mm))
        .unwrap();
    let required_gap = smallest_cand.dia_mm + 2.0 * rough_leave_wall;
    let mut boss_gap_failed = false;
    for i in 0..bosses.len() {
        for j in (i + 1)..bosses.len() {
            if let Some((min_gap, (mid_x, mid_y))) = crate::geom2d::min_contour_gap_mm(
                bosses[i].2,
                &bosses[i].1.transform,
                bosses[j].2,
                &bosses[j].1.transform,
            ) {
                if min_gap < required_gap - 0.02 {
                    boss_gap_failed = true;
                    let max_fit_dia = (min_gap - 2.0 * rough_leave_wall).max(0.0);
                    report.add_error(
                        "CNC-M25",
                        "mill_sibling_boss_clearance",
                        format!(
                            "Insufficient clearance between sibling bosses '{}' and '{}': exact gap is {min_gap:.2}mm, but smallest qualifying tool '{}' requires {required_gap:.2}mm (Ø{:.1}mm + 2×{rough_leave_wall:.2}mm leave_wall).",
                            bosses[i].0, bosses[j].0, smallest_cand.name, smallest_cand.dia_mm
                        ),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some(&format!(
                            "Add a smaller endmill (<= Ø{max_fit_dia:.1}mm) to `tools: [...]` so the inter-boss channel can be machined cleanly."
                        )),
                    );
                    report.attach_last_location(crate::diagnostics::DiagnosticLocation {
                        setup_index: Some(setup.index),
                        x: mid_x,
                        y: mid_y,
                        z: z_top,
                        overlay_kind: Some("zone_ring".into()),
                        radius_mm: Some((smallest_cand.radius_mm).max(1.0)),
                        short_label: Some(format!(
                            "CNC-M25 · Boss gap {min_gap:.1}mm < {required_gap:.1}mm"
                        )),
                        ..Default::default()
                    });
                }
            }
        }
    }
    if boss_gap_failed {
        return None;
    }

    // 11. Plan greedy multi-tool roughing + rest clearing over stock \ bosses
    eligible_endmills.sort_by(|a, b| {
        let ca = &candidates[a.0];
        let cb = &candidates[b.0];
        cb.dia_mm
            .total_cmp(&ca.dia_mm)
            .then_with(|| {
                let a_rough = ca.tool_type == "roughing_end_mill";
                let b_rough = cb.tool_type == "roughing_end_mill";
                b_rough.cmp(&a_rough)
            })
            .then_with(|| ca.decl_order.cmp(&cb.decl_order))
    });

    let phys_ctx = PhysicsContext::new(prog, setup, op, machine);
    let chosen_plan = build_endmill_plan(
        &candidates,
        &eligible_endmills,
        None,
        rough_target_area_mm2,
        cut_depth_mm,
        true,
        &phys_ctx,
    );

    let finish_tool_idx: Option<usize> = if want_finish {
        let mut fin_cands = finish_eligible_endmills;
        fin_cands.sort_by(|&a, &b| {
            let ca = &candidates[a];
            let cb = &candidates[b];
            ca.dia_mm
                .total_cmp(&cb.dia_mm)
                .then_with(|| {
                    let a_fin = ca.tool_type != "roughing_end_mill";
                    let b_fin = cb.tool_type != "roughing_end_mill";
                    b_fin.cmp(&a_fin)
                })
                .then_with(|| ca.decl_order.cmp(&cb.decl_order))
        });
        fin_cands.first().copied()
    } else {
        None
    };

    for (em_idx, reason) in &chosen_plan.skipped_endmills {
        if finish_tool_idx == Some(*em_idx) {
            continue;
        }
        let ec = &candidates[*em_idx];
        skipped.push(MultiToolSkipEntry {
            tool: ec.name.clone(),
            tool_type: ec.tool_type.clone(),
            dia_mm: r2(ec.dia_mm),
            reason: reason.replace("pocket geometry", "multi-boss exterior geometry"),
        });
    }

    // 12. Register synthetic open-stock perimeter contour covering the full stock block
    let stock_cont_name = format!("__mc_stock_L{}_{}", op.span.line, seq_id);
    let stock_cont = rect_evaluated_contour(
        &stock_cont_name,
        sb.x_min,
        sb.y_min,
        sb.x_max,
        sb.y_max,
        op.span,
    );
    synthetic_contours.push((stock_cont_name.clone(), stock_cont));

    let boss_names: Vec<String> = bosses.iter().map(|b| b.0.clone()).collect();
    let boss_label = boss_names.join(", ");
    let islands_val = EvalVal::List(
        boss_names
            .iter()
            .map(|n| EvalVal::Ident(n.clone()))
            .collect(),
    );
    let siblings_val = EvalVal::List(
        boss_names
            .iter()
            .map(|n| EvalVal::Str(n.clone()))
            .collect(),
    );
    let all_open = OpenEdges {
        pos_x: true,
        neg_x: true,
        pos_y: true,
        neg_y: true,
    };

    let strip_profile_only_fields = |target: &mut ExpandedOp| {
        for k in [
            "contour",
            "sides",
            "corner_rad",
            "radial_stock",
            "climb_only",
            "pattern",
            "lead_in",
            "lead_out",
            "finish_allowance",
            "helix_ramp",
        ] {
            target.fields.remove(k);
        }
    };

    let mut sub_ops: Vec<ExpandedOp> = Vec::new();
    let mut dispatched: Vec<MultiToolDispatchEntry> = Vec::new();
    let mut last_tool_name: Option<String> = None;

    for (step_i, em_step) in chosen_plan.endmill_steps.iter().enumerate() {
        let em = &candidates[em_step.tool_idx];
        let vol_pct = (em_step.delta_area_mm2 / rough_target_area_mm2 * 100.0).clamp(0.0, 100.0);
        let sub_kind = if step_i == 0 { "pocket" } else { "rest_pocket" };

        let mut em_op = clone_clean_base_op(op, sub_kind);
        strip_profile_only_fields(&mut em_op);
        em_op.fields.insert("tool".into(), EvalVal::Ident(em.name.clone()));
        em_op
            .fields
            .insert("boundary".into(), EvalVal::Ident(stock_cont_name.clone()));
        em_op.fields.insert("islands".into(), islands_val.clone());
        em_op.fields.insert("z_top".into(), EvalVal::Qty(Quantity::mm(r3(z_top))));
        em_op
            .fields
            .insert("z_bottom".into(), EvalVal::Qty(Quantity::mm(r3(z_bottom))));
        em_op.fields.remove("depth");
        em_op.fields.insert(
            "leave_wall".into(),
            EvalVal::Qty(Quantity::mm(r3(rough_leave_wall))),
        );
        em_op.fields.insert(
            "leave_floor".into(),
            EvalVal::Qty(Quantity::mm(r3(user_leave_floor))),
        );
        em_op
            .fields
            .insert("_mc_contour".into(), EvalVal::Str(boss_label.clone()));
        em_op
            .fields
            .insert("_mc_siblings".into(), siblings_val.clone());

        if let Some(ref prev_name) = last_tool_name {
            em_op
                .fields
                .insert("from_tool".into(), EvalVal::Ident(prev_name.clone()));
            em_op.fields.remove("strategy");
            em_op.fields.remove("open_sides");
            em_op.fields.remove("micro_lift");
            em_op.fields.remove("max_engagement");
            em_op.fields.remove("chip_thinning");
            em_op.fields.remove("comp_mode");
            em_op.fields.remove("plunge_feed");
            em_op.fields.remove("verify_size");
            em_op.fields.remove("in_process_probe");
        } else {
            em_op
                .fields
                .insert("open_sides".into(), open_edges_to_eval_val(all_open));
            em_op
                .fields
                .insert("strategy".into(), EvalVal::Ident("adaptive".into()));
        }

        let reason = if step_i == 0 {
            format!(
                "Primary open-stock HEM roughing around sibling bosses [{}] ({:.1}% volume)",
                boss_label, vol_pct
            )
        } else {
            format!(
                "Rest-clears inter-boss channels & corner cusps ({:.1}% area, {:.1} mm²)",
                vol_pct, em_step.delta_area_mm2
            )
        };

        sub_ops.push(em_op);
        last_tool_name = Some(em.name.clone());

        dispatched.push(MultiToolDispatchEntry {
            tool: em.name.clone(),
            tool_type: em.tool_type.clone(),
            dia_mm: r2(em.dia_mm),
            role: em_step.role.to_string(),
            volume_pct: r1(vol_pct),
            est_time_s: r1(em_step.est_time_s),
            reason,
        });
    }

    // 13. Optional per-boss clean wall finish passes (`finish: true`)
    let mut extra_finish_time_s = 0.0;
    let mut finish_tool_change_s = 0.0;
    if let Some(fin_idx) = finish_tool_idx {
        let fin = &candidates[fin_idx];
        let mut total_perim_mm = 0.0;
        for (bname, bop, _, bwpts, _) in &bosses {
            let mut fin_op = clone_clean_base_op(bop, "profile_outside");
            fin_op
                .fields
                .insert("tool".into(), EvalVal::Ident(fin.name.clone()));
            fin_op
                .fields
                .insert("contour".into(), EvalVal::Ident(bname.clone()));
            fin_op.fields.remove("boundary");
            fin_op.fields.remove("strategy");
            fin_op.fields.remove("chip_thinning");
            fin_op.fields.remove("step_over");
            fin_op.fields.remove("step_down");
            fin_op.fields.remove("speed");
            fin_op.fields.remove("feed");
            fin_op.fields.remove("radial_stock");
            fin_op
                .fields
                .insert("z_top".into(), EvalVal::Qty(Quantity::mm(r3(z_top))));
            fin_op
                .fields
                .insert("z_bottom".into(), EvalVal::Qty(Quantity::mm(r3(z_bottom))));
            fin_op.fields.remove("depth");
            fin_op
                .fields
                .insert("leave_wall".into(), EvalVal::Qty(Quantity::mm(0.0)));
            fin_op.fields.insert(
                "leave_floor".into(),
                EvalVal::Qty(Quantity::mm(r3(finish_leave_floor))),
            );
            fin_op
                .fields
                .insert("comp_mode".into(), EvalVal::Ident("wear".into()));
            fin_op
                .fields
                .insert("_mc_contour".into(), EvalVal::Str(bname.clone()));
            fin_op
                .fields
                .insert("_mc_siblings".into(), siblings_val.clone());

            total_perim_mm += contour_perimeter_mm(bwpts);
            sub_ops.push(fin_op);
        }

        let fin_time = estimate_finish_wall_time_s(fin, total_perim_mm, full_depth_mm, &phys_ctx);
        extra_finish_time_s = fin_time;
        if last_tool_name.as_deref() != Some(fin.name.as_str()) {
            finish_tool_change_s = TOOL_CHANGE_PENALTY_S;
        }
        dispatched.push(MultiToolDispatchEntry {
            tool: fin.name.clone(),
            tool_type: fin.tool_type.clone(),
            dia_mm: r2(fin.dia_mm),
            role: "finish_wall".to_string(),
            volume_pct: 0.0,
            est_time_s: r1(fin_time),
            reason: format!(
                "Full-depth wall finish pass on [{}] (leave_wall: 0mm, wear comp) clearing {:.2}mm allowance",
                boss_label, rough_leave_wall
            ),
        });
    }

    // 14. Normalize volume_pct and compute honest baseline timing
    let rough_pct_sum: f64 = dispatched
        .iter()
        .filter(|d| d.role != "finish_wall")
        .map(|d| d.volume_pct)
        .sum();
    if rough_pct_sum > 1e-3 && (rough_pct_sum - 100.0).abs() > 0.2 {
        for d in &mut dispatched {
            if d.role != "finish_wall" {
                d.volume_pct = r1((d.volume_pct / rough_pct_sum) * 100.0);
            }
        }
    }

    let est_total_time_s = r1(chosen_plan.total_time_s + extra_finish_time_s + finish_tool_change_s);
    let unique_rough_tools: usize = {
        let mut s = HashSet::new();
        for d in &dispatched {
            if d.role != "finish_wall" {
                s.insert(d.tool.as_str());
            }
        }
        s.len()
    };
    let est_single_tool_time_s = if unique_rough_tools <= 1 && finish_tool_change_s < 1e-3 {
        est_total_time_s
    } else {
        let smallest_rough_idx = finish_tool_idx
            .or_else(|| chosen_plan.endmill_steps.last().map(|s| s.tool_idx));
        match smallest_rough_idx {
            Some(idx) => {
                let single_rough = estimate_cut_time_s(
                    &candidates[idx],
                    rough_target_area_mm2,
                    cut_depth_mm,
                    true,
                    false,
                    &phys_ctx,
                );
                r1((single_rough + extra_finish_time_s).max(est_total_time_s))
            }
            None => est_total_time_s,
        }
    };
    let time_saved_s = r1((est_single_tool_time_s - est_total_time_s).max(0.0));

    let summary = MultiToolPlanSummary {
        source_line: op.span.line,
        setup_name: setup.title.clone(),
        step_title: op.step_title.clone(),
        boundary: boss_label,
        policy: policy.as_str().to_string(),
        depth_mm: r2(full_depth_mm),
        total_volume_cm3: r2(total_volume_cm3),
        dispatched,
        skipped,
        est_total_time_s,
        est_single_tool_time_s,
        time_saved_s,
    };

    Some((sub_ops, summary))
}

/// Greedily chain eligible solid endmills from largest to smallest over remaining uncovered area.
fn build_endmill_plan(
    candidates: &[CandidateTool],
    eligible_endmills: &[(usize, IntRegion, f64)],
    face_step: Option<(usize, f64, f64, IntRegion)>,
    rough_target_area_mm2: f64,
    cut_depth_mm: f64,
    is_open: bool,
    phys_ctx: &PhysicsContext,
) -> CandidatePlan {
    let mut cleared_so_far: IntRegion = face_step
        .as_ref()
        .map(|(_, _, _, reg)| reg.clone())
        .unwrap_or_default();
    let mut prev_tool_name: Option<String> = face_step
        .as_ref()
        .map(|(idx, _, _, _)| candidates[*idx].name.clone());

    let mut endmill_steps: Vec<EndmillChainStep> = Vec::new();
    let mut skipped_endmills: Vec<(usize, String)> = Vec::new();
    let mut cut_time_sum = face_step.as_ref().map_or(0.0, |(_, _, t, _)| *t);
    let mut tool_count: usize = usize::from(face_step.is_some());

    for &(em_idx, ref em_reach, _) in eligible_endmills {
        let em = &candidates[em_idx];
        let diff = if cleared_so_far.is_empty() {
            em_reach.clone()
        } else {
            diff_shapes(em_reach, &cleared_so_far)
        };
        let delta_area = region_area_mm2(&diff);
        let delta_pct = (delta_area / rough_target_area_mm2 * 100.0).clamp(0.0, 100.0);

        // Verify real radial cusp thickness >= MIN_REAL_CUSP_MM so tiny polygon chordal sagitta
        // around already-satisfied large corners (e.g. R12 with Ø12) never causes a false dispatch!
        let has_real_cusp = if cleared_so_far.is_empty() {
            delta_area >= 1.0
        } else if delta_area < 1.0 {
            false
        } else {
            let core = erode_region(&diff, MIN_REAL_CUSP_MM);
            region_area_mm2(&core) > 0.05
        };

        let meaningful = has_real_cusp && (delta_area >= 1.0 || delta_pct >= 0.5);
        if !meaningful {
            let prev = prev_tool_name.as_deref().unwrap_or("larger tool");
            skipped_endmills.push((
                em_idx,
                format!("Larger tool '{prev}' already reaches 100% of pocket geometry"),
            ));
            continue;
        }

        let is_first_em = endmill_steps.is_empty();
        let is_rest = !is_first_em;
        let role = if is_first_em { "hem_rough" } else { "rest_rough" };
        let est_t = estimate_cut_time_s(
            em,
            delta_area,
            cut_depth_mm,
            is_open && is_first_em,
            is_rest,
            phys_ctx,
        );
        let reason = if face_step.is_some() && is_first_em {
            format!(
                "Clears {:.1}% remainder along walls & corners left by face mill",
                delta_pct
            )
        } else if is_first_em {
            format!(
                "Primary bulk clearing ({:.1}% of pocket volume)",
                delta_pct
            )
        } else {
            format!(
                "Rest-clears tight corners / narrow zones ({:.1}% area, {:.1} mm²)",
                delta_pct, delta_area
            )
        };

        endmill_steps.push(EndmillChainStep {
            tool_idx: em_idx,
            role,
            delta_area_mm2: delta_area,
            est_time_s: est_t,
            reason,
        });
        cleared_so_far = union_shapes(&cleared_so_far, em_reach);
        prev_tool_name = Some(em.name.clone());
        cut_time_sum += est_t;
        tool_count += 1;
    }

    let tool_changes = tool_count.saturating_sub(1);
    let total_time_s = cut_time_sum + (tool_changes as f64) * TOOL_CHANGE_PENALTY_S;

    CandidatePlan {
        face_step,
        endmill_steps,
        skipped_endmills,
        total_time_s,
    }
}

// ============================================================================
// Exact 2D Morphological Opening (`i_overlay` via `exact_geom2d`)
// ============================================================================

/// Exact 2D boundary stroke of radius `dist_mm` around all outer & hole contours of `region`.
fn stroke_region_boundary(region: &IntRegion, dist_mm: f64) -> IntRegion {
    if region.is_empty() || dist_mm <= 1e-4 {
        return Vec::new();
    }
    let mut capsules: Vec<IntPath> = Vec::new();
    for shape in region {
        for contour in shape {
            let n = contour.len();
            if n < 2 {
                continue;
            }
            for i in 0..n {
                let a = pt_to_mm(contour[i]);
                let b = pt_to_mm(contour[(i + 1) % n]);
                let cap = swept_capsule_tol(a[0], a[1], b[0], b[1], dist_mm, MORPH_CHORD_TOL_MM);
                if cap.len() >= 3 {
                    capsules.push(cap);
                }
            }
        }
    }
    union_contours(&capsules)
}

/// Exact morphological erosion: `Erode(A, d) = A \ Stroke(∂A, d)`.
pub(crate) fn erode_region(region: &IntRegion, dist_mm: f64) -> IntRegion {
    if region.is_empty() || dist_mm <= 1e-4 {
        return region.clone();
    }
    let stroke = stroke_region_boundary(region, dist_mm);
    if stroke.is_empty() {
        return region.clone();
    }
    diff_shapes(region, &stroke)
}

/// Exact morphological dilation: `Dilate(A, d) = A ∪ Stroke(∂A, d)`.
pub(crate) fn dilate_region(region: &IntRegion, dist_mm: f64) -> IntRegion {
    if region.is_empty() || dist_mm <= 1e-4 {
        return region.clone();
    }
    let stroke = stroke_region_boundary(region, dist_mm);
    if stroke.is_empty() {
        return region.clone();
    }
    union_shapes(region, &stroke)
}

/// Exact reachable region for a circular cutter of radius `tool_r` staying at least `wall_margin`
/// clear of every closed wall/island of `open_ext`:
/// `Reachable = Dilate(Erode(open_ext, tool_r + wall_margin), tool_r) ∩ target_p`.
fn compute_reachable_region(
    target_p: &IntRegion,
    open_ext: &IntRegion,
    tool_r: f64,
    wall_margin: f64,
) -> IntRegion {
    let centers = erode_region(open_ext, tool_r + wall_margin);
    if region_area_mm2(&centers) < 1e-4 {
        return Vec::new();
    }
    let swept = dilate_region(&centers, tool_r);
    intersect_shapes(&swept, target_p)
}

/// Extend ONLY open stock edges of `boundary_world_pts` outward by `ext_mm`, then subtract `islands`.
fn build_open_extended_region(
    boundary_world_pts: &[(f64, f64)],
    boundary_region: &IntRegion,
    islands_region: &IntRegion,
    stock_box: Option<StockBox2D>,
    open: OpenEdges,
    ext_mm: f64,
) -> IntRegion {
    let mut base = boundary_region.clone();
    if open.any() {
        if let (Some(sb), Some((pbx0, pbx1, pby0, pby1))) =
            (stock_box, polygon_bounds(boundary_world_pts))
        {
            let ref_x_min = sb.x_min.max(pbx0);
            let ref_x_max = sb.x_max.min(pbx1);
            let ref_y_min = sb.y_min.max(pby0);
            let ref_y_max = sb.y_max.min(pby1);

            let mut extras: Vec<IntRegion> = vec![boundary_region.clone()];
            let n = boundary_world_pts.len();
            for i in 0..n {
                let a = boundary_world_pts[i];
                let b = boundary_world_pts[(i + 1) % n];
                if open.neg_x
                    && a.0 <= ref_x_min + OPEN_FACE_TOL_MM
                    && b.0 <= ref_x_min + OPEN_FACE_TOL_MM
                {
                    let x_out = a.0.min(b.0).min(sb.x_min) - ext_mm;
                    let quad = contour_from_mm(&[a, b, (x_out, b.1), (x_out, a.1)]);
                    if !quad.is_empty() {
                        extras.push(region_from_contour(quad));
                    }
                } else if open.pos_x
                    && a.0 >= ref_x_max - OPEN_FACE_TOL_MM
                    && b.0 >= ref_x_max - OPEN_FACE_TOL_MM
                {
                    let x_out = a.0.max(b.0).max(sb.x_max) + ext_mm;
                    let quad = contour_from_mm(&[a, b, (x_out, b.1), (x_out, a.1)]);
                    if !quad.is_empty() {
                        extras.push(region_from_contour(quad));
                    }
                } else if open.neg_y
                    && a.1 <= ref_y_min + OPEN_FACE_TOL_MM
                    && b.1 <= ref_y_min + OPEN_FACE_TOL_MM
                {
                    let y_out = a.1.min(b.1).min(sb.y_min) - ext_mm;
                    let quad = contour_from_mm(&[a, b, (b.0, y_out), (a.0, y_out)]);
                    if !quad.is_empty() {
                        extras.push(region_from_contour(quad));
                    }
                } else if open.pos_y
                    && a.1 >= ref_y_max - OPEN_FACE_TOL_MM
                    && b.1 >= ref_y_max - OPEN_FACE_TOL_MM
                {
                    let y_out = a.1.max(b.1).max(sb.y_max) + ext_mm;
                    let quad = contour_from_mm(&[a, b, (b.0, y_out), (a.0, y_out)]);
                    if !quad.is_empty() {
                        extras.push(region_from_contour(quad));
                    }
                }
            }

            // Fill adjacent open-corner quadrants (e.g. +X & -Y open corner) so rounded open
            // corners on rect contours merge seamlessly into open air without pinching the face mill.
            let corner_pad = 6.0_f64;
            if open.neg_x && open.neg_y {
                extras.push(rect_region(
                    sb.x_min - ext_mm,
                    sb.y_min - ext_mm,
                    ref_x_min + corner_pad,
                    ref_y_min + corner_pad,
                ));
            }
            if open.pos_x && open.neg_y {
                extras.push(rect_region(
                    ref_x_max - corner_pad,
                    sb.y_min - ext_mm,
                    sb.x_max + ext_mm,
                    ref_y_min + corner_pad,
                ));
            }
            if open.pos_x && open.pos_y {
                extras.push(rect_region(
                    ref_x_max - corner_pad,
                    ref_y_max - corner_pad,
                    sb.x_max + ext_mm,
                    sb.y_max + ext_mm,
                ));
            }
            if open.neg_x && open.pos_y {
                extras.push(rect_region(
                    sb.x_min - ext_mm,
                    ref_y_max - corner_pad,
                    ref_x_min + corner_pad,
                    sb.y_max + ext_mm,
                ));
            }

            base = union_many_shapes(&extras);
        }
    }

    if islands_region.is_empty() {
        simplify_region(&base)
    } else {
        diff_shapes(&base, islands_region)
    }
}

/// Build the synthetic safe contour `__mt_face_L{line}` for an indexable face mill's open plateau.
#[allow(clippy::too_many_arguments)]
fn build_face_plateau_contour(
    name: &str,
    fm_reachable: &IntRegion,
    boundary_world_pts: &[(f64, f64)],
    islands_region: &IntRegion,
    stock_box: Option<StockBox2D>,
    fm_open: OpenEdges,
    wall_margin_mm: f64,
    span: SourceSpan,
) -> Option<EvaluatedContour> {
    // Fast clean path: if there are NO islands and boundary is axis-aligned rectangular within
    // stock bounds, emit a crisp axis-aligned rect inset by `wall_margin_mm` on closed walls only.
    if islands_region.is_empty() {
        if let Some((bx0, bx1, by0, by1)) = polygon_bounds(boundary_world_pts) {
            let rect_area = (bx1 - bx0) * (by1 - by0);
            let poly_area = region_area_mm2(&region_from_contour(contour_from_mm(boundary_world_pts)));
            if rect_area > 1.0 && (poly_area / rect_area) > 0.96 {
                let x0 = if fm_open.neg_x {
                    stock_box.map_or(bx0, |s| bx0.min(s.x_min))
                } else {
                    bx0 + wall_margin_mm
                };
                let x1 = if fm_open.pos_x {
                    stock_box.map_or(bx1, |s| bx1.max(s.x_max))
                } else {
                    bx1 - wall_margin_mm
                };
                let y0 = if fm_open.neg_y {
                    stock_box.map_or(by0, |s| by0.min(s.y_min))
                } else {
                    by0 + wall_margin_mm
                };
                let y1 = if fm_open.pos_y {
                    stock_box.map_or(by1, |s| by1.max(s.y_max))
                } else {
                    by1 - wall_margin_mm
                };
                if x1 > x0 + 1.0 && y1 > y0 + 1.0 {
                    return Some(rect_evaluated_contour(name, x0, y0, x1, y1, span));
                }
            }
        }
    }

    // General path (L-shape, concave polygon, or pocket with islands): extract largest simple
    // outer polygon from `fm_reachable` (which already excludes all islands and narrow bays!).
    let best_outer = fm_reachable
        .iter()
        .filter_map(|shape| {
            let outer = shape.first()?;
            if outer.len() < 3 {
                return None;
            }
            let area = region_area_mm2(&vec![vec![outer.clone()]]);
            Some((area, outer))
        })
        .max_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, outer)| outer)?;

    // Simplify dense arc vertices gently (keep <= 120 vertices, >= 0.05mm apart)
    let raw_pts: Vec<(f64, f64)> = best_outer
        .iter()
        .map(|&p| {
            let m = pt_to_mm(p);
            (r3(m[0]), r3(m[1]))
        })
        .collect();
    let pts = dedup_ring(&raw_pts, 0.05);
    if pts.len() < 3 {
        return None;
    }

    // Check bbox is meaningful
    let _ = region_bbox(fm_reachable)?;

    let pt_vals: Vec<EvalVal> = pts
        .into_iter()
        .map(|(x, y)| EvalVal::Tuple(vec![EvalVal::Qty(Quantity::mm(x)), EvalVal::Qty(Quantity::mm(y))]))
        .collect();
    let mut fields = HashMap::new();
    fields.insert("points".into(), EvalVal::List(pt_vals));
    Some(EvaluatedContour {
        name: name.to_string(),
        items: vec![EvaluatedContourItem {
            kind: "polygon".into(),
            fields,
        }],
        span,
    })
}

fn rect_evaluated_contour(
    name: &str,
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    span: SourceSpan,
) -> EvaluatedContour {
    let cx = r3(0.5 * (x0 + x1));
    let cy = r3(0.5 * (y0 + y1));
    let w = r3((x1 - x0).abs().max(0.5));
    let h = r3((y1 - y0).abs().max(0.5));
    let mut fields = HashMap::new();
    fields.insert(
        "center".into(),
        EvalVal::Tuple(vec![
            EvalVal::Qty(Quantity::mm(cx)),
            EvalVal::Qty(Quantity::mm(cy)),
        ]),
    );
    fields.insert(
        "size".into(),
        EvalVal::Tuple(vec![
            EvalVal::Qty(Quantity::mm(w)),
            EvalVal::Qty(Quantity::mm(h)),
        ]),
    );
    EvaluatedContour {
        name: name.to_string(),
        items: vec![EvaluatedContourItem {
            kind: "rect".into(),
            fields,
        }],
        span,
    }
}

/// High-resolution world-space tessellation of `EvaluatedContour` (24 segments per 90° corner
/// so R4 vs R12 corner radii are resolved to < 7 µm precision during morphological opening).
fn high_res_contour_world_pts(cont: &EvaluatedContour, tf: &Transform2D) -> Option<Vec<(f64, f64)>> {
    const CORNER_SEGS: usize = 24;
    if cont.items.len() == 1 && cont.items[0].kind == "rect" {
        let it = &cont.items[0];
        let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
        let (w, h) = tuple_xy(it.fields.get("size")).unwrap_or((40.0, 40.0));
        let hx = (w * 0.5).max(0.1);
        let hy = (h * 0.5).max(0.1);
        let cr = q_mm(it.fields.get("corner_rad"))
            .unwrap_or(0.0)
            .clamp(0.0, (hx.min(hy) - 0.01).max(0.0));
        let ang_deg = q_angle_deg(it.fields.get("angle")).unwrap_or(0.0);
        let (sa, ca) = ang_deg.to_radians().sin_cos();
        let rot = |lx: f64, ly: f64| -> (f64, f64) {
            let rx = cx + (lx - cx) * ca - (ly - cy) * sa;
            let ry = cy + (lx - cx) * sa + (ly - cy) * ca;
            tf.apply_xy(rx, ry)
        };
        let local_pts: Vec<(f64, f64)> = if cr > 0.05 {
            let corners = [
                (cx + hx - cr, cy - hy + cr, -PI * 0.5, 0.0),
                (cx + hx - cr, cy + hy - cr, 0.0, PI * 0.5),
                (cx - hx + cr, cy + hy - cr, PI * 0.5, PI),
                (cx - hx + cr, cy - hy + cr, PI, 1.5 * PI),
            ];
            let mut p = Vec::with_capacity(4 * (CORNER_SEGS + 1));
            for (acx, acy, a0, a1) in corners {
                for s in 0..=CORNER_SEGS {
                    let a = a0 + (a1 - a0) * (s as f64) / (CORNER_SEGS as f64);
                    p.push((acx + cr * a.cos(), acy + cr * a.sin()));
                }
            }
            dedup_ring(&p, 1e-5)
        } else {
            vec![
                (cx - hx, cy - hy),
                (cx + hx, cy - hy),
                (cx + hx, cy + hy),
                (cx - hx, cy + hy),
            ]
        };
        return Some(local_pts.into_iter().map(|(x, y)| rot(x, y)).collect());
    }
    if cont.items.len() == 1 && matches!(cont.items[0].kind.as_str(), "polygon" | "polyline") {
        let it = &cont.items[0];
        let raw_pts = it
            .fields
            .get("points")
            .or_else(|| it.fields.get("vertices"));
        let verts = parse_eval_vertices(raw_pts, it.fields.get("bulges"));
        if verts.len() >= 3 {
            let pts = tessellate_loop(&verts, 20);
            if pts.len() >= 3 {
                return Some(pts.into_iter().map(|(x, y)| tf.apply_xy(x, y)).collect());
            }
        }
    }
    let poly = contour_to_polygon(cont)?;
    if poly.len() < 3 {
        return None;
    }
    Some(poly.into_iter().map(|(x, y)| tf.apply_xy(x, y)).collect())
}

// ============================================================================
// Physics-Coupled MRR & Cycle-Time Estimator
// ============================================================================

struct PhysicsContext {
    material: String,
    mech_name: String,
    kc11: f64,
    work_hardening: bool,
    env: turning_geom::MaterialCuttingEnvelope,
    machine_power_kw: f64,
    max_rpm: f64,
    is_tsc_op: bool,
}

impl PhysicsContext {
    fn new(
        prog: &ExpandedProgram,
        setup: &ExpandedSetup,
        op: &ExpandedOp,
        machine: Option<&MachineProfile>,
    ) -> Self {
        let mech = turning_geom::material_mechanics(&prog.material);
        let env = turning_geom::material_cutting_envelope(&prog.material);
        let machine_power_kw = q_count(prog.machine.get("spindle_power_kw"))
            .unwrap_or_else(|| machine.map(|m| m.rated_spindle_power_kw()).unwrap_or(15.0))
            .max(1.5);
        let machine_max_rpm = machine
            .map(|m| m.kinematics.max_spindle_rpm as f64)
            .filter(|&r| r > 100.0)
            .unwrap_or(12000.0);
        let max_rpm = q_rpm(setup.safety.get("max_spindle"))
            .unwrap_or(machine_max_rpm)
            .min(machine_max_rpm);
        let is_tsc_op = process_health::is_tsc_coolant(op, None);
        Self {
            material: prog.material.clone(),
            mech_name: mech.name.to_string(),
            kc11: mech.specific_cutting_force_n_mm2.max(500.0),
            work_hardening: env.work_hardening,
            env,
            machine_power_kw,
            max_rpm,
            is_tsc_op,
        }
    }
}

fn choose_face_mill_step_down(cand: &CandidateTool, cut_depth_mm: f64, ctx: &PhysicsContext) -> f64 {
    let (ap_min, mut ap_max) =
        process_health::mill_ap_window_for(&ctx.material, "face_mill", cand.dia_mm);
    if let Some(max_doc) = q_mm(cand.raw.get("max_doc")) {
        ap_max = ap_max.min(max_doc).max(0.2);
    }
    ap_max = ap_max.min(cand.flute_len_mm.max(0.5)).max(ap_min.min(ap_max));
    let target = ap_min + (ap_max - ap_min) * 0.78;
    if cut_depth_mm <= ap_max + 1e-4 {
        cut_depth_mm.max(0.2)
    } else {
        let n_z = (cut_depth_mm / target.max(0.3)).ceil().max(1.0);
        (cut_depth_mm / n_z).clamp(ap_min.min(ap_max), ap_max)
    }
}

/// Estimate real cutting time (seconds) for `cand` removing `area_mm2 × cut_depth_mm`.
fn estimate_cut_time_s(
    cand: &CandidateTool,
    area_mm2: f64,
    cut_depth_mm: f64,
    is_open: bool,
    is_rest: bool,
    ctx: &PhysicsContext,
) -> f64 {
    if area_mm2 <= 1e-3 || cut_depth_mm <= 1e-3 {
        return 0.0;
    }
    let is_tsc = ctx.is_tsc_op
        || matches!(
            cand.raw.get("coolant_type").and_then(EvalVal::as_str),
            Some("tsc" | "through_spindle")
        );

    let op_kind_phys = if cand.is_face_mill {
        "face_mill"
    } else if is_rest {
        "rest_pocket"
    } else {
        "pocket"
    };

    let (vc_min, vc_max) =
        process_health::mill_vc_window_for(&ctx.material, op_kind_phys, Some(&cand.raw), is_tsc);
    let vc_frac = if cand.is_face_mill { 0.65 } else { 0.50 };
    let mut vc = vc_min + (vc_max - vc_min) * vc_frac;
    if let Some(lo) = q_sfm_or_mmin(cand.raw.get("vc_min")) {
        vc = vc.max(lo);
    }
    if let Some(hi) = q_sfm_or_mmin(cand.raw.get("vc_max")) {
        vc = vc.min(hi);
    }
    let rpm = ((1000.0 * vc) / (PI * cand.dia_mm.max(0.5))).clamp(150.0, ctx.max_rpm);

    let fz_bounds = turning_geom::milling_chip_load_bounds_for_envelope(
        &ctx.env,
        op_kind_phys,
        &cand.tool_type,
        cand.dia_mm,
    );
    let fz_frac = if cand.is_face_mill { 0.65 } else { 0.45 };
    let mut fz = fz_bounds.opt_min + (fz_bounds.opt_max - fz_bounds.opt_min) * fz_frac;
    if let Some(mfz) = q_mm(cand.raw.get("max_fz")) {
        fz = fz.min(mfz);
    }
    fz = fz.max(0.008);

    let max_feed = q_feed(cand.raw.get("max_feed")).unwrap_or(6000.0);

    let (ap_eff, ae_mm, rct, overhead) = if cand.is_face_mill {
        let ap = choose_face_mill_step_down(cand, cut_depth_mm, ctx);
        let so_pct = q_pct_or_mm_to_pct(cand.raw.get("max_step_over"), cand.dia_mm)
            .map(|m| m.min(70.0))
            .unwrap_or(70.0)
            .clamp(30.0, 75.0);
        let ae = cand.dia_mm * (so_pct / 100.0);
        (ap, ae, 1.0, 1.18)
    } else if is_rest {
        let (ap_min, mut ap_max) =
            process_health::mill_ap_window_for(&ctx.material, "rest_pocket", cand.dia_mm);
        ap_max = ap_max.min(cand.flute_len_mm * 0.85).max(ap_min.min(ap_max));
        if let Some(md) = q_mm(cand.raw.get("max_doc")) {
            ap_max = ap_max.min(md);
        }
        let target_ap = (ap_min + ap_max) * 0.5;
        let n_z = (cut_depth_mm / target_ap.max(0.25)).ceil().max(1.0);
        let ap = (cut_depth_mm / n_z).min(ap_max);
        let ae = cand.dia_mm * if ctx.work_hardening { 0.25 } else { 0.35 };
        (ap, ae, 1.0, 1.45)
    } else {
        let is_hem = is_open || cut_depth_mm >= cand.dia_mm * 1.5 || ctx.work_hardening;
        let stickout_ld = (cand.reach_mm / cand.dia_mm.max(0.5)).max(1.0);
        let ld_derate = if stickout_ld > 2.5 {
            (2.5 / stickout_ld).clamp(0.55, 1.0)
        } else {
            1.0
        };
        if is_hem {
            let ae_frac = if ctx.work_hardening {
                0.12
            } else if ctx.mech_name.contains("Steel") || ctx.mech_name.contains("Iron") {
                0.14
            } else {
                0.18
            };
            let ae = cand.dia_mm * ae_frac;
            let rct = compute_rct_factor(ae, cand.dia_mm);
            let mut ap_cap = (cand.flute_len_mm * 0.85)
                .min(cand.dia_mm * if is_open { 1.6 } else { 1.15 })
                * ld_derate;
            if let Some(md) = q_mm(cand.raw.get("max_doc")) {
                ap_cap = ap_cap.min(md);
            }
            ap_cap = ap_cap.max(0.5);
            let n_z = (cut_depth_mm / ap_cap).ceil().max(1.0);
            let ap = (cut_depth_mm / n_z).min(ap_cap);
            (ap, ae, rct, 1.32)
        } else {
            let (ap_min, mut ap_max) =
                process_health::mill_ap_window_for(&ctx.material, "pocket", cand.dia_mm);
            ap_max = (ap_max * ld_derate)
                .min(cand.flute_len_mm * 0.85)
                .max(ap_min.min(ap_max));
            if let Some(md) = q_mm(cand.raw.get("max_doc")) {
                ap_max = ap_max.min(md);
            }
            let target_ap = (ap_min + ap_max) * 0.55;
            let n_z = (cut_depth_mm / target_ap.max(0.3)).ceil().max(1.0);
            let ap = (cut_depth_mm / n_z).min(ap_max);
            let ae = cand.dia_mm * if ctx.mech_name.contains("Steel") { 0.35 } else { 0.45 };
            (ap, ae, 1.0, 1.22)
        }
    };

    let feed_mm_min = (rpm * cand.flutes * fz * rct).clamp(40.0, max_feed);
    let raw_mrr_cm3_min = (ap_eff * ae_mm * feed_mm_min) / 1000.0;
    // Cap MRR by 75% of available spindle power (`P_kW ≈ MRR_cm3_min * kc11 / 60_000`)
    let power_mrr_cap = (ctx.machine_power_kw * 0.75 * 60_000.0) / ctx.kc11;
    let mrr_cm3_min = raw_mrr_cm3_min.min(power_mrr_cap).max(0.2);

    let vol_cm3 = (area_mm2 * cut_depth_mm) / 1000.0;
    let base_s = (vol_cm3 / mrr_cm3_min) * 60.0 * overhead;
    if is_rest {
        let z_levels = (cut_depth_mm / ap_eff.max(0.3)).ceil().max(1.0);
        base_s + z_levels * 1.5
    } else {
        base_s
    }
}

fn estimate_finish_wall_time_s(
    cand: &CandidateTool,
    perim_mm: f64,
    full_depth_mm: f64,
    ctx: &PhysicsContext,
) -> f64 {
    let (vc_min, vc_max) = process_health::mill_vc_window_for(
        &ctx.material,
        "profile_inside",
        Some(&cand.raw),
        ctx.is_tsc_op,
    );
    let vc = vc_min + (vc_max - vc_min) * 0.65;
    let rpm = ((1000.0 * vc) / (PI * cand.dia_mm.max(0.5))).clamp(200.0, ctx.max_rpm);
    let fz_bounds = turning_geom::milling_chip_load_bounds_for_envelope(
        &ctx.env,
        "profile_inside",
        &cand.tool_type,
        cand.dia_mm,
    );
    let fz = fz_bounds.opt_min + (fz_bounds.opt_max - fz_bounds.opt_min) * 0.35;
    let feed = (rpm * cand.flutes * fz.max(0.01)).clamp(60.0, 4000.0);
    let ap_max = (cand.flute_len_mm * 0.90).min(cand.dia_mm * 2.2).max(1.0);
    let n_z = (full_depth_mm / ap_max).ceil().max(1.0);
    ((perim_mm * n_z) / feed) * 60.0 * 1.25 + 2.0
}

// ============================================================================
// Small Utility Helpers
// ============================================================================

fn clone_clean_base_op(op: &ExpandedOp, new_kind: &str) -> ExpandedOp {
    let mut cloned = op.clone();
    cloned.kind = new_kind.to_string();
    cloned.fields.remove("tools");
    cloned.fields.remove("optimize");
    cloned.fields.remove("finish");
    cloned.fields.remove("tool");
    cloned.fields.remove("leave_stock");
    cloned.fields.remove("_mt_invalid");
    // Strip single-tool cutting params if not explicitly meaningful across heterogeneous tools
    // (keep user's `coolant`, `stages`, `skip_stages`, `datum_tag`, `datum_tags`!)
    cloned
}

fn open_edges_to_eval_val(open: OpenEdges) -> EvalVal {
    let mut list = Vec::new();
    if open.pos_x {
        list.push(EvalVal::Str("+x".into()));
    }
    if open.neg_x {
        list.push(EvalVal::Str("-x".into()));
    }
    if open.pos_y {
        list.push(EvalVal::Str("+y".into()));
    }
    if open.neg_y {
        list.push(EvalVal::Str("-y".into()));
    }
    if list.is_empty() {
        EvalVal::Ident("none".into())
    } else {
        EvalVal::List(list)
    }
}

fn contour_perimeter_mm(pts: &[(f64, f64)]) -> f64 {
    let n = pts.len();
    if n < 2 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        sum += (b.0 - a.0).hypot(b.1 - a.1);
    }
    sum
}

fn tuple_xy(v: Option<&EvalVal>) -> Option<(f64, f64)> {
    let EvalVal::Tuple(items) = v? else {
        return None;
    };
    if items.len() < 2 {
        return None;
    }
    Some((items[0].as_qty()?.value, items[1].as_qty()?.value))
}

fn q_mm(v: Option<&EvalVal>) -> Option<f64> {
    let q = v?.as_qty()?;
    matches!(q.dimension, Dimension::Length | Dimension::Diameter).then_some(q.value)
}

fn q_count(v: Option<&EvalVal>) -> Option<f64> {
    let q = v?.as_qty()?;
    matches!(q.dimension, Dimension::Count).then_some(q.value)
}

fn q_rpm(v: Option<&EvalVal>) -> Option<f64> {
    let q = v?.as_qty()?;
    matches!(q.dimension, Dimension::SpindleSpeed | Dimension::Count).then_some(q.value)
}

fn q_sfm_or_mmin(v: Option<&EvalVal>) -> Option<f64> {
    let q = v?.as_qty()?;
    matches!(q.dimension, Dimension::SurfaceSpeed | Dimension::Count).then_some(q.value)
}

fn q_feed(v: Option<&EvalVal>) -> Option<f64> {
    let q = v?.as_qty()?;
    matches!(q.dimension, Dimension::FeedPerMin | Dimension::Count).then_some(q.value)
}

fn q_angle_deg(v: Option<&EvalVal>) -> Option<f64> {
    let q = v?.as_qty()?;
    matches!(q.dimension, Dimension::Angle | Dimension::Count).then_some(q.value)
}

fn q_pct_or_mm_to_pct(v: Option<&EvalVal>, tdia: f64) -> Option<f64> {
    let q = v?.as_qty()?;
    match q.dimension {
        Dimension::Percent => Some(q.value),
        Dimension::Length if tdia > 0.5 => Some((q.value / tdia) * 100.0),
        _ => None,
    }
}

#[inline]
fn r1(v: f64) -> f64 {
    (v * 10.0).round() / 10.0
}

#[inline]
fn r2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

#[inline]
fn r3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

/// Helper used by validator to confirm whether an `open_sides` field on a multi-tool op is valid.
#[allow(dead_code)]
pub(crate) fn validate_open_sides_field(op: &ExpandedOp) -> Result<OpenSidesSpec, String> {
    parse_open_sides(op.fields.get("open_sides"))
}

// ============================================================================
// ClearNC #83 & #84: Automatic Drill-then-Enlarge (Bores) & Entry Pilot (Slots)
// ============================================================================

/// Minimum bore depth (mm) required to consider automatic drill-then-enlarge (#83).
const BORE_MIN_PILOT_DEPTH_MM: f64 = 5.0;
/// Strict blind flat-bottom tip clearance above `z_bottom` (mm): >= 0.20mm guaranteed.
const BLIND_FLAT_BOTTOM_TIP_GUARD_MM: f64 = 0.25;
/// Narrow closed slot ratio threshold (`tool_dia > 0.70 * slot_width`) for #84.
const NARROW_SLOT_TOOL_RATIO: f64 = 0.70;
/// Minimum pilot wall clearance per side (mm) for narrow closed slot entry pilot (#84).
const SLOT_PILOT_WALL_CLEAR_PER_SIDE_MM: f64 = 0.25;

#[derive(Debug, Clone)]
struct PriorHoleRecord {
    x: f64,
    y: f64,
    dia_mm: f64,
    z_bot: f64,
    is_spot: bool,
}

fn record_prior_holes(
    prog: &ExpandedProgram,
    op: &ExpandedOp,
    out: &mut Vec<PriorHoleRecord>,
) {
    if !matches!(
        op.kind.as_str(),
        "spot_drill" | "center_drill" | "drill" | "bore" | "circle_mill"
    ) {
        return;
    }
    let pts = crate::validator::resolve_op_points(op, prog);
    if pts.is_empty() {
        return;
    }
    let is_spot = matches!(op.kind.as_str(), "spot_drill" | "center_drill");
    let tool = op
        .fields
        .get("tool")
        .and_then(EvalVal::as_str)
        .and_then(|tn| prog.tools.get(tn));
    let tool_dia = tool
        .and_then(|t| q_mm(t.get("dia")))
        .unwrap_or(0.0);
    let hole_dia = if matches!(op.kind.as_str(), "bore" | "circle_mill") {
        q_mm(op.fields.get("dia")).unwrap_or(tool_dia)
    } else {
        tool_dia
    };
    let z_top = q_mm(op.fields.get("z_top")).unwrap_or(0.0) + op.transform.dz;
    let z_bot = q_mm(op.fields.get("z_bottom"))
        .map(|zb| zb + op.transform.dz)
        .or_else(|| q_mm(op.fields.get("depth")).map(|d| z_top - d.abs()))
        .unwrap_or(z_top);
    for (x, y) in pts {
        out.push(PriorHoleRecord {
            x,
            y,
            dia_mm: hole_dia,
            z_bot,
            is_spot,
        });
    }
}

/// Returns the smallest coaxial prior pilot diameter covering ALL `pts` down near `z_bottom`.
fn existing_coaxial_pilot_dia(
    prior_holes: &[PriorHoleRecord],
    pts: &[(f64, f64)],
    min_dia_mm: f64,
    z_top_world: f64,
    z_bot_world: f64,
) -> Option<f64> {
    if pts.is_empty() {
        return None;
    }
    let depth = (z_top_world - z_bot_world).abs().max(0.1);
    let mut min_covering: Option<f64> = None;
    for &(px, py) in pts {
        let best_at_pt = prior_holes
            .iter()
            .filter(|h| {
                !h.is_spot
                    && (h.x - px).hypot(h.y - py) <= 0.25
                    && h.dia_mm >= min_dia_mm - 1e-4
                    && (z_top_world - h.z_bot) >= (depth * 0.55).max(3.0)
            })
            .map(|h| h.dia_mm)
            .reduce(f64::max)?;
        min_covering = Some(min_covering.map_or(best_at_pt, |cur| cur.min(best_at_pt)));
    }
    min_covering
}

fn all_pts_already_spotted(prior_holes: &[PriorHoleRecord], pts: &[(f64, f64)]) -> bool {
    !pts.is_empty()
        && pts.iter().all(|&(px, py)| {
            prior_holes
                .iter()
                .any(|h| h.is_spot && (h.x - px).hypot(h.y - py) <= 0.25)
        })
}

struct DrillClearanceContext {
    stock_bot_z: Option<f64>,
    parallels_top_z: Option<f64>,
    hard_max_tip_z: Option<f64>,
    under_supports: Vec<crate::workholding_stages::UnderSupportBox>,
    multistage_cfg: Option<crate::workholding_stages::StageConfig>,
    op_stage_filter: Option<crate::workholding_stages::OpStageFilter>,
}

impl DrillClearanceContext {
    fn from_setup(prog: &ExpandedProgram, setup: &ExpandedSetup, op: &ExpandedOp) -> Self {
        let part_thickness = q_mm(setup.workholding.get("part_thickness"));
        let stock_h_opt = part_thickness.or_else(|| {
            if let Some(EvalVal::Tuple(v)) = prog.stock.get("size") {
                v.get(2).and_then(EvalVal::as_qty).map(|q| q.value)
            } else {
                q_mm(prog.stock.get("length"))
            }
        });
        let stock_bot_z = stock_h_opt.filter(|&h| h > 0.5).map(|h| -h);
        let parallels_top_z = q_mm(setup.workholding.get("parallels_top_z"));
        let hard_max_tip_z = q_mm(op.fields.get("max_drill_tip_z"))
            .or_else(|| q_mm(setup.safety.get("max_drill_tip_z")));
        let under_supports = crate::workholding_stages::extract_under_supports(prog, setup);
        let multistage_cfg = crate::workholding_stages::extract_stage_config_for_setup(setup);
        let op_stage_filter = multistage_cfg
            .as_ref()
            .map(|cfg| crate::workholding_stages::parse_op_stage_filter(op, cfg).0);
        Self {
            stock_bot_z,
            parallels_top_z,
            hard_max_tip_z,
            under_supports,
            multistage_cfg,
            op_stage_filter,
        }
    }

    fn is_through(&self, z_bottom_world: f64) -> bool {
        self.stock_bot_z
            .is_some_and(|sbz| z_bottom_world <= sbz + 0.05)
    }
}

#[derive(Debug, Clone)]
struct GuardedPilotDepth {
    /// Local depth below `z_top` programmed with `depth_ref: tip`.
    pilot_depth_mm: f64,
    /// World Z of the drill point tip (`z_top_world - pilot_depth_mm`).
    tip_z_world: f64,
    /// World Z of the full-diameter cylindrical shoulder (`tip_z_world + cone_mm`).
    full_dia_z_world: f64,
    /// Exact volume removed per single hole (mm³).
    volume_mm3_per_hole: f64,
    /// True when an active under-support box overlapped at least one drill coordinate in XY.
    hit_under_support: bool,
    /// Guard summary tag for machinist transparency.
    guard_note: String,
}

#[allow(clippy::too_many_arguments)]
fn compute_guarded_pilot_depth(
    d_pilot: f64,
    tip_angle_deg: f64,
    is_udrill: bool,
    pts: &[(f64, f64)],
    z_top_world: f64,
    z_bottom_world: f64,
    clearance: &DrillClearanceContext,
) -> Result<GuardedPilotDepth, String> {
    let is_through = clearance.is_through(z_bottom_world);
    let cone_mm = if is_udrill {
        0.0
    } else {
        turning_geom::drill_point_cone_mm(d_pilot, tip_angle_deg)
    };

    // Accumulate all hard Z floors (highest = most restrictive safe Z floor).
    let mut hard_floor_z = f64::NEG_INFINITY;
    let mut hard_floor_reason: Option<String> = None;

    if let Some(lim) = clearance.hard_max_tip_z {
        if lim > hard_floor_z {
            hard_floor_z = lim;
            hard_floor_reason = Some(format!("max_drill_tip_z Z={lim:.2}mm"));
        }
    }

    // Check active modeled under-supports (parallels / risers / blocks / jacks) for XY overlap.
    let mut hit_under_support = false;
    let dr_r = d_pilot * 0.5 + 0.10;
    for sup in &clearance.under_supports {
        if let (Some(ref sname), Some(ref cfg), Some(ref flt)) = (
            &sup.stage_name,
            &clearance.multistage_cfg,
            &clearance.op_stage_filter,
        ) {
            let active = cfg.stages.iter().enumerate().any(|(i, st)| {
                st.name.trim().eq_ignore_ascii_case(sname.trim())
                    && flt.allowed.get(i).copied().unwrap_or(true)
            });
            if !active {
                continue;
            }
        }
        let hits_xy = pts.iter().any(|&(px, py)| {
            let sdx = if px < sup.x_min {
                sup.x_min - px
            } else if px > sup.x_max {
                px - sup.x_max
            } else {
                0.0
            };
            let sdy = if py < sup.y_min {
                sup.y_min - py
            } else if py > sup.y_max {
                py - sup.y_max
            } else {
                0.0
            };
            sdx.hypot(sdy) <= dr_r
        });
        if hits_xy {
            hit_under_support = true;
            let sup_floor = sup.z_top + 0.25;
            if sup_floor > hard_floor_z {
                hard_floor_z = sup_floor;
                hard_floor_reason = Some(format!(
                    "under-support '{}' top Z={:.2}mm (+0.25mm clearance)",
                    sup.name, sup.z_top
                ));
            }
        }
    }

    // If `parallels_top_z` is declared without explicit XY parallel boxes, avoid punching through
    // parallels whenever the target feature itself stops at or above `parallels_top_z`.
    if clearance.under_supports.is_empty() {
        if let Some(ptz) = clearance.parallels_top_z {
            if z_bottom_world >= ptz - 0.05 {
                let p_floor = ptz + 0.05;
                if p_floor > hard_floor_z {
                    hard_floor_z = p_floor;
                    hard_floor_reason = Some(format!("parallels_top_z Z={ptz:.2}mm"));
                }
            }
        }
    }

    // For through-holes whose programmed `z_bottom` stops flush at stock bottom (and no explicit
    // `max_drill_tip_z` grants deeper clearance), keep drill tip >= stock_bot_z so no unplanned
    // breakthrough pokes below the workpiece into fixture/table.
    if is_through {
        if let Some(sbz) = clearance.stock_bot_z {
            if z_bottom_world >= sbz - 0.05 && clearance.hard_max_tip_z.is_none() {
                if sbz > hard_floor_z {
                    hard_floor_z = sbz;
                    hard_floor_reason = Some(format!("stock bottom Z={sbz:.2}mm"));
                }
            }
        }
    }

    let (tip_z_world, guard_note) = if !is_through {
        // Blind flat-bottom guard: drill tip MUST stop strictly >= 0.20mm above `z_bottom`!
        let blind_floor = z_bottom_world + BLIND_FLAT_BOTTOM_TIP_GUARD_MM;
        let tip_z = r3(blind_floor.max(hard_floor_z));
        let note = if hard_floor_z > blind_floor + 1e-4 {
            format!(
                "tip guarded at Z={tip_z:.2}mm by {}",
                hard_floor_reason.as_deref().unwrap_or("clearance floor")
            )
        } else {
            format!(
                "blind flat-bottom guard: tip stops {:.2}mm above Z={:.2}mm (cone={cone_mm:.2}mm)",
                tip_z - z_bottom_world,
                z_bottom_world
            )
        };
        (tip_z, note)
    } else {
        // Through-hole: target clean full-dia breakthrough capped conservatively & clamped by all guards.
        let want_tip = if is_udrill {
            z_bottom_world
        } else {
            (z_bottom_world - cone_mm).max(z_bottom_world - 2.5)
        };
        let tip_z = r3(want_tip.max(hard_floor_z));
        let note = if hard_floor_z > want_tip + 1e-4 {
            format!(
                "through-hole guard: tip clamped at Z={tip_z:.2}mm ({})",
                hard_floor_reason.as_deref().unwrap_or("clearance limit")
            )
        } else {
            format!("through-hole pilot tip Z={tip_z:.2}mm (cone={cone_mm:.2}mm)")
        };
        (tip_z, note)
    };

    let pilot_depth_mm = r3(z_top_world - tip_z_world);
    if pilot_depth_mm < 3.0 - 1e-4 {
        return Err(format!(
            "guarded pilot depth {:.2}mm < 3.0mm minimum ({})",
            pilot_depth_mm.max(0.0),
            guard_note
        ));
    }
    if !is_udrill && pilot_depth_mm <= cone_mm + 0.80 {
        return Err(format!(
            "point cone ({cone_mm:.2}mm) leaves insufficient cylindrical pilot depth ({:.2}mm) above guard",
            (pilot_depth_mm - cone_mm).max(0.0)
        ));
    }

    let r = d_pilot * 0.5;
    let cyl_len = (pilot_depth_mm - cone_mm).max(0.0);
    let cone_vol = if cone_mm > 1e-4 {
        let h_c = pilot_depth_mm.min(cone_mm);
        let r_c = r * (h_c / cone_mm);
        (PI * r_c * r_c * h_c) / 3.0
    } else {
        0.0
    };
    let volume_mm3_per_hole = PI * r * r * cyl_len + cone_vol;

    Ok(GuardedPilotDepth {
        pilot_depth_mm,
        tip_z_world,
        full_dia_z_world: r3(tip_z_world + cone_mm),
        volume_mm3_per_hole,
        hit_under_support,
        guard_note,
    })
}

#[derive(Debug, Clone)]
struct DrillCandidate {
    name: String,
    tool_type: String,
    dia_mm: f64,
    flute_len_mm: f64,
    reach_mm: f64,
    tip_angle_deg: f64,
    is_udrill: bool,
    substrate: String,
    decl_order: usize,
    raw: HashMap<String, EvalVal>,
}

fn build_drill_candidate(
    name: &str,
    tmap: &HashMap<String, EvalVal>,
    decl_order: usize,
) -> DrillCandidate {
    let tool_type = tmap
        .get("type")
        .and_then(EvalVal::as_str)
        .unwrap_or("twist_drill")
        .to_string();
    let is_udrill = process_health::is_udrill_type(&tool_type);
    let dia_mm = q_mm(tmap.get("dia")).unwrap_or(6.0).max(0.5);
    let flute_len_mm = q_mm(tmap.get("flute_len"))
        .unwrap_or_else(|| if is_udrill { dia_mm * 3.5 } else { dia_mm * 4.5 });
    let reach_mm = q_mm(tmap.get("reach"))
        .or_else(|| q_mm(tmap.get("max_reach")))
        .unwrap_or(flute_len_mm * 1.15);
    let tip_angle_deg = if is_udrill {
        180.0
    } else {
        q_angle_deg(tmap.get("angle")).unwrap_or(118.0)
    };
    let substrate = process_health::tool_substrate_class(tmap).to_string();
    DrillCandidate {
        name: name.to_string(),
        tool_type,
        dia_mm,
        flute_len_mm,
        reach_mm,
        tip_angle_deg,
        is_udrill,
        substrate,
        decl_order,
        raw: tmap.clone(),
    }
}

fn check_drill_envelope_and_reach(
    drill: &DrillCandidate,
    pilot_depth_mm: f64,
    op: &ExpandedOp,
    machine: Option<&MachineProfile>,
    ctx: &PhysicsContext,
) -> Result<(), String> {
    if drill.flute_len_mm + 1e-4 < pilot_depth_mm {
        return Err(format!(
            "flute_len {:.1}mm < pilot depth {:.1}mm",
            drill.flute_len_mm, pilot_depth_mm
        ));
    }
    if drill.reach_mm + 1e-4 < pilot_depth_mm {
        return Err(format!(
            "reach {:.1}mm < pilot depth {:.1}mm",
            drill.reach_mm, pilot_depth_mm
        ));
    }
    let ld = pilot_depth_mm / drill.dia_mm.max(0.5);
    if drill.is_udrill {
        if ld > 5.0 + 1e-4 {
            return Err(format!(
                "U-drill depth {:.1}mm ({ld:.1}×D) exceeds 5.0×D limit",
                pilot_depth_mm
            ));
        }
        let op_cool = op
            .fields
            .get("coolant")
            .and_then(EvalVal::as_str)
            .unwrap_or("")
            .to_ascii_lowercase();
        let tool_cool = drill
            .raw
            .get("coolant_type")
            .and_then(EvalVal::as_str)
            .unwrap_or("")
            .to_ascii_lowercase();
        if matches!(op_cool.as_str(), "off" | "dry" | "mist" | "air")
            || matches!(tool_cool.as_str(), "dry" | "air" | "mist")
        {
            return Err("U-drill requires flood or through-spindle coolant (cannot run dry/mist/air)".into());
        }
        let machine_supports_tsc = machine.map_or(true, |m| m.options.tsc_on_mcode.is_some());
        let has_tsc = process_health::is_tsc_coolant(op, Some(&drill.raw))
            || (op_cool.is_empty()
                && machine_supports_tsc
                && !matches!(tool_cool.as_str(), "external" | "flood" | "mql" | "mist" | "air" | "dry"));
        if ld > 2.0 + 1e-4 && !has_tsc {
            return Err(format!(
                "U-drill depth {ld:.1}×D > 2.0×D requires through-spindle coolant"
            ));
        }
    } else {
        // Reject uncoated plain HSS in titanium/superalloy/hardened steel.
        let mat_low = ctx.material.to_ascii_lowercase();
        let is_ti_or_super = mat_low.contains("ti")
            || mat_low.contains("inconel")
            || mat_low.contains("hastelloy")
            || ctx.mech_name.contains("Titanium");
        if is_ti_or_super && matches!(drill.substrate.as_str(), "hss" | "hss_oxide") {
            return Err(format!(
                "uncoated {} drill unsuitable for {}",
                drill.substrate, ctx.mech_name
            ));
        }
        if ld > 10.0 {
            return Err(format!("twist drill depth {ld:.1}×D exceeds 10×D limit"));
        }
    }
    Ok(())
}

fn drill_substrate_rank(d: &DrillCandidate) -> u8 {
    if d.is_udrill {
        4
    } else {
        match d.substrate.as_str() {
            "coated_carbide" | "carbide" => 3,
            "hss_co" => 2,
            "hss_oxide" => 1,
            _ => 0,
        }
    }
}

#[derive(Debug, Clone)]
struct SelectedSpotDrill {
    name: String,
    tool_type: String,
    dia_mm: f64,
    spot_depth_mm: f64,
    est_time_s: f64,
    reason: String,
}

/// Choose a safe owned `spot_drill` / `center_drill` when required for `drill` (NEVER for U-drills!).
#[allow(clippy::too_many_arguments)]
fn maybe_select_spot_drill(
    prog: &ExpandedProgram,
    preferred_names: &[String],
    drill: &DrillCandidate,
    pilot_depth_mm: f64,
    n_holes: usize,
    pts: &[(f64, f64)],
    prior_holes: &[PriorHoleRecord],
    ctx: &PhysicsContext,
) -> Option<SelectedSpotDrill> {
    // Hard invariant: NEVER spot-drill before an indexable U-drill!
    if drill.is_udrill {
        return None;
    }
    if all_pts_already_spotted(prior_holes, pts) {
        return None;
    }
    let ld = pilot_depth_mm / drill.dia_mm.max(0.5);
    let needs_spot = ctx.work_hardening
        || ctx.kc11 >= 1800.0
        || drill.tip_angle_deg <= 125.0
        || ld >= 2.0
        || drill.dia_mm >= 6.0;
    if !needs_spot {
        return None;
    }

    // Build candidate spot list: preferred (from `tools: [...]`) first, then declared tool crib.
    let mut ordered_names: Vec<String> = Vec::new();
    let mut seen: HashSet<String> = HashSet::new();
    for n in preferred_names.iter().chain(prog.tools_declared.iter()) {
        if seen.insert(n.clone()) {
            ordered_names.push(n.clone());
        }
    }

    let mut best: Option<(u8, f64, SelectedSpotDrill)> = None;
    for tname in ordered_names {
        let Some(tmap) = prog.tools.get(&tname) else {
            continue;
        };
        let ttype = tmap.get("type").and_then(EvalVal::as_str).unwrap_or("");
        if !is_compatible_spot_drill_type(ttype) {
            continue;
        }
        let spot_dia = q_mm(tmap.get("dia")).unwrap_or(10.0).max(1.0);
        let default_ang = if ttype == "center_drill" { 60.0 } else { 90.0 };
        let spot_angle = q_angle_deg(tmap.get("angle")).unwrap_or(default_ang);

        // Work-hardening angle guard (avoids CNC-M14 `spot_angle_sharper_than_drill`)!
        if ctx.work_hardening && spot_angle < drill.tip_angle_deg - 1.0 {
            continue;
        }
        // Compute safe spot depth so resulting spot diameter stays strictly below `drill.dia_mm - 0.15`.
        let half_tan = (spot_angle.to_radians() * 0.5).tan().max(0.1);
        let max_safe_spot_dia = (drill.dia_mm - 0.25).min(spot_dia * 0.90);
        if max_safe_spot_dia < 1.0 {
            continue;
        }
        let target_spot_dia = (drill.dia_mm * 0.65).min(max_safe_spot_dia).max(1.0);
        let max_dep_from_dia = ((drill.dia_mm - 0.15) * 0.5) / half_tan;
        let spot_flute = q_mm(tmap.get("flute_len")).unwrap_or(spot_dia * 1.5);
        let max_dep = max_dep_from_dia
            .min(spot_flute * 0.75)
            .min((pilot_depth_mm - 0.5).max(0.5));
        let spot_depth = r2(((target_spot_dia * 0.5) / half_tan).clamp(0.4, max_dep.max(0.4)));
        let actual_spot_dia = (2.0 * spot_depth * half_tan).min(spot_dia);
        if actual_spot_dia >= drill.dia_mm - 0.08 {
            continue;
        }

        let est_t = estimate_spot_time_s(tmap, spot_dia, spot_depth, n_holes, ctx);
        let type_pref: u8 = if ttype == "spot_drill" { 2 } else { 1 };
        let cand_sel = SelectedSpotDrill {
            name: tname.clone(),
            tool_type: ttype.to_string(),
            dia_mm: r2(spot_dia),
            spot_depth_mm: spot_depth,
            est_time_s: est_t,
            reason: format!(
                "Auto spot-drill ({spot_angle:.0}°, depth {spot_depth:.2}mm -> Ø{actual_spot_dia:.1}mm cone) for Ø{:.1}mm {} pilot accuracy",
                drill.dia_mm, drill.name
            ),
        };
        let better = match &best {
            None => true,
            Some((bt, bd, _)) => type_pref > *bt || (type_pref == *bt && (spot_dia - drill.dia_mm).abs() < (*bd - drill.dia_mm).abs()),
        };
        if better {
            best = Some((type_pref, spot_dia, cand_sel));
        }
    }

    best.map(|(_, _, sel)| sel)
}

fn estimate_spot_time_s(
    tmap: &HashMap<String, EvalVal>,
    spot_dia: f64,
    spot_depth: f64,
    n_holes: usize,
    ctx: &PhysicsContext,
) -> f64 {
    let (vc_min, vc_max) =
        process_health::mill_vc_window_for(&ctx.material, "spot_drill", Some(tmap), ctx.is_tsc_op);
    let vc = (vc_min + vc_max) * 0.5;
    let rpm = ((1000.0 * vc) / (PI * spot_dia.max(1.0))).clamp(300.0, ctx.max_rpm);
    let fpr = (spot_dia * 0.015).clamp(0.04, 0.12);
    let feed = (rpm * fpr).clamp(40.0, 1200.0);
    let per_hole = ((spot_depth + 2.0) / feed) * 60.0 + 1.2;
    (per_hole * (n_holes.max(1) as f64)).max(1.5)
}

fn estimate_pilot_drill_time_s(
    drill: &DrillCandidate,
    pilot_depth_mm: f64,
    n_holes: usize,
    ctx: &PhysicsContext,
) -> f64 {
    let is_tsc = ctx.is_tsc_op
        || matches!(
            drill.raw.get("coolant_type").and_then(EvalVal::as_str),
            Some("tsc" | "through_spindle")
        );
    let ld = pilot_depth_mm / drill.dia_mm.max(0.5);
    let (vc_min, vc_max) = if drill.is_udrill {
        process_health::udrill_vc_window_for(&ctx.material, ld)
    } else {
        process_health::mill_vc_window_for(&ctx.material, "drill", Some(&drill.raw), is_tsc)
    };
    let vc = (vc_min + vc_max) * 0.5;
    let rpm = ((1000.0 * vc) / (PI * drill.dia_mm.max(0.5))).clamp(150.0, ctx.max_rpm);
    let (fpr_min, fpr_max) = if drill.is_udrill {
        process_health::udrill_fpr_window_for(&ctx.material, drill.dia_mm, ld)
    } else {
        let b = turning_geom::milling_chip_load_bounds_for_envelope(
            &ctx.env,
            "drill",
            &drill.tool_type,
            drill.dia_mm,
        );
        (b.opt_min * 2.0, b.opt_max * 2.0)
    };
    let fpr = ((fpr_min + fpr_max) * 0.5).max(0.03);
    let feed = (rpm * fpr).clamp(30.0, 2500.0);
    let peck_overhead = if drill.is_udrill {
        1.05
    } else if ld > 1.5 {
        1.0 + 0.14 * ld.min(6.0)
    } else {
        1.10
    };
    let per_hole = ((pilot_depth_mm + 2.5) / feed) * 60.0 * peck_overhead + 1.4;
    (per_hole * (n_holes.max(1) as f64)).max(1.5)
}

/// Estimate helical bore cycle time (seconds) for `n_holes` with optional `pilot_dia_mm` and `finish`.
#[allow(clippy::too_many_arguments)]
fn estimate_helical_bore_time_s(
    em: &CandidateTool,
    bore_dia: f64,
    depth_mm: f64,
    pilot_dia_mm: Option<f64>,
    want_finish: bool,
    leave_wall: f64,
    n_holes: usize,
    ctx: &PhysicsContext,
) -> f64 {
    let (vc_min, vc_max) = process_health::mill_vc_window_for(
        &ctx.material,
        "profile_inside",
        Some(&em.raw),
        ctx.is_tsc_op,
    );
    let vc = vc_min + (vc_max - vc_min) * 0.50;
    let rpm = ((1000.0 * vc) / (PI * em.dia_mm.max(0.5))).clamp(200.0, ctx.max_rpm);
    let fz_bounds = turning_geom::milling_chip_load_bounds_for_envelope(
        &ctx.env,
        "profile_inside",
        &em.tool_type,
        em.dia_mm,
    );
    let fz = (fz_bounds.opt_min + (fz_bounds.opt_max - fz_bounds.opt_min) * 0.45).max(0.01);
    let base_feed = (rpm * em.flutes * fz).clamp(50.0, 4000.0);

    let r_tool = em.dia_mm * 0.5;
    let r_pilot = pilot_dia_mm.unwrap_or(0.0) * 0.5;
    let step_over = (em.dia_mm * 0.35).max(0.25);
    let r_rough_target = (((bore_dia - 2.0 * leave_wall) - em.dia_mm) * 0.5).max(0.05);
    let r_finish = ((bore_dia - em.dia_mm) * 0.5).max(0.05);

    // Match `emit_helical_bore_op` ring structure accurately.
    let mut rough_radii: Vec<f64> = Vec::new();
    let needs_inner_rings = (r_rough_target > r_tool + 0.05
        && r_pilot < r_rough_target - r_tool + 0.05)
        || ((r_rough_target + r_tool) - r_pilot > step_over * 1.35
            && r_rough_target > step_over + 0.05);
    if needs_inner_rings {
        let r_pilot_orbit = (r_pilot - r_tool).max(0.0);
        let mut r_cur = if r_pilot > r_tool + 0.1 {
            (r_pilot_orbit + step_over).min(r_rough_target)
        } else {
            (r_tool * 0.45).min(r_rough_target)
        };
        while r_cur < r_rough_target - 0.05 && rough_radii.len() < 24 {
            rough_radii.push(r_cur);
            r_cur += step_over;
        }
    }
    rough_radii.push(r_rough_target);

    // Without a pilot, helical interpolation cuts full slotting center-out (gentle ramp angle <= 3°
    // and reduced helical feed); with a pilot, center core is cleared so feed & pitch are much higher.
    let (max_ramp_deg, feed_scale) = if r_pilot >= (bore_dia * 0.45) * 0.5 {
        (5.5_f64, 0.90)
    } else {
        (2.5_f64, 0.65)
    };
    let ramp_tan = max_ramp_deg.to_radians().tan();
    let rough_feed = (base_feed * feed_scale).max(40.0);

    let mut per_hole_s = 0.0;
    for r_orb in &rough_radii {
        let circ = 2.0 * PI * r_orb.max(0.15);
        let pitch_cap = (circ * ramp_tan).clamp(0.25, (em.dia_mm * 0.28).max(0.5));
        let n_turns = (depth_mm / pitch_cap).ceil().max(1.0) + 1.0; // +1 flat bottom cleanup
        let path_len = circ * n_turns + r_orb * 4.0;
        per_hole_s += (path_len / rough_feed) * 60.0 + 1.2;
    }
    if want_finish && leave_wall > 1e-4 {
        let circ = 2.0 * PI * r_finish;
        let fin_sd = depth_mm.min((em.dia_mm * 1.0).max(2.0));
        let n_turns = (depth_mm / fin_sd).ceil().max(1.0) + 1.0;
        per_hole_s += ((circ * n_turns + r_finish * 4.0) / base_feed) * 60.0 + 1.0;
    }
    (per_hole_s * (n_holes.max(1) as f64)).max(1.5)
}

/// ClearNC #83: Multi-tool automatic drill-then-enlarge planner for `bore` / `circle_mill`.
#[allow(clippy::too_many_arguments)]
fn plan_multi_tool_bore(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    op: &ExpandedOp,
    machine: Option<&MachineProfile>,
    prior_holes: &[PriorHoleRecord],
    report: &mut ValidationReport,
) -> Option<(Vec<ExpandedOp>, MultiToolPlanSummary)> {
    let s_title = setup.title.as_str();
    let st_title = op.step_title.as_str();
    let mut had_error = false;

    // 1. Reject ambiguous `tool` + `tools`
    if op.fields.contains_key("tool") {
        report.add_error(
            "CNC-M15",
            "multi_tool_ambiguous_tool_field",
            format!(
                "Operation '{}' specifies both 'tool' and 'tools' — use either a single 'tool' or a multi-tool 'tools' pool, not both.",
                op.kind
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Remove 'tool:' when using multi-tool 'tools: [...]' or 'tools: auto'."),
        );
        had_error = true;
    }

    // 2. Validate `optimize`
    let policy = match op.fields.get("optimize") {
        None => MultiToolPolicy::Balanced,
        Some(v) => match v.as_str().and_then(MultiToolPolicy::parse) {
            Some(p) => p,
            None => {
                report.add_error(
                    "CNC-VAL",
                    "invalid_multi_tool_optimize",
                    format!(
                        "Operation '{}' field 'optimize' must be one of: balanced, fastest, tool_life.",
                        op.kind
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Use `optimize: balanced` (default), `optimize: fastest`, or `optimize: tool_life`."),
                );
                had_error = true;
                MultiToolPolicy::Balanced
            }
        },
    };

    // 3. Validate `finish`
    let want_finish = match op.fields.get("finish") {
        None => false,
        Some(EvalVal::Bool(b)) => *b,
        Some(_) => {
            report.add_error(
                "CNC-VAL",
                "invalid_multi_tool_finish",
                format!("Operation '{}' field 'finish' must be a boolean (true or false).", op.kind),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Use `finish: true` or `finish: false`."),
            );
            had_error = true;
            false
        }
    };

    // 4. Validate `dia` and `at` points
    let bore_dia_opt = q_mm(op.fields.get("dia")).filter(|&d| d > 0.5);
    if bore_dia_opt.is_none() {
        report.add_error(
            "CNC-M15",
            "multi_tool_missing_bore_dia",
            format!("Multi-tool '{}' requires a positive 'dia' target bore diameter.", op.kind),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Specify target bore diameter, e.g. `dia: 20mm`."),
        );
        had_error = true;
    }
    let pts = crate::validator::resolve_op_points(op, prog);
    if pts.is_empty() {
        report.add_error(
            "CNC-U13",
            "empty_points",
            format!("Multi-tool '{}' requires at least one hole coordinate in 'at'.", op.kind),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Provide `at: [(x, y)]` or a named points block."),
        );
        had_error = true;
    }

    // 5. Parse & validate `tools` pool (`auto` or `[t1, t2, ...]`)
    let mut endmill_names: Vec<String> = Vec::new();
    let mut drill_names: Vec<String> = Vec::new();
    let mut explicit_spot_names: Vec<String> = Vec::new();
    let mut is_auto_pool = false;

    match op.fields.get("tools") {
        Some(v) if v.as_str().is_some_and(|s| s.eq_ignore_ascii_case("auto")) => {
            is_auto_pool = true;
            for tname in &prog.tools_declared {
                if let Some(tmap) = prog.tools.get(tname) {
                    let ttype = tmap.get("type").and_then(EvalVal::as_str).unwrap_or("");
                    if is_compatible_bore_endmill_type(ttype) {
                        endmill_names.push(tname.clone());
                    } else if is_compatible_pilot_drill_type(ttype) {
                        drill_names.push(tname.clone());
                    } else if is_compatible_spot_drill_type(ttype) {
                        explicit_spot_names.push(tname.clone());
                    }
                }
            }
            if endmill_names.is_empty() {
                report.add_error(
                    "CNC-M15",
                    "multi_tool_no_compatible_tools",
                    format!(
                        "Operation '{}' uses 'tools: auto', but no compatible flat or bull-nose endmill (flat_end_mill, bull_nose_end_mill) is declared in 'tools'.",
                        op.kind
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Declare at least one flat_end_mill or bull_nose_end_mill smaller than bore 'dia'."),
                );
                had_error = true;
            }
        }
        Some(EvalVal::List(items)) => {
            if items.is_empty() {
                report.add_error(
                    "CNC-M15",
                    "multi_tool_empty_pool",
                    format!("Operation '{}' field 'tools' cannot be an empty list.", op.kind),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Provide tool names (e.g. `tools: [drill_12, em_10]`) or `tools: auto`."),
                );
                had_error = true;
            }
            let mut seen: HashSet<String> = HashSet::new();
            for item in items {
                let Some(tname) = item.as_str() else {
                    report.add_error(
                        "CNC-M15",
                        "multi_tool_invalid_entry",
                        format!("Operation '{}' field 'tools' entries must be tool identifiers.", op.kind),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                    had_error = true;
                    continue;
                };
                if !seen.insert(tname.to_string()) {
                    continue;
                }
                let Some(tmap) = prog.tools.get(tname) else {
                    report.add_error(
                        "CNC-U10",
                        "unknown_tool",
                        format!("Tool '{tname}' referenced in '{}' tools list is not declared in 'tools'.", op.kind),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                    had_error = true;
                    continue;
                };
                let ttype = tmap.get("type").and_then(EvalVal::as_str).unwrap_or("");
                if is_compatible_bore_endmill_type(ttype) {
                    endmill_names.push(tname.to_string());
                } else if is_compatible_pilot_drill_type(ttype) {
                    drill_names.push(tname.to_string());
                } else if is_compatible_spot_drill_type(ttype) {
                    explicit_spot_names.push(tname.to_string());
                } else {
                    report.add_error(
                        "CNC-M15",
                        "multi_tool_incompatible_cutter",
                        format!(
                            "Tool '{tname}' (type '{ttype}') is not compatible with multi-tool '{}' (allowed: flat_end_mill, bull_nose_end_mill, twist_drill, u_drill, indexable_drill, spot_drill, center_drill).",
                            op.kind
                        ),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                    had_error = true;
                }
            }
            if !had_error && endmill_names.is_empty() {
                report.add_error(
                    "CNC-M15",
                    "multi_tool_no_compatible_tools",
                    format!(
                        "Operation '{}' multi-tool pool must include at least one flat_end_mill or bull_nose_end_mill to finish the bore diameter.",
                        op.kind
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Include a flat_end_mill or bull_nose_end_mill smaller than 'dia' in `tools: [...]`."),
                );
                had_error = true;
            }
        }
        _ => {
            report.add_error(
                "CNC-M15",
                "multi_tool_invalid_tools_field",
                format!("Operation '{}' field 'tools' must be a list of tool names or `auto`.", op.kind),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                None,
            );
            had_error = true;
        }
    }

    if had_error {
        return None;
    }

    let bore_dia = bore_dia_opt?;
    let z_top_local = q_mm(op.fields.get("z_top")).unwrap_or(0.0);
    let z_bottom_local = q_mm(op.fields.get("z_bottom"))
        .or_else(|| q_mm(op.fields.get("depth")).map(|d| z_top_local - d.abs()))
        .unwrap_or(z_top_local - 10.0);
    let z_top_world = z_top_local + op.transform.dz;
    let z_bottom_world = z_bottom_local + op.transform.dz;
    let full_depth_mm = (z_top_local - z_bottom_local).abs().max(0.1);
    let n_holes = pts.len().max(1);

    let phys_ctx = PhysicsContext::new(prog, setup, op, machine);
    let clearance = DrillClearanceContext::from_setup(prog, setup, op);
    let is_through = clearance.is_through(z_bottom_world);

    let decl_order_map: HashMap<&str, usize> = prog
        .tools_declared
        .iter()
        .enumerate()
        .map(|(i, n)| (n.as_str(), i))
        .collect();

    // 6. Build & filter candidate endmills for helical bore enlargement
    let mut skipped: Vec<MultiToolSkipEntry> = Vec::new();
    let mut eligible_endmills: Vec<CandidateTool> = Vec::new();

    for name in &endmill_names {
        let tmap = &prog.tools[name];
        let tool_type = tmap
            .get("type")
            .and_then(EvalVal::as_str)
            .unwrap_or("flat_end_mill")
            .to_string();
        let dia_mm = q_mm(tmap.get("dia")).unwrap_or(10.0).max(0.5);
        let flutes = q_count(tmap.get("flutes")).unwrap_or(4.0).max(1.0);
        let flute_len_mm = q_mm(tmap.get("flute_len")).unwrap_or(dia_mm * 2.5);
        let reach_mm = q_mm(tmap.get("reach"))
            .or_else(|| q_mm(tmap.get("max_reach")))
            .unwrap_or(flute_len_mm * 1.15);
        let holder_dia_mm = q_mm(tmap.get("holder_dia")).unwrap_or(dia_mm);
        let center_cutting = tmap
            .get("center_cutting")
            .and_then(EvalVal::as_bool)
            .unwrap_or(true);

        if dia_mm >= bore_dia - 0.15 {
            skipped.push(MultiToolSkipEntry {
                tool: name.clone(),
                tool_type,
                dia_mm: r2(dia_mm),
                reason: format!("Ø{dia_mm:.1}mm >= Ø{bore_dia:.1}mm bore (needs radial helical clearance)"),
            });
            continue;
        }
        let neck_dia_mm = q_mm(tmap.get("neck_dia"));
        let shank_dia_mm = q_mm(tmap.get("shank_dia"));
        let has_neck_relief = neck_dia_mm.is_some_and(|nd| nd <= dia_mm - 0.1)
            || shank_dia_mm.is_some_and(|sd| sd <= dia_mm - 0.1);
        let eff_cut_depth_mm = if has_neck_relief {
            reach_mm
        } else {
            flute_len_mm.min(reach_mm)
        };
        if reach_mm + 1e-4 < full_depth_mm {
            skipped.push(MultiToolSkipEntry {
                tool: name.clone(),
                tool_type,
                dia_mm: r2(dia_mm),
                reason: format!("reach {reach_mm:.1}mm < bore depth {full_depth_mm:.1}mm"),
            });
            continue;
        }
        if eff_cut_depth_mm + 1e-4 < full_depth_mm {
            skipped.push(MultiToolSkipEntry {
                tool: name.clone(),
                tool_type,
                dia_mm: r2(dia_mm),
                reason: format!(
                    "non-relieved flute_len {flute_len_mm:.1}mm < bore depth {full_depth_mm:.1}mm (would rub shank / CNC-SIM03)"
                ),
            });
            continue;
        }

        eligible_endmills.push(CandidateTool {
            name: name.clone(),
            tool_type,
            dia_mm,
            radius_mm: dia_mm * 0.5,
            flutes,
            flute_len_mm,
            reach_mm,
            holder_dia_mm,
            center_cutting,
            is_face_mill: false,
            decl_order: *decl_order_map.get(name.as_str()).unwrap_or(&999),
            raw: tmap.clone(),
        });
    }

    if eligible_endmills.is_empty() {
        report.add_error(
            "CNC-M15",
            "multi_tool_no_eligible_endmill",
            format!(
                "No eligible flat/bull-nose endmill can helically bore Ø{bore_dia:.1}mm × {full_depth_mm:.1}mm deep (need dia < {:.1}mm and reach >= {full_depth_mm:.1}mm).",
                bore_dia - 0.15
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Add a smaller or longer-reach flat_end_mill / bull_nose_end_mill to `tools`."),
        );
        return None;
    }

    // Prefer largest stiff endmill <= 0.80 * bore_dia (good chip room + helical lead arc);
    // prefer flat_end_mill for blind flat-bottom bores and sufficient flute_len.
    eligible_endmills.sort_by(|a, b| {
        let a_good_ratio = a.dia_mm <= bore_dia * 0.82;
        let b_good_ratio = b.dia_mm <= bore_dia * 0.82;
        let a_flat = !is_through && a.tool_type == "flat_end_mill";
        let b_flat = !is_through && b.tool_type == "flat_end_mill";
        let a_flute_ok = a.flute_len_mm + 1e-4 >= full_depth_mm;
        let b_flute_ok = b.flute_len_mm + 1e-4 >= full_depth_mm;
        b_good_ratio
            .cmp(&a_good_ratio)
            .then_with(|| b_flat.cmp(&a_flat))
            .then_with(|| b_flute_ok.cmp(&a_flute_ok))
            .then_with(|| b.dia_mm.total_cmp(&a.dia_mm))
            .then_with(|| a.decl_order.cmp(&b.decl_order))
    });
    let chosen_em = eligible_endmills[0].clone();
    for other in eligible_endmills.iter().skip(1) {
        skipped.push(MultiToolSkipEntry {
            tool: other.name.clone(),
            tool_type: other.tool_type.clone(),
            dia_mm: r2(other.dia_mm),
            reason: format!(
                "Superseded by stiffer Ø{:.1}mm '{}' for Ø{bore_dia:.1}mm helical bore",
                chosen_em.dia_mm, chosen_em.name
            ),
        });
    }

    // Determine finish-pass allowance when `finish: true` (and radial room allows).
    let user_leave_wall = q_mm(op.fields.get("leave_wall")).unwrap_or(0.0).max(0.0);
    let user_finish_pass = op
        .fields
        .get("finish_pass")
        .and_then(EvalVal::as_bool)
        .unwrap_or(false);
    let radial_room = (bore_dia - chosen_em.dia_mm) * 0.5;
    let (emit_finish_pass, eff_leave_wall) = if want_finish || user_finish_pass {
        if radial_room >= 0.25 {
            let lw = if user_leave_wall >= 0.05 {
                user_leave_wall.min((radial_room - 0.10).max(0.05))
            } else {
                (0.15_f64).min((radial_room - 0.10).max(0.05))
            };
            (true, r3(lw))
        } else {
            (false, user_leave_wall)
        }
    } else {
        (false, user_leave_wall)
    };

    // 7. Check if pilot drilling is applicable (depth >= 5mm & no prior coaxial pilot)
    let pilot_min_dia = 3.0_f64.max(0.45 * bore_dia);
    let pilot_max_dia = bore_dia - 0.5;
    let explicit_pilot_dia = q_mm(op.fields.get("pilot_dia")).filter(|&d| d > 0.5);
    let prior_pilot_dia = existing_coaxial_pilot_dia(
        prior_holes,
        &pts,
        pilot_min_dia,
        z_top_world,
        z_bottom_world,
    );
    let existing_pilot = explicit_pilot_dia.or(prior_pilot_dia);

    let single_bore_time_s = estimate_helical_bore_time_s(
        &chosen_em,
        bore_dia,
        full_depth_mm,
        existing_pilot,
        emit_finish_pass,
        eff_leave_wall,
        n_holes,
        &phys_ctx,
    );

    let mut chosen_pilot: Option<(DrillCandidate, GuardedPilotDepth, Option<SelectedSpotDrill>, f64, f64)> = None;

    if full_depth_mm < BORE_MIN_PILOT_DEPTH_MM - 1e-6 {
        for dname in &drill_names {
            let d = build_drill_candidate(dname, &prog.tools[dname], *decl_order_map.get(dname.as_str()).unwrap_or(&999));
            skipped.push(MultiToolSkipEntry {
                tool: d.name,
                tool_type: d.tool_type,
                dia_mm: r2(d.dia_mm),
                reason: format!(
                    "Bore depth {full_depth_mm:.1}mm < {BORE_MIN_PILOT_DEPTH_MM:.0}mm pilot threshold — direct helical bore is faster"
                ),
            });
        }
    } else if let Some(prev_d) = existing_pilot {
        for dname in &drill_names {
            let d = build_drill_candidate(dname, &prog.tools[dname], *decl_order_map.get(dname.as_str()).unwrap_or(&999));
            skipped.push(MultiToolSkipEntry {
                tool: d.name,
                tool_type: d.tool_type,
                dia_mm: r2(d.dia_mm),
                reason: format!(
                    "Prior coaxial Ø{prev_d:.1}mm pilot already covers bore center"
                ),
            });
        }
    } else if pilot_max_dia >= pilot_min_dia - 1e-6 {
        // Evaluate all candidate pilot drills in `[max(3.0, 0.45*D), D - 0.5]`.
        let mut eligible_drills: Vec<(DrillCandidate, GuardedPilotDepth)> = Vec::new();
        for dname in &drill_names {
            let d = build_drill_candidate(
                dname,
                &prog.tools[dname],
                *decl_order_map.get(dname.as_str()).unwrap_or(&999),
            );
            if d.dia_mm < pilot_min_dia - 1e-6 || d.dia_mm > pilot_max_dia + 1e-6 {
                skipped.push(MultiToolSkipEntry {
                    tool: d.name,
                    tool_type: d.tool_type,
                    dia_mm: r2(d.dia_mm),
                    reason: format!(
                        "Ø{:.1}mm outside safe pilot window ({pilot_min_dia:.1}–{pilot_max_dia:.1}mm for Ø{bore_dia:.1}mm bore)",
                        d.dia_mm
                    ),
                });
                continue;
            }
            let guarded = match compute_guarded_pilot_depth(
                d.dia_mm,
                d.tip_angle_deg,
                d.is_udrill,
                &pts,
                z_top_world,
                z_bottom_world,
                &clearance,
            ) {
                Ok(g) => g,
                Err(why) => {
                    skipped.push(MultiToolSkipEntry {
                        tool: d.name,
                        tool_type: d.tool_type,
                        dia_mm: r2(d.dia_mm),
                        reason: why,
                    });
                    continue;
                }
            };
            if let Err(why) = check_drill_envelope_and_reach(&d, guarded.pilot_depth_mm, op, machine, &phys_ctx) {
                skipped.push(MultiToolSkipEntry {
                    tool: d.name,
                    tool_type: d.tool_type,
                    dia_mm: r2(d.dia_mm),
                    reason: why,
                });
                continue;
            }
            eligible_drills.push((d, guarded));
        }

        // Pick largest safe owned drill (tie-break by U-drill / carbide rank, then decl order).
        eligible_drills.sort_by(|(a, _), (b, _)| {
            b.dia_mm
                .total_cmp(&a.dia_mm)
                .then_with(|| drill_substrate_rank(b).cmp(&drill_substrate_rank(a)))
                .then_with(|| a.decl_order.cmp(&b.decl_order))
        });

        if let Some((best_drill, best_guard)) = eligible_drills.first().cloned() {
            for (other, _) in eligible_drills.iter().skip(1) {
                skipped.push(MultiToolSkipEntry {
                    tool: other.name.clone(),
                    tool_type: other.tool_type.clone(),
                    dia_mm: r2(other.dia_mm),
                    reason: format!(
                        "Smaller than selected Ø{:.1}mm '{}' pilot drill",
                        best_drill.dia_mm, best_drill.name
                    ),
                });
            }

            let spot_opt = maybe_select_spot_drill(
                prog,
                &explicit_spot_names,
                &best_drill,
                best_guard.pilot_depth_mm,
                n_holes,
                &pts,
                prior_holes,
                &phys_ctx,
            );
            let drill_time_s =
                estimate_pilot_drill_time_s(&best_drill, best_guard.pilot_depth_mm, n_holes, &phys_ctx);
            let bore_enlarge_time_s = estimate_helical_bore_time_s(
                &chosen_em,
                bore_dia,
                full_depth_mm,
                Some(best_drill.dia_mm),
                emit_finish_pass,
                eff_leave_wall,
                n_holes,
                &phys_ctx,
            );
            let spot_time_and_tc = spot_opt
                .as_ref()
                .map_or(0.0, |s| s.est_time_s + TOOL_CHANGE_PENALTY_S);
            let plan_a_total_s =
                spot_time_and_tc + drill_time_s + TOOL_CHANGE_PENALTY_S + bore_enlarge_time_s;

            let effective_baseline_s = match policy {
                MultiToolPolicy::Fastest | MultiToolPolicy::Balanced => single_bore_time_s,
                MultiToolPolicy::ToolLife => single_bore_time_s * 1.35,
            };

            if plan_a_total_s < effective_baseline_s - 0.1 {
                chosen_pilot = Some((
                    best_drill,
                    best_guard,
                    spot_opt,
                    drill_time_s,
                    bore_enlarge_time_s,
                ));
            } else {
                let tc_total = TOOL_CHANGE_PENALTY_S
                    + if spot_opt.is_some() { TOOL_CHANGE_PENALTY_S } else { 0.0 };
                let cut_saved = (single_bore_time_s - (bore_enlarge_time_s + drill_time_s)).max(0.0);
                skipped.push(MultiToolSkipEntry {
                    tool: best_drill.name,
                    tool_type: best_drill.tool_type,
                    dia_mm: r2(best_drill.dia_mm),
                    reason: format!(
                        "Cutting time savings ({cut_saved:.1}s) do not beat {tc_total:.0}s tool-change penalty (policy: {})",
                        policy.as_str()
                    ),
                });
            }
        }
    }

    // 8. Emit concrete first-class ClearNC sub-ops & MultiToolPlanSummary
    let bore_vol_per_hole_mm3 = PI * (bore_dia * 0.5).powi(2) * full_depth_mm;
    let total_vol_mm3 = (bore_vol_per_hole_mm3 * (n_holes as f64)).max(1.0);
    let total_volume_cm3 = total_vol_mm3 / 1000.0;

    let mut sub_ops: Vec<ExpandedOp> = Vec::new();
    let mut dispatched: Vec<MultiToolDispatchEntry> = Vec::new();

    let (final_pilot_dia, final_bore_time_s, total_time_s, blind_pilot_meta) =
        if let Some((drill, guard, spot_opt, drill_time_s, bore_enlarge_time_s)) = chosen_pilot {
            let mut tc_penalty = TOOL_CHANGE_PENALTY_S;

            // 8a. Optional `spot_drill` (never for U-drills!)
            if let Some(spot) = spot_opt {
                tc_penalty += TOOL_CHANGE_PENALTY_S;
                let mut sp_op = build_derived_hole_subop(op, "spot_drill", &spot.name);
                sp_op.fields.insert(
                    "z_top".into(),
                    EvalVal::Qty(Quantity::mm(r3(z_top_local))),
                );
                sp_op.fields.insert(
                    "depth".into(),
                    EvalVal::Qty(Quantity::mm(r3(spot.spot_depth_mm))),
                );
                sub_ops.push(sp_op);
                dispatched.push(MultiToolDispatchEntry {
                    tool: spot.name,
                    tool_type: spot.tool_type,
                    dia_mm: spot.dia_mm,
                    role: "spot_drill".into(),
                    volume_pct: 0.0,
                    est_time_s: r1(spot.est_time_s),
                    reason: spot.reason,
                });
            }

            // 8b. Pilot `drill` with `depth_ref: tip` and exact guarded depth
            let mut dr_op = build_derived_hole_subop(op, "drill", &drill.name);
            dr_op.fields.insert(
                "z_top".into(),
                EvalVal::Qty(Quantity::mm(r3(z_top_local))),
            );
            dr_op.fields.insert(
                "depth".into(),
                EvalVal::Qty(Quantity::mm(r3(guard.pilot_depth_mm))),
            );
            dr_op
                .fields
                .insert("depth_ref".into(), EvalVal::Ident("tip".into()));
            if let Some(mdz) = op.fields.get("max_drill_tip_z") {
                dr_op.fields.insert("max_drill_tip_z".into(), mdz.clone());
            }
            // For U-drills, omit inherited flood coolant if user didn't explicitly set coolant,
            // letting `auto_params` pick `through_spindle` when machine supports TSC.
            if drill.is_udrill && !op.fields.contains_key("coolant") {
                dr_op.fields.remove("coolant");
            }
            sub_ops.push(dr_op);

            let pilot_vol_pct = r1(
                ((guard.volume_mm3_per_hole * (n_holes as f64)) / total_vol_mm3 * 100.0)
                    .clamp(1.0, 95.0),
            );
            dispatched.push(MultiToolDispatchEntry {
                tool: drill.name.clone(),
                tool_type: drill.tool_type.clone(),
                dia_mm: r2(drill.dia_mm),
                role: "pilot_drill".into(),
                volume_pct: pilot_vol_pct,
                est_time_s: r1(drill_time_s),
                reason: format!(
                    "Pilot drill Ø{:.1}mm × {:.2}mm ({})",
                    drill.dia_mm, guard.pilot_depth_mm, guard.guard_note
                ),
            });

            let spot_t = dispatched
                .iter()
                .filter(|d| d.role == "spot_drill")
                .map(|d| d.est_time_s)
                .sum::<f64>();
            let blind_meta = if !is_through {
                Some((guard.tip_z_world - op.transform.dz, guard.full_dia_z_world - op.transform.dz))
            } else {
                None
            };
            (
                Some(drill.dia_mm),
                bore_enlarge_time_s,
                spot_t + drill_time_s + bore_enlarge_time_s + tc_penalty,
                blind_meta,
            )
        } else {
            (existing_pilot, single_bore_time_s, single_bore_time_s, None)
        };

    // 8c. Helical `bore` / `circle_mill` op
    let mut bore_op = clone_clean_base_op(op, &op.kind);
    bore_op.fields.remove("max_drill_tip_z");
    bore_op
        .fields
        .insert("tool".into(), EvalVal::Ident(chosen_em.name.clone()));
    if let Some(pdia) = final_pilot_dia {
        bore_op
            .fields
            .insert("pilot_dia".into(), EvalVal::Qty(Quantity::mm(r3(pdia))));
    }
    if let Some((tip_z_loc, full_dia_z_loc)) = blind_pilot_meta {
        bore_op
            .fields
            .insert("_pilot_tip_z".into(), EvalVal::Qty(Quantity::mm(r3(tip_z_loc))));
        bore_op.fields.insert(
            "_pilot_full_dia_z".into(),
            EvalVal::Qty(Quantity::mm(r3(full_dia_z_loc))),
        );
    }
    if emit_finish_pass {
        bore_op.fields.insert(
            "leave_wall".into(),
            EvalVal::Qty(Quantity::mm(eff_leave_wall)),
        );
        bore_op
            .fields
            .insert("finish_pass".into(), EvalVal::Bool(true));
        if !bore_op.fields.contains_key("comp_mode") {
            bore_op
                .fields
                .insert("comp_mode".into(), EvalVal::Ident("wear".into()));
        }
    }
    // Strip stale cutting params if `tools: auto` / multi-tool selected a different tool, unless user explicitly set them.
    if is_auto_pool {
        // Keep user-specified `step_down`, `step_over`, `speed`, `feed`, `finish_feed`, `lead_in`, `comp_mode`, `spring_pass`
    }
    sub_ops.push(bore_op);

    let pilot_pct: f64 = dispatched
        .iter()
        .filter(|d| d.role == "pilot_drill")
        .map(|d| d.volume_pct)
        .sum();
    let bore_pct = r1((100.0 - pilot_pct).max(0.0));
    let mut bore_reason = match final_pilot_dia {
        Some(pd) => format!(
            "Helical enlarge Ø{pd:.1}mm -> Ø{bore_dia:.1}mm × {full_depth_mm:.1}mm"
        ),
        None => format!("Direct helical bore Ø{bore_dia:.1}mm × {full_depth_mm:.1}mm"),
    };
    if !is_through && final_pilot_dia.is_some() {
        bore_reason.push_str(" + flat-bottom floor cleanup");
    }
    if emit_finish_pass {
        bore_reason.push_str(&format!(
            " + finish pass (leave_wall: {eff_leave_wall:.2}mm)"
        ));
    }
    dispatched.push(MultiToolDispatchEntry {
        tool: chosen_em.name.clone(),
        tool_type: chosen_em.tool_type.clone(),
        dia_mm: r2(chosen_em.dia_mm),
        role: "helical_bore".into(),
        volume_pct: bore_pct,
        est_time_s: r1(final_bore_time_s),
        reason: bore_reason,
    });

    let est_total_time_s = r1(total_time_s);
    let est_single_tool_time_s = r1(single_bore_time_s.max(est_total_time_s));
    let time_saved_s = r1((est_single_tool_time_s - est_total_time_s).max(0.0));
    let boundary_label = if n_holes > 1 {
        format!("{n_holes}× Ø{bore_dia:.1}mm {}", op.kind)
    } else {
        format!("Ø{bore_dia:.1}mm {}", op.kind)
    };

    let summary = MultiToolPlanSummary {
        source_line: op.span.line,
        setup_name: setup.title.clone(),
        step_title: op.step_title.clone(),
        boundary: boundary_label,
        policy: policy.as_str().to_string(),
        depth_mm: r2(full_depth_mm),
        total_volume_cm3: r2(total_volume_cm3),
        dispatched,
        skipped,
        est_total_time_s,
        est_single_tool_time_s,
        time_saved_s,
    };

    Some((sub_ops, summary))
}

fn build_derived_hole_subop(src: &ExpandedOp, kind: &str, tool_name: &str) -> ExpandedOp {
    let mut fields = HashMap::new();
    fields.insert("tool".into(), EvalVal::Ident(tool_name.to_string()));
    if let Some(at) = src.fields.get("at") {
        fields.insert("at".into(), at.clone());
    }
    for k in ["coolant", "order", "stages", "skip_stages"] {
        if let Some(v) = src.fields.get(k) {
            fields.insert(k.into(), v.clone());
        }
    }
    ExpandedOp {
        kind: kind.to_string(),
        fields,
        span: src.span,
        transform: src.transform.clone(),
        setup_title: src.setup_title.clone(),
        step_index: src.step_index,
        step_title: src.step_title.clone(),
        op_index: src.op_index,
        macro_trace: src.macro_trace.clone(),
        work_plane: src.work_plane.clone(),
    }
}

// ============================================================================
// ClearNC #84: Automatic Open-Air Entry Pilot Drills for Narrow Closed Slots
// ============================================================================

#[derive(Debug, Clone)]
struct SlotGeomInfo {
    label: String,
    slot_width_mm: f64,
    slot_length_mm: f64,
    has_open_edge: bool,
    /// Ordered candidate world-XY entry points: `[start, midpoint, end]`.
    candidate_entries: Vec<(f64, f64)>,
    /// Optional contour reference for exact signed-distance wall clearance verification.
    contour_name: Option<String>,
}

fn pt_touches_open_stock_edge(
    pt: (f64, f64),
    half_w: f64,
    sb: StockBox2D,
    jaw_blocks_y: bool,
) -> bool {
    let tol = OPEN_FACE_TOL_MM;
    let open_x = (pt.0 - half_w) <= sb.x_min + tol || (pt.0 + half_w) >= sb.x_max - tol;
    let open_y = !jaw_blocks_y
        && ((pt.1 - half_w) <= sb.y_min + tol || (pt.1 + half_w) >= sb.y_max - tol);
    open_x || open_y
}

fn resolve_slot_geom_info(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    op: &ExpandedOp,
    fallback_width_opt: Option<f64>,
    z_bottom_world: f64,
) -> Option<SlotGeomInfo> {
    let stock_box = resolve_setup_stock_box_2d(prog, setup, None);
    let jaw_top_z = q_mm(setup.workholding.get("jaw_top_z"));
    let jaw_blocks_y = jaw_top_z.is_some_and(|jtz| z_bottom_world <= jtz + 0.5);

    // Form A: `path: line from (x1, y1) to (x2, y2)`
    if let Some(EvalVal::LinePath { start, end }) = op.fields.get("path") {
        let p1 = op.transform.apply_xy(start.0, start.1);
        let p2 = op.transform.apply_xy(end.0, end.1);
        let (a, b) = if op.transform.is_reflected() {
            (p2, p1)
        } else {
            (p1, p2)
        };
        let slot_w = q_mm(op.fields.get("width")).or(fallback_width_opt)?;
        let slot_len = (b.0 - a.0).hypot(b.1 - a.1);
        let mid = (0.5 * (a.0 + b.0), 0.5 * (a.1 + b.1));
        let half_w = slot_w * 0.5;
        let has_open_edge = stock_box.is_some_and(|sb| {
            pt_touches_open_stock_edge(a, half_w, sb, jaw_blocks_y)
                || pt_touches_open_stock_edge(b, half_w, sb, jaw_blocks_y)
        });
        let mut cands = vec![a];
        if slot_len > 0.5 {
            cands.push(mid);
            cands.push(b);
        }
        return Some(SlotGeomInfo {
            label: format!("slot W{slot_w:.1}mm × L{slot_len:.1}mm"),
            slot_width_mm: slot_w,
            slot_length_mm: slot_len,
            has_open_edge,
            candidate_entries: cands,
            contour_name: None,
        });
    }

    // Form B: named contour (`path` / `contour` / `boundary`)
    let cname = op
        .fields
        .get("path")
        .or_else(|| op.fields.get("contour"))
        .or_else(|| op.fields.get("boundary"))
        .and_then(EvalVal::as_str)?;
    let cont = prog.contours.get(cname)?;

    // B1: Obround slot contour (`polygon` carrying `from`, `to`, `width`)
    if let Some((p1_loc, p2_loc, width)) = cont.items.iter().find_map(|it| {
        if matches!(it.kind.as_str(), "polygon" | "slot") {
            let p1 = tuple_xy(it.fields.get("from"))?;
            let p2 = tuple_xy(it.fields.get("to"))?;
            let w = q_mm(it.fields.get("width"))?;
            Some((p1, p2, w))
        } else {
            None
        }
    }) {
        let p1 = op.transform.apply_xy(p1_loc.0, p1_loc.1);
        let p2 = op.transform.apply_xy(p2_loc.0, p2_loc.1);
        let (a, b) = if op.transform.is_reflected() {
            (p2, p1)
        } else {
            (p1, p2)
        };
        let slot_len = (b.0 - a.0).hypot(b.1 - a.1);
        let mid = (0.5 * (a.0 + b.0), 0.5 * (a.1 + b.1));
        let half_w = width * 0.5;
        let has_open_edge = stock_box.is_some_and(|sb| {
            pt_touches_open_stock_edge(a, half_w, sb, jaw_blocks_y)
                || pt_touches_open_stock_edge(b, half_w, sb, jaw_blocks_y)
        });
        let mut cands = vec![a];
        if slot_len > 0.5 {
            cands.push(mid);
            cands.push(b);
        }
        return Some(SlotGeomInfo {
            label: cname.to_string(),
            slot_width_mm: width,
            slot_length_mm: slot_len,
            has_open_edge,
            candidate_entries: cands,
            contour_name: Some(cname.to_string()),
        });
    }

    // B2: Rectangular contour
    if cont.items.len() == 1 && cont.items[0].kind == "rect" {
        let it = &cont.items[0];
        let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
        let (w, h) = tuple_xy(it.fields.get("size"))?;
        let ang_deg = q_angle_deg(it.fields.get("angle")).unwrap_or(0.0);
        let (sa, ca) = ang_deg.to_radians().sin_cos();
        let to_world = |lx: f64, ly: f64| -> (f64, f64) {
            let rx = cx + (lx - cx) * ca - (ly - cy) * sa;
            let ry = cy + (lx - cx) * sa + (ly - cy) * ca;
            op.transform.apply_xy(rx, ry)
        };
        let slot_w = w.min(h);
        let slot_len = (w.max(h) - slot_w).max(0.0);
        let half_span = (w.max(h) * 0.5 - slot_w * 0.5).max(0.0);
        let (a, mid, b) = if w >= h {
            (
                to_world(cx - half_span, cy),
                to_world(cx, cy),
                to_world(cx + half_span, cy),
            )
        } else {
            (
                to_world(cx, cy - half_span),
                to_world(cx, cy),
                to_world(cx, cy + half_span),
            )
        };
        let open_edges = stock_box
            .map(|sb| {
                let mut oe = resolve_open_pocket_edges(op, cont, &op.transform, sb, slot_w, 0.0);
                if jaw_blocks_y {
                    oe.pos_y = false;
                    oe.neg_y = false;
                }
                oe
            })
            .unwrap_or_default();
        let mut cands = vec![a];
        if half_span > 0.5 {
            cands.push(mid);
            cands.push(b);
        }
        return Some(SlotGeomInfo {
            label: cname.to_string(),
            slot_width_mm: slot_w,
            slot_length_mm: slot_len,
            has_open_edge: open_edges.any(),
            candidate_entries: cands,
            contour_name: Some(cname.to_string()),
        });
    }

    // B3: General closed polygon contour
    let world_pts = high_res_contour_world_pts(cont, &op.transform)?;
    let (x0, x1, y0, y1) = polygon_bounds(&world_pts)?;
    let dx = (x1 - x0).abs();
    let dy = (y1 - y0).abs();
    let slot_w = dx.min(dy);
    let slot_len = (dx.max(dy) - slot_w).max(0.0);
    let mid = (0.5 * (x0 + x1), 0.5 * (y0 + y1));
    let open_edges = stock_box
        .map(|sb| {
            let mut oe = resolve_open_pocket_edges(op, cont, &op.transform, sb, slot_w, 0.0);
            if jaw_blocks_y {
                oe.pos_y = false;
                oe.neg_y = false;
            }
            oe
        })
        .unwrap_or_default();
    Some(SlotGeomInfo {
        label: cname.to_string(),
        slot_width_mm: slot_w,
        slot_length_mm: slot_len,
        has_open_edge: open_edges.any(),
        candidate_entries: vec![mid],
        contour_name: Some(cname.to_string()),
    })
}

/// Verify entry point `pt` has strict wall clearance `>= d_pilot/2 + leave_wall + 0.25mm` inside slot.
fn slot_entry_point_clears_walls(
    prog: &ExpandedProgram,
    op: &ExpandedOp,
    geom: &SlotGeomInfo,
    pt: (f64, f64),
    d_pilot: f64,
    leave_wall: f64,
) -> bool {
    let req_sd = d_pilot * 0.5 + leave_wall + SLOT_PILOT_WALL_CLEAR_PER_SIDE_MM - 1e-4;
    if let Some(ref cname) = geom.contour_name {
        if let Some(cont) = prog.contours.get(cname) {
            if let Some(sd) = crate::gouge_verify::signed_dist_contour(pt, cont, &op.transform) {
                return sd >= req_sd;
            }
        }
    }
    geom.slot_width_mm * 0.5 >= req_sd
}

/// Estimate closed-slot ramped-entry vs pilot-plunge-entry cutting times (seconds).
#[allow(clippy::too_many_arguments)]
fn estimate_slot_ramp_vs_pilot_s(
    em: &CandidateTool,
    slot_len: f64,
    depth_mm: f64,
    ctx: &PhysicsContext,
) -> (f64, f64) {
    let (vc_min, vc_max) =
        process_health::mill_vc_window_for(&ctx.material, "slot", Some(&em.raw), ctx.is_tsc_op);
    let vc = (vc_min + vc_max) * 0.5;
    let rpm = ((1000.0 * vc) / (PI * em.dia_mm.max(0.5))).clamp(200.0, ctx.max_rpm);
    let fz_bounds = turning_geom::milling_chip_load_bounds_for_envelope(
        &ctx.env,
        "slot",
        &em.tool_type,
        em.dia_mm,
    );
    let fz = (fz_bounds.opt_min + (fz_bounds.opt_max - fz_bounds.opt_min) * 0.45).max(0.008);
    let slot_feed = (rpm * em.flutes * fz).clamp(40.0, 3500.0);

    let (_, mut ap_max) = process_health::mill_ap_window_for(&ctx.material, "slot", em.dia_mm);
    let full_slot_cap = if ctx.work_hardening {
        (em.dia_mm * 0.30).max(0.8)
    } else if ctx.mech_name.contains("Steel") || ctx.mech_name.contains("Iron") {
        (em.dia_mm * 0.55).max(1.5)
    } else {
        (em.dia_mm * 0.90).max(2.0)
    };
    ap_max = ap_max.min(full_slot_cap).min(em.flute_len_mm * 0.85).max(0.4);
    let n_z = (depth_mm / ap_max).ceil().max(1.0);

    // With pre-drilled pilot hole: plunge directly into open pilot + straight cut at full slot feed.
    let plunge_feed = (slot_feed * 0.60).max(60.0);
    let cut_len = slot_len.max(em.dia_mm);
    let t_pilot_slot = n_z * ((ap_max / plunge_feed) * 60.0 + (cut_len / slot_feed) * 60.0 + 0.6);

    // Without pilot hole: closed narrow slot must zigzag ramp at <= 2.5°-3.0° at reduced ramp feed.
    let ramp_deg = if ctx.work_hardening { 2.0_f64 } else { 3.0_f64 };
    let ramp_dist_total = depth_mm / ramp_deg.to_radians().tan();
    let ramp_feed = (slot_feed * 0.50).max(30.0);
    let extra_floor_pass = (cut_len / slot_feed) * 60.0;
    let ramp_reversals = (ramp_dist_total / cut_len.max(2.0)).ceil();
    let t_ramp_slot = (ramp_dist_total / ramp_feed) * 60.0 + extra_floor_pass + ramp_reversals * 0.8;

    (t_ramp_slot.max(t_pilot_slot), t_pilot_slot)
}

/// ClearNC #84: Automatic open-air entry pilot drill planner for narrow closed `slot` ops
/// (activated by `entry: auto` on explicit-tool `slot`, OR `tools: auto` / `tools: [...]` on `slot`).
#[allow(clippy::too_many_arguments)]
fn plan_slot_entry_or_multi_tool(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    op: &ExpandedOp,
    machine: Option<&MachineProfile>,
    prior_holes: &[PriorHoleRecord],
    report: &mut ValidationReport,
) -> Option<(Vec<ExpandedOp>, Option<MultiToolPlanSummary>)> {
    let s_title = setup.title.as_str();
    let st_title = op.step_title.as_str();
    let uses_tools_pool = op.fields.contains_key("tools");
    let mut had_error = false;

    // 1. Validate `tool` vs `tools`
    if uses_tools_pool && op.fields.contains_key("tool") {
        report.add_error(
            "CNC-M15",
            "multi_tool_ambiguous_tool_field",
            "Operation 'slot' specifies both 'tool' and 'tools' — use either a single 'tool' or a multi-tool 'tools' pool, not both.",
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Remove 'tool:' when using multi-tool 'tools: [...]' or 'tools: auto'."),
        );
        had_error = true;
    }

    // 2. Validate `optimize`
    let policy = match op.fields.get("optimize") {
        None => MultiToolPolicy::Balanced,
        Some(v) => match v.as_str().and_then(MultiToolPolicy::parse) {
            Some(p) => p,
            None => {
                report.add_error(
                    "CNC-VAL",
                    "invalid_multi_tool_optimize",
                    "Operation 'slot' field 'optimize' must be one of: balanced, fastest, tool_life.",
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Use `optimize: balanced` (default), `optimize: fastest`, or `optimize: tool_life`."),
                );
                had_error = true;
                MultiToolPolicy::Balanced
            }
        },
    };

    // 3. Gather candidate endmills and drills
    let mut endmill_names: Vec<String> = Vec::new();
    let mut drill_names: Vec<String> = Vec::new();
    let mut explicit_spot_names: Vec<String> = Vec::new();

    if uses_tools_pool {
        match op.fields.get("tools") {
            Some(v) if v.as_str().is_some_and(|s| s.eq_ignore_ascii_case("auto")) => {
                for tname in &prog.tools_declared {
                    if let Some(tmap) = prog.tools.get(tname) {
                        let ttype = tmap.get("type").and_then(EvalVal::as_str).unwrap_or("");
                        if is_compatible_endmill_type(ttype) {
                            endmill_names.push(tname.clone());
                        } else if is_compatible_pilot_drill_type(ttype) {
                            drill_names.push(tname.clone());
                        } else if is_compatible_spot_drill_type(ttype) {
                            explicit_spot_names.push(tname.clone());
                        }
                    }
                }
                if endmill_names.is_empty() {
                    report.add_error(
                        "CNC-M15",
                        "multi_tool_no_compatible_tools",
                        "Operation 'slot' uses 'tools: auto', but no compatible endmill is declared in 'tools'.",
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some("Declare at least one flat_end_mill / bull_nose_end_mill / roughing_end_mill."),
                    );
                    had_error = true;
                }
            }
            Some(EvalVal::List(items)) => {
                if items.is_empty() {
                    report.add_error(
                        "CNC-M15",
                        "multi_tool_empty_pool",
                        "Operation 'slot' field 'tools' cannot be an empty list.",
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                    had_error = true;
                }
                let mut seen: HashSet<String> = HashSet::new();
                for item in items {
                    let Some(tname) = item.as_str() else {
                        report.add_error(
                            "CNC-M15",
                            "multi_tool_invalid_entry",
                            "Operation 'slot' field 'tools' entries must be tool identifiers.",
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            None,
                        );
                        had_error = true;
                        continue;
                    };
                    if !seen.insert(tname.to_string()) {
                        continue;
                    }
                    let Some(tmap) = prog.tools.get(tname) else {
                        report.add_error(
                            "CNC-U10",
                            "unknown_tool",
                            format!("Tool '{tname}' referenced in 'slot' tools list is not declared in 'tools'."),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            None,
                        );
                        had_error = true;
                        continue;
                    };
                    let ttype = tmap.get("type").and_then(EvalVal::as_str).unwrap_or("");
                    if is_compatible_endmill_type(ttype) {
                        endmill_names.push(tname.to_string());
                    } else if is_compatible_pilot_drill_type(ttype) {
                        drill_names.push(tname.to_string());
                    } else if is_compatible_spot_drill_type(ttype) {
                        explicit_spot_names.push(tname.to_string());
                    } else {
                        report.add_error(
                            "CNC-M15",
                            "multi_tool_incompatible_cutter",
                            format!(
                                "Tool '{tname}' (type '{ttype}') is not compatible with multi-tool 'slot' (allowed: flat_end_mill, roughing_end_mill, bull_nose_end_mill, twist_drill, u_drill, indexable_drill, spot_drill, center_drill)."
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            None,
                        );
                        had_error = true;
                    }
                }
                if !had_error && endmill_names.is_empty() {
                    report.add_error(
                        "CNC-M15",
                        "multi_tool_no_compatible_tools",
                        "Operation 'slot' multi-tool pool must include at least one solid endmill.",
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                    had_error = true;
                }
            }
            _ => {
                report.add_error(
                    "CNC-M15",
                    "multi_tool_invalid_tools_field",
                    "Operation 'slot' field 'tools' must be a list of tool names or `auto`.",
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    None,
                );
                had_error = true;
            }
        }
    } else {
        // Explicit `tool: <name>` with `entry: auto`: search entire declared crib for safe owned drills!
        let Some(tname) = op.fields.get("tool").and_then(EvalVal::as_str) else {
            // Let standard validator report missing tool.
            let mut passthrough = op.clone();
            passthrough.fields.remove("entry");
            return Some((vec![passthrough], None));
        };
        if !prog.tools.contains_key(tname) {
            // Let standard validator report unknown tool cleanly.
            return Some((vec![op.clone()], None));
        }
        endmill_names.push(tname.to_string());
        for dname in &prog.tools_declared {
            if let Some(tmap) = prog.tools.get(dname) {
                let ttype = tmap.get("type").and_then(EvalVal::as_str).unwrap_or("");
                if is_compatible_pilot_drill_type(ttype) {
                    drill_names.push(dname.clone());
                } else if is_compatible_spot_drill_type(ttype) {
                    explicit_spot_names.push(dname.clone());
                }
            }
        }
    }

    if had_error {
        return None;
    }

    let z_top_local = q_mm(op.fields.get("z_top")).unwrap_or(0.0);
    let z_bottom_local = q_mm(op.fields.get("z_bottom"))
        .or_else(|| q_mm(op.fields.get("depth")).map(|d| z_top_local - d.abs()))
        .unwrap_or(z_top_local - 6.0);
    let z_top_world = z_top_local + op.transform.dz;
    let z_bottom_world = z_bottom_local + op.transform.dz;
    let full_depth_mm = (z_top_local - z_bottom_local).abs().max(0.1);
    let leave_wall = q_mm(op.fields.get("leave_wall")).unwrap_or(0.0).max(0.0);

    let decl_order_map: HashMap<&str, usize> = prog
        .tools_declared
        .iter()
        .enumerate()
        .map(|(i, n)| (n.as_str(), i))
        .collect();

    let build_em = |name: &str| -> CandidateTool {
        let tmap = &prog.tools[name];
        let tool_type = tmap
            .get("type")
            .and_then(EvalVal::as_str)
            .unwrap_or("flat_end_mill")
            .to_string();
        let dia_mm = q_mm(tmap.get("dia")).unwrap_or(6.0).max(0.5);
        let flutes = q_count(tmap.get("flutes")).unwrap_or(4.0).max(1.0);
        let flute_len_mm = q_mm(tmap.get("flute_len")).unwrap_or(dia_mm * 2.5);
        let reach_mm = q_mm(tmap.get("reach"))
            .or_else(|| q_mm(tmap.get("max_reach")))
            .unwrap_or(flute_len_mm * 1.15);
        let holder_dia_mm = q_mm(tmap.get("holder_dia")).unwrap_or(dia_mm);
        let center_cutting = tmap
            .get("center_cutting")
            .and_then(EvalVal::as_bool)
            .unwrap_or(true);
        CandidateTool {
            name: name.to_string(),
            tool_type,
            dia_mm,
            radius_mm: dia_mm * 0.5,
            flutes,
            flute_len_mm,
            reach_mm,
            holder_dia_mm,
            center_cutting,
            is_face_mill: false,
            decl_order: *decl_order_map.get(name).unwrap_or(&999),
            raw: tmap.clone(),
        }
    };

    // For explicit-tool `slot`, fallback slot width is the endmill's diameter when `path: line` omits `width`.
    let explicit_em_dia = (!uses_tools_pool)
        .then(|| build_em(&endmill_names[0]).dia_mm);

    let Some(geom) = resolve_slot_geom_info(prog, setup, op, explicit_em_dia, z_bottom_world) else {
        if uses_tools_pool {
            report.add_error(
                "CNC-M15",
                "multi_tool_missing_slot_width",
                "Multi-tool 'slot' requires either a named 'contour' or 'path: line ...' with explicit 'width:'.",
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Add `width: <mm>` or reference a named obround/rect slot contour."),
            );
            return None;
        }
        let mut passthrough = op.clone();
        passthrough.fields.remove("entry");
        return Some((vec![passthrough], None));
    };

    let eff_slot_width = (geom.slot_width_mm - 2.0 * leave_wall).max(0.1);
    let phys_ctx = PhysicsContext::new(prog, setup, op, machine);
    let clearance = DrillClearanceContext::from_setup(prog, setup, op);
    let is_through = clearance.is_through(z_bottom_world);

    // 4. Select slot endmill (if `tools:` pool) or use explicit `tool:`
    let mut skipped: Vec<MultiToolSkipEntry> = Vec::new();
    let chosen_em = if uses_tools_pool {
        let mut eligible_ems: Vec<CandidateTool> = Vec::new();
        for ename in &endmill_names {
            let em = build_em(ename);
            if em.dia_mm > eff_slot_width + 1e-4 {
                skipped.push(MultiToolSkipEntry {
                    tool: em.name,
                    tool_type: em.tool_type,
                    dia_mm: r2(em.dia_mm),
                    reason: format!(
                        "Ø{:.1}mm exceeds effective slot width {eff_slot_width:.1}mm",
                        em.dia_mm
                    ),
                });
                continue;
            }
            if em.reach_mm + 1e-4 < full_depth_mm {
                skipped.push(MultiToolSkipEntry {
                    tool: em.name,
                    tool_type: em.tool_type,
                    dia_mm: r2(em.dia_mm),
                    reason: format!(
                        "reach {:.1}mm < slot depth {full_depth_mm:.1}mm",
                        em.reach_mm
                    ),
                });
                continue;
            }
            eligible_ems.push(em);
        }
        if eligible_ems.is_empty() {
            report.add_error(
                "CNC-M15",
                "multi_tool_no_eligible_endmill",
                format!(
                    "No eligible endmill fits slot '{}' (effective width {eff_slot_width:.1}mm, depth {full_depth_mm:.1}mm).",
                    geom.label
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Declare an endmill with dia <= slot width and reach >= slot depth."),
            );
            return None;
        }
        eligible_ems.sort_by(|a, b| {
            let a_flat = !is_through && a.tool_type == "flat_end_mill";
            let b_flat = !is_through && b.tool_type == "flat_end_mill";
            let a_flute_ok = a.flute_len_mm + 1e-4 >= full_depth_mm;
            let b_flute_ok = b.flute_len_mm + 1e-4 >= full_depth_mm;
            b_flat
                .cmp(&a_flat)
                .then_with(|| b_flute_ok.cmp(&a_flute_ok))
                .then_with(|| b.dia_mm.total_cmp(&a.dia_mm))
                .then_with(|| a.decl_order.cmp(&b.decl_order))
        });
        let best = eligible_ems[0].clone();
        for other in eligible_ems.iter().skip(1) {
            skipped.push(MultiToolSkipEntry {
                tool: other.name.clone(),
                tool_type: other.tool_type.clone(),
                dia_mm: r2(other.dia_mm),
                reason: format!(
                    "Superseded by Ø{:.1}mm '{}' for slot '{}'",
                    best.dia_mm, best.name, geom.label
                ),
            });
        }
        best
    } else {
        build_em(&endmill_names[0])
    };

    // 5. Evaluate eligibility for automatic open-air entry pilot drill (#84)
    let explicit_entry_override = has_explicit_slot_entry_override(op);
    let is_narrow_slot = chosen_em.dia_mm > NARROW_SLOT_TOOL_RATIO * geom.slot_width_mm + 1e-6;
    let pilot_min_dia = 0.50 * chosen_em.dia_mm;
    let pilot_max_dia = eff_slot_width - 2.0 * SLOT_PILOT_WALL_CLEAR_PER_SIDE_MM;

    let (t_ramp_slot_s, t_pilot_slot_s) =
        estimate_slot_ramp_vs_pilot_s(&chosen_em, geom.slot_length_mm, full_depth_mm, &phys_ctx);

    let mut chosen_pilot: Option<(
        DrillCandidate,
        (f64, f64),
        GuardedPilotDepth,
        Option<SelectedSpotDrill>,
        f64,
    )> = None;

    let skip_all_reason: Option<String> = if explicit_entry_override {
        Some("User specified explicit slot entry strategy — pilot drill not injected".into())
    } else if geom.has_open_edge {
        Some("Slot has an open stock edge — horizontal open-air entry available without pilot drill".into())
    } else if !is_narrow_slot {
        Some(format!(
            "Slot width {:.1}mm allows direct ramped/helical entry (Ø{:.1}mm <= 70% of width)",
            geom.slot_width_mm, chosen_em.dia_mm
        ))
    } else if pilot_max_dia < pilot_min_dia - 1e-6 {
        Some(format!(
            "No valid pilot window (min {pilot_min_dia:.1}mm > max {pilot_max_dia:.1}mm with 0.25mm wall clearance/side)"
        ))
    } else {
        None
    };

    if let Some(reason) = skip_all_reason {
        if uses_tools_pool {
            for dname in &drill_names {
                let d = build_drill_candidate(
                    dname,
                    &prog.tools[dname],
                    *decl_order_map.get(dname.as_str()).unwrap_or(&999),
                );
                skipped.push(MultiToolSkipEntry {
                    tool: d.name,
                    tool_type: d.tool_type,
                    dia_mm: r2(d.dia_mm),
                    reason: reason.clone(),
                });
            }
        }
    } else {
        // Check if any candidate entry point already has a prior coaxial pilot drill.
        let already_piloted = geom.candidate_entries.iter().any(|&pt| {
            existing_coaxial_pilot_dia(
                prior_holes,
                &[pt],
                pilot_min_dia,
                z_top_world,
                z_bottom_world,
            )
            .is_some()
        });

        if !already_piloted {
            let mut eligible_drills: Vec<(DrillCandidate, (f64, f64), GuardedPilotDepth)> = Vec::new();
            for dname in &drill_names {
                let d = build_drill_candidate(
                    dname,
                    &prog.tools[dname],
                    *decl_order_map.get(dname.as_str()).unwrap_or(&999),
                );
                if d.dia_mm < pilot_min_dia - 1e-6 || d.dia_mm > pilot_max_dia + 1e-6 {
                    skipped.push(MultiToolSkipEntry {
                        tool: d.name,
                        tool_type: d.tool_type,
                        dia_mm: r2(d.dia_mm),
                        reason: format!(
                            "Ø{:.1}mm outside safe slot entry pilot window ({pilot_min_dia:.1}–{pilot_max_dia:.1}mm)",
                            d.dia_mm
                        ),
                    });
                    continue;
                }

                // Pick best centerline entry point (prefer start point, fall back to midpoint/end
                // if blocked by under-supports or tight geometry) with full wall clearance >= 0.25mm/side.
                let mut best_pt_guard: Option<((f64, f64), GuardedPilotDepth, usize)> = None;
                let mut last_err = String::from("no slot entry point clears walls by >= 0.25mm per side");
                for (pt_rank, &pt) in geom.candidate_entries.iter().enumerate() {
                    if !slot_entry_point_clears_walls(prog, op, &geom, pt, d.dia_mm, leave_wall) {
                        continue;
                    }
                    match compute_guarded_pilot_depth(
                        d.dia_mm,
                        d.tip_angle_deg,
                        d.is_udrill,
                        &[pt],
                        z_top_world,
                        z_bottom_world,
                        &clearance,
                    ) {
                        Ok(g) => {
                            let better = match &best_pt_guard {
                                None => true,
                                Some((_, prev_g, prev_rank)) => {
                                    // Always prefer an entry point completely clear of under-supports!
                                    (!g.hit_under_support && prev_g.hit_under_support)
                                        || (g.hit_under_support == prev_g.hit_under_support
                                            && (g.pilot_depth_mm > prev_g.pilot_depth_mm + 0.20
                                                || ((g.pilot_depth_mm - prev_g.pilot_depth_mm).abs() <= 0.20
                                                    && pt_rank < *prev_rank)))
                                }
                            };
                            if better {
                                best_pt_guard = Some((pt, g, pt_rank));
                            }
                        }
                        Err(why) => {
                            last_err = why;
                        }
                    }
                }

                let Some((entry_pt, guarded, _)) = best_pt_guard else {
                    skipped.push(MultiToolSkipEntry {
                        tool: d.name,
                        tool_type: d.tool_type,
                        dia_mm: r2(d.dia_mm),
                        reason: last_err,
                    });
                    continue;
                };

                if let Err(why) =
                    check_drill_envelope_and_reach(&d, guarded.pilot_depth_mm, op, machine, &phys_ctx)
                {
                    skipped.push(MultiToolSkipEntry {
                        tool: d.name,
                        tool_type: d.tool_type,
                        dia_mm: r2(d.dia_mm),
                        reason: why,
                    });
                    continue;
                }
                eligible_drills.push((d, entry_pt, guarded));
            }

            eligible_drills.sort_by(|(a, _, _), (b, _, _)| {
                b.dia_mm
                    .total_cmp(&a.dia_mm)
                    .then_with(|| drill_substrate_rank(b).cmp(&drill_substrate_rank(a)))
                    .then_with(|| a.decl_order.cmp(&b.decl_order))
            });

            if let Some((best_drill, best_pt, best_guard)) = eligible_drills.first().cloned() {
                for (other, _, _) in eligible_drills.iter().skip(1) {
                    skipped.push(MultiToolSkipEntry {
                        tool: other.name.clone(),
                        tool_type: other.tool_type.clone(),
                        dia_mm: r2(other.dia_mm),
                        reason: format!(
                            "Smaller than selected Ø{:.1}mm '{}' entry pilot drill",
                            best_drill.dia_mm, best_drill.name
                        ),
                    });
                }

                let spot_opt = maybe_select_spot_drill(
                    prog,
                    &explicit_spot_names,
                    &best_drill,
                    best_guard.pilot_depth_mm,
                    1,
                    &[best_pt],
                    prior_holes,
                    &phys_ctx,
                );
                let drill_time_s = estimate_pilot_drill_time_s(
                    &best_drill,
                    best_guard.pilot_depth_mm,
                    1,
                    &phys_ctx,
                );
                let spot_time_and_tc = spot_opt
                    .as_ref()
                    .map_or(0.0, |s| s.est_time_s + TOOL_CHANGE_PENALTY_S);
                let plan_a_total_s =
                    spot_time_and_tc + drill_time_s + TOOL_CHANGE_PENALTY_S + t_pilot_slot_s;

                let is_tough_material = phys_ctx.work_hardening
                    || phys_ctx.mech_name.contains("Steel")
                    || phys_ctx.mech_name.contains("Iron")
                    || phys_ctx.mech_name.contains("Titanium");
                let high_risk_narrow_ramp = (is_tough_material
                    && full_depth_mm >= chosen_em.dia_mm * 1.25)
                    || full_depth_mm >= chosen_em.dia_mm * 1.8
                    || (geom.slot_length_mm <= chosen_em.dia_mm * 2.0
                        && full_depth_mm >= chosen_em.dia_mm * 0.9);
                let deep_enough = full_depth_mm >= 3.5;

                let should_dispatch_pilot = deep_enough
                    && match policy {
                        MultiToolPolicy::Fastest => plan_a_total_s < t_ramp_slot_s - 0.1,
                        MultiToolPolicy::Balanced => {
                            plan_a_total_s < t_ramp_slot_s - 0.1 || high_risk_narrow_ramp
                        }
                        MultiToolPolicy::ToolLife => {
                            plan_a_total_s < t_ramp_slot_s * 1.35
                                || full_depth_mm >= chosen_em.dia_mm * 0.75
                        }
                    };

                if should_dispatch_pilot {
                    chosen_pilot = Some((best_drill, best_pt, best_guard, spot_opt, drill_time_s));
                } else {
                    let tc_total = TOOL_CHANGE_PENALTY_S
                        + if spot_opt.is_some() { TOOL_CHANGE_PENALTY_S } else { 0.0 };
                    skipped.push(MultiToolSkipEntry {
                        tool: best_drill.name,
                        tool_type: best_drill.tool_type,
                        dia_mm: r2(best_drill.dia_mm),
                        reason: format!(
                            "Shallow closed slot ({full_depth_mm:.1}mm) — ramp entry beats {tc_total:.0}s tool-change penalty (policy: {})",
                            policy.as_str()
                        ),
                    });
                }
            }
        }
    }

    // 6. Emit sub-ops and MultiToolPlanSummary
    let slot_area_mm2 =
        geom.slot_length_mm * geom.slot_width_mm + PI * (geom.slot_width_mm * 0.5).powi(2);
    let total_vol_mm3 = (slot_area_mm2 * full_depth_mm).max(1.0);
    let total_volume_cm3 = total_vol_mm3 / 1000.0;

    let mut sub_ops: Vec<ExpandedOp> = Vec::new();
    let mut dispatched: Vec<MultiToolDispatchEntry> = Vec::new();
    let mut slot_op = clone_clean_base_op(op, "slot");
    slot_op.fields.remove("max_drill_tip_z");
    slot_op
        .fields
        .insert("tool".into(), EvalVal::Ident(chosen_em.name.clone()));
    // Strip `entry: auto` so downstream compiler/validator sees clean entry state
    if is_entry_auto(&slot_op) {
        slot_op.fields.remove("entry");
    }

    let (slot_time_s, total_time_s) =
        if let Some((drill, entry_pt, guard, spot_opt, drill_time_s)) = chosen_pilot {
            let mut tc_penalty = TOOL_CHANGE_PENALTY_S;
            let world_at_val = EvalVal::List(vec![EvalVal::Tuple(vec![
                EvalVal::Qty(Quantity::mm(r3(entry_pt.0))),
                EvalVal::Qty(Quantity::mm(r3(entry_pt.1))),
            ])]);
            let entry_tf = Transform2D {
                dz: op.transform.dz,
                label: op.transform.label.clone(),
                ..Transform2D::default()
            };

            if let Some(spot) = spot_opt {
                tc_penalty += TOOL_CHANGE_PENALTY_S;
                let mut sp_op = build_derived_hole_subop(op, "spot_drill", &spot.name);
                sp_op.transform = entry_tf.clone();
                sp_op.fields.insert("at".into(), world_at_val.clone());
                sp_op
                    .fields
                    .insert("z_top".into(), EvalVal::Qty(Quantity::mm(r3(z_top_local))));
                sp_op.fields.insert(
                    "depth".into(),
                    EvalVal::Qty(Quantity::mm(r3(spot.spot_depth_mm))),
                );
                sub_ops.push(sp_op);
                dispatched.push(MultiToolDispatchEntry {
                    tool: spot.name,
                    tool_type: spot.tool_type,
                    dia_mm: spot.dia_mm,
                    role: "spot_drill".into(),
                    volume_pct: 0.0,
                    est_time_s: r1(spot.est_time_s),
                    reason: spot.reason,
                });
            }

            let mut dr_op = build_derived_hole_subop(op, "drill", &drill.name);
            dr_op.transform = entry_tf;
            dr_op.fields.insert("at".into(), world_at_val);
            dr_op
                .fields
                .insert("z_top".into(), EvalVal::Qty(Quantity::mm(r3(z_top_local))));
            dr_op.fields.insert(
                "depth".into(),
                EvalVal::Qty(Quantity::mm(r3(guard.pilot_depth_mm))),
            );
            dr_op
                .fields
                .insert("depth_ref".into(), EvalVal::Ident("tip".into()));
            if let Some(mdz) = op.fields.get("max_drill_tip_z") {
                dr_op.fields.insert("max_drill_tip_z".into(), mdz.clone());
            }
            if drill.is_udrill && !op.fields.contains_key("coolant") {
                dr_op.fields.remove("coolant");
            }
            sub_ops.push(dr_op);

            // Attach internal entry-pilot metadata onto `slot_op` for optimizer, validator,
            // auto_params transparency, and open-air plunge compiler integration.
            slot_op.fields.insert(
                "_entry_pilot_xy".into(),
                EvalVal::Tuple(vec![
                    EvalVal::Qty(Quantity::mm(r3(entry_pt.0))),
                    EvalVal::Qty(Quantity::mm(r3(entry_pt.1))),
                ]),
            );
            slot_op.fields.insert(
                "_entry_pilot_dia".into(),
                EvalVal::Qty(Quantity::mm(r3(drill.dia_mm))),
            );
            slot_op.fields.insert(
                "_entry_pilot_tip_z".into(),
                EvalVal::Qty(Quantity::mm(r3(guard.tip_z_world - op.transform.dz))),
            );
            slot_op.fields.insert(
                "_entry_pilot_full_dia_z".into(),
                EvalVal::Qty(Quantity::mm(r3(guard.full_dia_z_world - op.transform.dz))),
            );
            slot_op
                .fields
                .insert("_entry_pilot_tool".into(), EvalVal::Str(drill.name.clone()));
            slot_op.fields.insert(
                "_entry_pilot_guard".into(),
                EvalVal::Str(guard.guard_note.clone()),
            );

            let pilot_vol_pct = r1((guard.volume_mm3_per_hole / total_vol_mm3 * 100.0).clamp(1.0, 85.0));
            dispatched.push(MultiToolDispatchEntry {
                tool: drill.name.clone(),
                tool_type: drill.tool_type.clone(),
                dia_mm: r2(drill.dia_mm),
                role: "entry_pilot".into(),
                volume_pct: pilot_vol_pct,
                est_time_s: r1(drill_time_s),
                reason: format!(
                    "Open-air entry pilot Ø{:.1}mm at ({:.1}, {:.1}) × {:.2}mm ({})",
                    drill.dia_mm, entry_pt.0, entry_pt.1, guard.pilot_depth_mm, guard.guard_note
                ),
            });

            let spot_t: f64 = dispatched
                .iter()
                .filter(|d| d.role == "spot_drill")
                .map(|d| d.est_time_s)
                .sum();
            (
                t_pilot_slot_s,
                spot_t + drill_time_s + t_pilot_slot_s + tc_penalty,
            )
        } else {
            (t_ramp_slot_s, t_ramp_slot_s)
        };

    let has_entry_pilot = slot_op.fields.contains_key("_entry_pilot_xy");
    sub_ops.push(slot_op);

    let pilot_pct: f64 = dispatched
        .iter()
        .filter(|d| d.role == "entry_pilot")
        .map(|d| d.volume_pct)
        .sum();
    let slot_pct = r1((100.0 - pilot_pct).max(0.0));
    let slot_reason = if has_entry_pilot {
        format!(
            "Plunge into cleared entry pilot and mill narrow closed slot '{}' (W{:.1}mm × {full_depth_mm:.1}mm)",
            geom.label, geom.slot_width_mm
        )
    } else if geom.has_open_edge {
        format!(
            "Open-edge horizontal entry slot '{}' (W{:.1}mm × {full_depth_mm:.1}mm)",
            geom.label, geom.slot_width_mm
        )
    } else {
        format!(
            "Ramped entry slot '{}' (W{:.1}mm × {full_depth_mm:.1}mm)",
            geom.label, geom.slot_width_mm
        )
    };
    dispatched.push(MultiToolDispatchEntry {
        tool: chosen_em.name.clone(),
        tool_type: chosen_em.tool_type.clone(),
        dia_mm: r2(chosen_em.dia_mm),
        role: "slot_mill".into(),
        volume_pct: slot_pct,
        est_time_s: r1(slot_time_s),
        reason: slot_reason,
    });

    // Emit MultiToolPlanSummary whenever `tools:` was used OR an entry pilot was injected
    // (or drills were considered & skipped under `entry: auto`).
    let emit_summary = uses_tools_pool || has_entry_pilot || !skipped.is_empty();
    let summary_opt = if emit_summary {
        let est_total_time_s = r1(total_time_s);
        let est_single_tool_time_s = r1(t_ramp_slot_s.max(est_total_time_s));
        let time_saved_s = r1((est_single_tool_time_s - est_total_time_s).max(0.0));
        Some(MultiToolPlanSummary {
            source_line: op.span.line,
            setup_name: setup.title.clone(),
            step_title: op.step_title.clone(),
            boundary: geom.label,
            policy: policy.as_str().to_string(),
            depth_mm: r2(full_depth_mm),
            total_volume_cm3: r2(total_volume_cm3),
            dispatched,
            skipped,
            est_total_time_s,
            est_single_tool_time_s,
            time_saved_s,
        })
    } else {
        None
    };

    Some((sub_ops, summary_opt))
}

#[cfg(test)]
mod bore_flute_tests {
    use crate::compile_program_with_pickup_mode;

    #[test]
    fn bore_auto_skips_short_flute_unrelieved_endmill() {
        let src = r#"clearnc v1
program "Bore_Flute_Guard" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 100mm, 45mm) }
tools {
  tool em12_short { type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 20mm, reach: 50mm, shank_dia: 12mm, center_cutting: true }
  tool em10_long { type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 42mm, reach: 50mm, shank_dia: 10mm, center_cutting: true }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -37mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Deep Bore" {
    bore {
      tools: auto
      at: [(0mm, 0mm)]
      dia: 20mm
      z_top: 0mm
      z_bottom: -35mm
      coolant: flood
    }
  }
}
"#;
        let res = compile_program_with_pickup_mode(
            src,
            Some("haas_vf2ss"),
            None,
            None,
            Some(true),
            Some("standard"),
            None,
            None,
        );
        assert!(res.ok, "{}", res.validation.format_human());
        let plan = res.motion_plan.expect("motion_plan");
        assert!(
            plan.tools_used.iter().any(|t| t == "em10_long"),
            "expected em10_long to be selected, got {:?}",
            plan.tools_used
        );
        assert!(
            !plan.tools_used.iter().any(|t| t == "em12_short"),
            "short-flute unrelieved em12_short must not be picked for 35mm bore, got {:?}",
            plan.tools_used
        );
    }
}
