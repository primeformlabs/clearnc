//! Dependency-Safe Tool-Change Optimizer for ClearNC v1.
//!
//! Runs on `ExpandedProgram` after static validation and before lowering/simulation.
//! Within each setup:
//! 1. Splits ops at hard barriers (`clamp_swap`, `dwell`, `face`, `face_mill`, `part_off`, and steps marked `(order: strict)`).
//! 2. Builds a strict precedence DAG inside each barrier-free region preserving:
//!    - Intra-instance macro / feature order (`spot_drill -> drill -> tap`, `bore_rough -> bore_finish`, etc.)
//!    - Shared `(x, y)` hole coordinates
//!    - Shared named `contour` / `boundary` / `islands` / `path`
//!    - Shared lathe `profile` and lathe process sequencing (`turn_* -> groove/thread`, `drill -> bore_*`)
//! 3. Runs a deterministic greedy minimum-tool-change topological scheduler that prefers ready ops
//!    matching `current_tool` (in earliest original order) before switching to the earliest ready op's tool.

use std::collections::HashSet;

use serde::{Deserialize, Serialize};

use crate::expander::{EvalVal, ExpandedOp, ExpandedProgram, ExpandedSetup, ExpandedStep};
use crate::validator::resolve_op_points;

pub const TOOL_CHANGE_SECONDS: f64 = 6.0;

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct OptimizationSummary {
    pub policy: String,
    pub tool_changes_before: usize,
    pub tool_changes_after: usize,
    pub tool_changes_saved: usize,
    pub time_saved_seconds: f64,
    pub reordered_ops: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub station_count: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub multi_vise_tool_changes_saved: Option<usize>,
}

#[derive(Debug, Clone)]
struct FlatOp {
    op: ExpandedOp,
    orig_idx: usize,
    step_strict: bool,
}

pub fn optimize_program(
    prog: &ExpandedProgram,
    override_optimize: Option<bool>,
) -> (ExpandedProgram, OptimizationSummary) {
    let mut out = prog.clone();
    let prog_default_batched = prog.tool_order.as_deref() != Some("strict");

    let mut total_before = 0usize;
    let mut total_after = 0usize;
    let mut total_reordered = 0usize;
    let mut any_batched = false;
    let mut total_multi_stations = 0usize;
    let mut total_multi_vise_saved = 0usize;
    let mut any_multi_vise = false;

    for setup in &mut out.setups {
        let declared_batched = match setup.safety.get("tool_order").and_then(EvalVal::as_str) {
            Some("strict") => false,
            Some("batched") => true,
            _ => prog_default_batched,
        };
        // Explicit `tool_order: strict` in the program or setup safety is ALWAYS respected,
        // even when Studio/caller defaults to Batch Tools (`Some(true)`).
        // Explicit `Some(false)` (e.g. clicking Strict Order in Studio) forces strict globally.
        let setup_policy_batched = match override_optimize {
            Some(false) => false,
            Some(true) | None => declared_batched,
        };

        let multi_offsets = if prog.flavor == "mill_3axis" {
            crate::datum_frame::resolve_setup_work_offsets(setup)
        } else {
            Vec::new()
        };
        let n_stations = multi_offsets.len().max(1);
        let is_multi_vise = multi_offsets.len() >= crate::datum_frame::MIN_MULTI_VISE_STATIONS;
        let station_order = crate::datum_frame::resolve_station_order(setup);

        let flat = flatten_setup(setup);
        let before_single = count_tool_changes(&flat);

        if setup_policy_batched {
            any_batched = true;
        }
        let after_single = if !setup_policy_batched || flat.len() <= 1 {
            before_single
        } else {
            let scheduled = optimize_setup_ops(&flat, prog);
            let after = count_tool_changes(&scheduled);
            for (new_idx, fop) in scheduled.iter().enumerate() {
                if fop.orig_idx != new_idx {
                    total_reordered += 1;
                }
            }
            setup.steps = rebuild_steps(&scheduled);
            after
        };

        if is_multi_vise {
            any_multi_vise = true;
            total_multi_stations += n_stations;
            let flat_after = flatten_setup(setup);
            let before_multi = count_by_station_tool_changes(&flat, before_single, n_stations);
            let by_station_after = count_by_station_tool_changes(&flat_after, after_single, n_stations);
            match station_order {
                crate::datum_frame::StationOrder::ByTool => {
                    total_before += before_multi;
                    total_after += after_single;
                    total_multi_vise_saved += by_station_after.saturating_sub(after_single);
                }
                crate::datum_frame::StationOrder::ByStation => {
                    total_before += before_multi;
                    total_after += by_station_after;
                }
            }
        } else {
            total_before += before_single;
            total_after += after_single;
        }
    }

    let saved = total_before.saturating_sub(total_after);
    let policy = if any_batched { "batched" } else { "strict" };

    let summary = OptimizationSummary {
        policy: policy.to_string(),
        tool_changes_before: total_before,
        tool_changes_after: total_after,
        tool_changes_saved: saved,
        time_saved_seconds: ((saved as f64) * TOOL_CHANGE_SECONDS * 100.0).round() / 100.0,
        reordered_ops: total_reordered,
        station_count: if any_multi_vise { Some(total_multi_stations) } else { None },
        multi_vise_tool_changes_saved: if any_multi_vise {
            Some(total_multi_vise_saved)
        } else {
            None
        },
    };

    (out, summary)
}

/// Exact tool-change count when running a setup station-by-station across `n_stations`:
/// if the setup starts and ends with the same tool (including single-tool setups),
/// station transitions skip a redundant tool change.
fn count_by_station_tool_changes(ops: &[FlatOp], single_tc: usize, n_stations: usize) -> usize {
    if n_stations <= 1 || single_tc <= 1 {
        return single_tc;
    }
    let mut first_tool: Option<&str> = None;
    let mut last_tool: Option<&str> = None;
    for fop in ops {
        if matches!(
            fop.op.kind.as_str(),
            "clamp_swap" | "tailstock" | "dwell" | "optional_stop" | "datum_pickup" | "reclamp" | "locate_datum"
                | "bar_stop" | "check_tool" | "probe_adjust"
        ) {
            continue;
        }
        if let Some(t) = op_tool(&fop.op) {
            if first_tool.is_none() {
                first_tool = Some(t);
            }
            last_tool = Some(t);
        }
    }
    if first_tool.is_some() && first_tool == last_tool {
        single_tc + (n_stations - 1) * single_tc.saturating_sub(1)
    } else {
        single_tc * n_stations
    }
}

fn flatten_setup(setup: &ExpandedSetup) -> Vec<FlatOp> {
    let mut out = Vec::new();
    for st in &setup.steps {
        let step_strict = st.order.as_deref() == Some("strict");
        for op in &st.ops {
            let orig_idx = out.len();
            out.push(FlatOp {
                op: op.clone(),
                orig_idx,
                step_strict,
            });
        }
    }
    out
}

fn op_tool(op: &ExpandedOp) -> Option<&str> {
    op.fields
        .get("tool")
        .and_then(EvalVal::as_str)
        .filter(|s| !s.is_empty())
}

fn count_tool_changes(ops: &[FlatOp]) -> usize {
    let mut active: Option<&str> = None;
    let mut changes = 0usize;
    for fop in ops {
        if matches!(
            fop.op.kind.as_str(),
            "clamp_swap" | "tailstock" | "dwell" | "optional_stop" | "datum_pickup" | "reclamp" | "locate_datum"
                | "bar_stop" | "check_tool" | "probe_adjust"
        ) {
            continue;
        }
        if let Some(t) = op_tool(&fop.op) {
            if active != Some(t) {
                changes += 1;
                active = Some(t);
            }
        }
    }
    changes
}

fn is_hard_barrier(op: &ExpandedOp) -> bool {
    matches!(
        op.kind.as_str(),
        "clamp_swap"
            | "tailstock"
            | "dwell"
            | "optional_stop"
            | "datum_pickup"
            | "reclamp"
            | "locate_datum"
            | "bar_stop"
            | "check_tool"
            | "probe_adjust"
            | "face"
            | "face_mill"
            | "part_off"
            | "sampled_5axis"
    ) || crate::inprocess_probe::has_inline_probe(op)
        || op
            .fields
            .get("_already_done")
            .and_then(EvalVal::as_bool)
            .unwrap_or(false)
}

enum Chunk {
    Fixed(Vec<FlatOp>),
    Optimizable(Vec<FlatOp>),
}

fn split_at_barriers(ops: &[FlatOp]) -> Vec<Chunk> {
    let mut chunks: Vec<Chunk> = Vec::new();
    let mut cur_opt: Vec<FlatOp> = Vec::new();
    let mut i = 0;

    while i < ops.len() {
        if ops[i].step_strict {
            if !cur_opt.is_empty() {
                chunks.push(Chunk::Optimizable(std::mem::take(&mut cur_opt)));
            }
            let st_idx = ops[i].op.step_index;
            let mut strict_group = Vec::new();
            while i < ops.len() && ops[i].step_strict && ops[i].op.step_index == st_idx {
                strict_group.push(ops[i].clone());
                i += 1;
            }
            chunks.push(Chunk::Fixed(strict_group));
        } else if is_hard_barrier(&ops[i].op) {
            if !cur_opt.is_empty() {
                chunks.push(Chunk::Optimizable(std::mem::take(&mut cur_opt)));
            }
            chunks.push(Chunk::Fixed(vec![ops[i].clone()]));
            i += 1;
        } else {
            if let Some(prev) = cur_opt.last() {
                if prev.op.work_plane != ops[i].op.work_plane {
                    chunks.push(Chunk::Optimizable(std::mem::take(&mut cur_opt)));
                }
            }
            cur_opt.push(ops[i].clone());
            i += 1;
        }
    }
    if !cur_opt.is_empty() {
        chunks.push(Chunk::Optimizable(cur_opt));
    }
    chunks
}

fn optimize_setup_ops(ops: &[FlatOp], prog: &ExpandedProgram) -> Vec<FlatOp> {
    let chunks = split_at_barriers(ops);
    let mut result = Vec::with_capacity(ops.len());
    let mut current_tool: Option<String> = None;

    for chunk in chunks {
        match chunk {
            Chunk::Fixed(group) => {
                for fop in group {
                    if !matches!(
                        fop.op.kind.as_str(),
                        "clamp_swap" | "tailstock" | "dwell" | "datum_pickup" | "reclamp" | "locate_datum"
                | "bar_stop" | "check_tool" | "probe_adjust"
                    ) {
                        if let Some(t) = op_tool(&fop.op) {
                            current_tool = Some(t.to_string());
                        }
                    }
                    result.push(fop);
                }
            }
            Chunk::Optimizable(region) => {
                let scheduled = schedule_region(&region, prog, &mut current_tool);
                result.extend(scheduled);
            }
        }
    }

    result
}

struct OpMeta {
    tool: Option<String>,
    hole_pts: HashSet<(i64, i64)>,
    /// Work plane the hole points are expressed in (rounded A/B/C and origin), so that two
    /// tilted faces with the same local XY are not treated as the same hole.
    plane: Option<[i64; 6]>,
    contours: HashSet<String>,
    profile: Option<String>,
    side: Option<String>,
    line_path_key: Option<(i64, i64, i64, i64)>,
    z_top_mm: Option<f64>,
}

fn extract_meta(op: &ExpandedOp, prog: &ExpandedProgram) -> OpMeta {
    let tool = op_tool(op).map(str::to_string);

    // Holes are tracked for every flavor that mills: a 5-axis or mill-turn work plane needs
    // spot_drill -> drill -> tap kept in order just like a 3-axis setup.
    let mut hole_pts = HashSet::new();
    if matches!(prog.flavor.as_str(), "mill_3axis" | "mill_5axis" | "mill_turn")
        && matches!(
            op.kind.as_str(),
            "spot_drill" | "drill" | "countersink" | "ream" | "bore" | "circle_mill" | "tap" | "thread_mill"
        )
    {
        for (px, py) in resolve_op_points(op, prog) {
            hole_pts.insert(((px * 100.0).round() as i64, (py * 100.0).round() as i64));
        }
    }
    // Preserve `spot_drill -> drill -> slot` ordering for auto-injected slot entry pilots (#84).
    if op.kind == "slot" {
        if let Some(EvalVal::Tuple(xy)) = op.fields.get("_entry_pilot_xy") {
            if xy.len() >= 2 {
                if let (Some(qx), Some(qy)) = (xy[0].as_qty(), xy[1].as_qty()) {
                    hole_pts.insert(((qx.value * 100.0).round() as i64, (qy.value * 100.0).round() as i64));
                }
            }
        }
    }

    let mut contours = HashSet::new();
    for key in ["contour", "boundary"] {
        if let Some(name) = op.fields.get(key).and_then(EvalVal::as_str) {
            contours.insert(name.to_string());
        }
    }
    if let Some(EvalVal::List(items)) = op.fields.get("islands") {
        for it in items {
            if let Some(name) = it.as_str() {
                contours.insert(name.to_string());
            }
        }
    }
    // For multi-boss `profile_outside`, all sibling bosses share the surrounding exterior stock,
    // so track every sibling in `contours` to preserve rough->finish precedence across the group.
    if op.kind == "profile_outside" {
        if let Some(EvalVal::List(sibs)) = op.fields.get("_mc_siblings") {
            for it in sibs {
                if let Some(name) = it.as_str() {
                    contours.insert(name.to_string());
                }
            }
        }
    }

    let profile = op
        .fields
        .get("profile")
        .and_then(EvalVal::as_str)
        .map(str::to_string);
    let side = op
        .fields
        .get("side")
        .and_then(EvalVal::as_str)
        .map(str::to_string);

    let line_path_key = match op.fields.get("path") {
        Some(EvalVal::LinePath { start, end }) => {
            let p1 = op.transform.apply_xy(start.0, start.1);
            let p2 = op.transform.apply_xy(end.0, end.1);
            Some((
                (p1.0 * 100.0).round() as i64,
                (p1.1 * 100.0).round() as i64,
                (p2.0 * 100.0).round() as i64,
                (p2.1 * 100.0).round() as i64,
            ))
        }
        _ => None,
    };

    let z_top_mm = op
        .fields
        .get("z_top")
        .and_then(EvalVal::as_qty)
        .map(|q| q.value);

    let plane = op.work_plane.as_ref().map(|wp| {
        [
            wp.tilt_a_deg,
            wp.tilt_b_deg,
            wp.rotate_c_deg,
            wp.origin_mm[0],
            wp.origin_mm[1],
            wp.origin_mm[2],
        ]
        .map(|v| (v * 100.0).round() as i64)
    });

    OpMeta {
        tool,
        hole_pts,
        plane,
        contours,
        profile,
        side,
        line_path_key,
        z_top_mm,
    }
}

/// True when both ops touch at least one common hole on the same work plane.
fn shares_hole(ma: &OpMeta, mb: &OpMeta) -> bool {
    ma.plane == mb.plane
        && !ma.hole_pts.is_empty()
        && !mb.hole_pts.is_empty()
        && !ma.hole_pts.is_disjoint(&mb.hole_pts)
}

fn has_dependency(
    a: &FlatOp,
    ma: &OpMeta,
    b: &FlatOp,
    mb: &OpMeta,
    flavor: &str,
) -> bool {
    // 1. Intra-instance macro / feature order:
    //    Ops expanded from the same macro call or same (step, transform_label) instance preserve order.
    if a.op.step_index == b.op.step_index
        && a.op.transform.label == b.op.transform.label
        && a.op.macro_trace == b.op.macro_trace
    {
        if !a.op.macro_trace.is_empty() {
            return true;
        }
        // Within the same un-macroed step & same transform instance (e.g. apply grid { drill; tap }
        // or step { rest_pocket; profile_inside; profile_outside }), preserve order if same feature or hole.
        if shares_hole(ma, mb) {
            return true;
        }
        if !ma.contours.is_empty() && !mb.contours.is_empty() && !ma.contours.is_disjoint(&mb.contours) {
            return true;
        }
        // Preserve intra-step sequence for sequential ops with same transform (e.g. bore_rough -> bore_finish)
        if matches!(flavor, "lathe" | "mill_turn") {
            return true;
        }
    }

    // Milling rules apply to every flavor with a milling spindle (3-axis, 5-axis work planes and
    // mill-turn live tooling); turning rules apply to lathe and mill-turn. Mill-turn needs both.
    let is_mill_flavor = matches!(flavor, "mill_3axis" | "mill_5axis" | "mill_turn");
    let is_lathe_flavor = matches!(flavor, "lathe" | "mill_turn");

    if is_mill_flavor {
        // 2a. Shared hole XY coordinate on the same work plane
        //     (e.g. spot_drill -> drill -> countersink/ream/bore/tap/thread_mill)
        if shares_hole(ma, mb) {
            return true;
        }
        // 2b. Shared named contour/boundary/island (e.g. pocket -> rest_pocket -> profile_* -> edge_break)
        if !ma.contours.is_empty() && !mb.contours.is_empty() && !ma.contours.is_disjoint(&mb.contours) {
            return true;
        }
        // 2c. Shared transformed line path
        if let (Some(pa), Some(pb)) = (ma.line_path_key, mb.line_path_key) {
            if pa == pb {
                return true;
            }
        }
        // 2d. 3D roughing before 3D surface finishing / sampled_surface
        if matches!(a.op.kind.as_str(), "level_rough" | "pocket")
            && matches!(b.op.kind.as_str(), "surface_finish" | "sampled_surface" | "raw_toolpath")
        {
            return true;
        }
        // 2e. Pocket / level_rough before a hole starting below Z=0 (pocket-floor hole)
        if matches!(a.op.kind.as_str(), "pocket" | "rest_pocket" | "level_rough")
            && !mb.hole_pts.is_empty()
            && mb.z_top_mm.is_some_and(|zt| zt < -1e-3)
        {
            return true;
        }
        // 2f. `rest_pocket` referencing `from_tool` must wait for earlier ops using `from_tool`
        //     even when boundary/contour names do not already overlap.
        if b.op.kind == "rest_pocket" {
            if let Some(ft) = b.op.fields.get("from_tool").and_then(EvalVal::as_str) {
                if ma.tool.as_deref() == Some(ft) {
                    return true;
                }
            }
        }
    }
    if is_lathe_flavor {
        // 3a. Shared lathe profile (turn_rough -> turn_finish, bore_rough -> bore_finish)
        if let (Some(pa), Some(pb)) = (&ma.profile, &mb.profile) {
            if pa == pb {
                return true;
            }
        }
        // 3b. All external (OD) operations modify the same bar outer geometry and MUST preserve
        //     program order (e.g., turn_rough -> turn_finish -> relief groove -> rear turn_rough,
        //     multi-profile OD sequences, threading after grooving).
        let a_is_od = matches!(a.op.kind.as_str(), "turn_rough" | "turn_finish")
            || (matches!(a.op.kind.as_str(), "groove" | "thread" | "corner_break")
                && ma.side.as_deref() != Some("id"));
        let b_is_od = matches!(b.op.kind.as_str(), "turn_rough" | "turn_finish")
            || (matches!(b.op.kind.as_str(), "groove" | "thread" | "corner_break")
                && mb.side.as_deref() != Some("id"));
        if a_is_od && b_is_od {
            return true;
        }
        // 3c. All internal (ID) & centerline axial operations share bore/centerline geometry
        //     and MUST preserve program order (center_drill -> drill -> bore_rough -> ID groove -> bore_finish -> tap/thread).
        let a_is_id_or_axial = matches!(
            a.op.kind.as_str(),
            "center_drill" | "drill" | "ream" | "tap" | "bore_rough" | "bore_finish"
        ) || (matches!(a.op.kind.as_str(), "groove" | "thread" | "corner_break")
            && ma.side.as_deref() == Some("id"));
        let b_is_id_or_axial = matches!(
            b.op.kind.as_str(),
            "center_drill" | "drill" | "ream" | "tap" | "bore_rough" | "bore_finish"
        ) || (matches!(b.op.kind.as_str(), "groove" | "thread" | "corner_break")
            && mb.side.as_deref() == Some("id"));
        if a_is_id_or_axial && b_is_id_or_axial {
            return true;
        }
    }

    false
}

fn schedule_region(
    region: &[FlatOp],
    prog: &ExpandedProgram,
    current_tool: &mut Option<String>,
) -> Vec<FlatOp> {
    let m = region.len();
    if m <= 1 {
        if let Some(first) = region.first() {
            if let Some(t) = op_tool(&first.op) {
                *current_tool = Some(t.to_string());
            }
        }
        return region.to_vec();
    }

    let metas: Vec<OpMeta> = region.iter().map(|f| extract_meta(&f.op, prog)).collect();
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); m];
    let mut in_deg: Vec<usize> = vec![0; m];

    for i in 0..m {
        for j in (i + 1)..m {
            if has_dependency(&region[i], &metas[i], &region[j], &metas[j], &prog.flavor) {
                adj[i].push(j);
                in_deg[j] += 1;
            }
        }
    }

    let mut ready: Vec<usize> = (0..m).filter(|&i| in_deg[i] == 0).collect();
    let mut out = Vec::with_capacity(m);

    while !ready.is_empty() {
        ready.sort_unstable();
        let chosen_pos = if let Some(ref cur) = current_tool {
            ready
                .iter()
                .position(|&idx| metas[idx].tool.as_deref() == Some(cur.as_str()))
                .unwrap_or(0)
        } else {
            0
        };

        let u = ready.remove(chosen_pos);
        if let Some(ref t) = metas[u].tool {
            *current_tool = Some(t.clone());
        }
        out.push(region[u].clone());

        for &v in &adj[u] {
            in_deg[v] -= 1;
            if in_deg[v] == 0 {
                ready.push(v);
            }
        }
    }

    // Defensive fallback (DAG has edges only i < j, so cycle is impossible)
    if out.len() < m {
        let mut scheduled_ids: HashSet<usize> = out.iter().map(|f| f.orig_idx).collect();
        for f in region {
            if scheduled_ids.insert(f.orig_idx) {
                out.push(f.clone());
            }
        }
    }

    out
}

fn rebuild_steps(ops: &[FlatOp]) -> Vec<ExpandedStep> {
    let mut steps: Vec<ExpandedStep> = Vec::new();
    for fop in ops {
        let fop_done = fop
            .op
            .fields
            .get("_already_done")
            .and_then(EvalVal::as_bool)
            .unwrap_or(false);
        let same = steps.last().is_some_and(|st| {
            st.index == fop.op.step_index
                && st.title == fop.op.step_title
                && st.already_done == fop_done
        });
        if same {
            steps.last_mut().unwrap().ops.push(fop.op.clone());
        } else {
            steps.push(ExpandedStep {
                index: fop.op.step_index,
                title: fop.op.step_title.clone(),
                order: if fop.step_strict { Some("strict".into()) } else { None },
                already_done: fop_done,
                ops: vec![fop.op.clone()],
                span: fop.op.span,
            });
        }
    }
    steps
}

#[cfg(test)]
mod tests {
    use crate::{compile_program, compile_program_with_options, CompiledGcode};
    use std::collections::HashMap;
    use std::path::PathBuf;

    fn example(name: &str) -> String {
        let mut p = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        p.push("examples");
        p.push(name);
        std::fs::read_to_string(p).expect("read example")
    }

    #[test]
    fn sensor_bracket_batches_tool_changes_preserving_hole_order_and_zero_collisions() {
        let src = example("sensor_bracket_mill3.cnc");
        let batched = compile_program(&src, Some("mitsubishi_m80"), None, None);
        assert!(batched.ok, "{}", batched.validation.format_human());

        let opt = batched.optimization.as_ref().expect("optimization summary");
        assert_eq!(opt.policy, "batched");
        // Setup 1: 30 -> 7; Setup 2: 2 -> 2; Total: 32 -> 9 (23 saved = 138s!)
        assert_eq!(opt.tool_changes_before, 32);
        assert_eq!(opt.tool_changes_after, 9);
        assert_eq!(opt.tool_changes_saved, 23);
        assert!(opt.time_saved_seconds >= 120.0);

        // Zero simulation collisions
        let sim = batched.simulation.as_ref().expect("simulation");
        assert!(sim.ok && sim.collision_count == 0, "Unexpected collisions: {:?}", sim.collisions);

        // Verify every hole executes spot_drill -> drill -> tap strictly in order!
        let plan = batched.motion_plan.as_ref().expect("motion plan");
        let mut hole_stage: HashMap<(i64, i64), u8> = HashMap::new();
        for mv in &plan.setups[0].moves {
            if matches!(mv.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap") {
                let key = (
                    (mv.x.unwrap_or(0.0) * 100.0).round() as i64,
                    (mv.y.unwrap_or(0.0) * 100.0).round() as i64,
                );
                let stage = match mv.op_kind.as_str() {
                    "spot_drill" => 1,
                    "drill" => 2,
                    "tap" => 3,
                    _ => continue,
                };
                let prev = hole_stage.get(&key).copied().unwrap_or(0);
                assert!(
                    stage == prev + 1,
                    "Hole {:?} ran stage {} after stage {} (expected {})",
                    key,
                    stage,
                    prev,
                    prev + 1
                );
                hole_stage.insert(key, stage);
            }
        }
        assert_eq!(hole_stage.len(), 8);
        assert!(hole_stage.values().all(|&s| s == 3));

        // Verify SourceMap maps every step's G-code lines cleanly
        let smap = batched.source_map.as_ref().expect("source_map");
        assert!(!smap.entries.is_empty());
        let Some(CompiledGcode::Setups(map)) = batched.gcode.as_ref() else {
            panic!("expected VMC setups");
        };
        assert_eq!(map["setup_1"].matches("M06").count(), 7);
        assert_eq!(map["setup_1"].matches("G99 G84").count(), 8);
    }

    #[test]
    fn clamp_swap_plate_batches_pre_swap_holes_without_crossing_m00_barrier() {
        let src = example("clamp_swap_plate_mill3.cnc");
        let batched = compile_program(&src, Some("mitsubishi_m80"), None, None);
        assert!(batched.ok, "{}", batched.validation.format_human());

        let opt = batched.optimization.as_ref().expect("optimization summary");
        assert_eq!(opt.policy, "batched");
        // Pre-swap 4 grid holes: 8 -> 2 tool changes; post-swap outer holes: +1 (total 9 -> 3, saving 6)
        assert_eq!(opt.tool_changes_before, 9);
        assert_eq!(opt.tool_changes_after, 3);
        assert_eq!(opt.tool_changes_saved, 6);

        let sim = batched.simulation.as_ref().expect("simulation");
        assert!(sim.ok && sim.collision_count == 0, "Collisions: {:?}", sim.collisions);

        // Confirm outer holes at x = +-85mm appear STRICTLY AFTER the pause (M00) move!
        let plan = batched.motion_plan.as_ref().expect("motion plan");
        let pause_pos = plan.setups[0]
            .moves
            .iter()
            .position(|m| m.kind == "pause")
            .expect("pause move present");
        for (idx, mv) in plan.setups[0].moves.iter().enumerate() {
            if mv.op_kind == "drill" && mv.x.is_some_and(|x| x.abs() > 70.0) {
                assert!(idx > pause_pos, "Post-swap hole moved before clamp_swap barrier!");
            }
        }
    }

    #[test]
    fn strict_override_and_strict_step_preserve_exact_unoptimized_order() {
        let src = example("sensor_bracket_mill3.cnc");
        let strict = compile_program_with_options(&src, Some("mitsubishi_m80"), None, None, Some(false));
        assert!(strict.ok, "{}", strict.validation.format_human());
        let opt = strict.optimization.as_ref().expect("optimization summary");
        assert_eq!(opt.policy, "strict");
        assert_eq!(opt.tool_changes_before, 32);
        assert_eq!(opt.tool_changes_after, 32);
        assert_eq!(opt.tool_changes_saved, 0);
        assert_eq!(opt.reordered_ops, 0);

        // Program-level `tool_order: strict` and step-level `(order: strict)`
        let strict_prog = r#"
            clearnc v1
            program "StrictTest" { flavor: mill_3axis, units: metric, material: "6061-T6", author: engineer, tool_order: strict }
            stock { form: block, size: (100mm, 100mm, 20mm) }
            tools {
              tool d5 { type: twist_drill, dia: 5.0mm, max_depth: 30mm }
              tool t6 { type: rigid_tap, spec: "M6x1.0", lead_threads: 2.5, max_depth: 20mm }
            }
            setup "S1" (axis: +Z) {
              datum { x_zero: center, y_zero: center, z_zero: top }
              safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
              step "Holes" (order: strict) {
                apply mirror_x {
                  drill { tool: d5, at: [(20mm, 0mm)], z_top: 0mm, depth: 15mm, speed: 4000 rpm, feed: 400 mm/min }
                  tap   { tool: t6, at: [(20mm, 0mm)], z_top: 0mm, depth: 10mm, speed: 800 rpm }
                }
              }
            }
        "#;
        let res = compile_program(strict_prog, None, None, None);
        assert!(res.ok, "{}", res.validation.format_human());
        let opt2 = res.optimization.as_ref().unwrap();
        assert_eq!(opt2.policy, "strict");
        assert_eq!(opt2.tool_changes_before, 4);
        assert_eq!(opt2.tool_changes_after, 4);
        assert_eq!(opt2.tool_changes_saved, 0);

        // Even when Studio/caller passes `Some(true)` (default Batch Tools UI),
        // an explicit `tool_order: strict` in the program MUST be respected!
        let res_with_studio_batch =
            compile_program_with_options(strict_prog, None, None, None, Some(true));
        assert!(res_with_studio_batch.ok, "{}", res_with_studio_batch.validation.format_human());
        let opt3 = res_with_studio_batch.optimization.as_ref().unwrap();
        assert_eq!(opt3.policy, "strict");
        assert_eq!(opt3.reordered_ops, 0);
        assert_eq!(opt3.tool_changes_saved, 0);
    }

    #[test]
    fn lathe_batch_tools_never_reorders_od_turn_across_finish_or_relief_groove() {
        let src = r#"
            clearnc v1
            program "Lathe_OD_Order_Guard" {
              flavor: lathe
              units: metric
              material: "304 Stainless"
            }
            stock { form: round_bar, dia: 32mm, stick_out: 100mm }
            tools {
              tool od_rough  { type: od_turn,   insert: "VNMG160408", hand: right, nose_rad: 0.8mm, approach: 93deg }
              tool od_finish { type: od_turn,   insert: "VNMG160404", hand: right, nose_rad: 0.4mm, approach: 93deg }
              tool od_groove { type: od_groove, width: 3mm, max_depth: 10mm }
            }
            profile od_front (side: od) {
              start dia 24mm, z 0mm
              line  dia 24mm, z -40mm
              line  dia 32mm, z -40mm
              line  dia 32mm, z -80mm
            }
            profile od_rear (side: od) {
              start dia 26mm, z -55mm
              line  dia 26mm, z -80mm
            }
            setup "Op 1" {
              workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -85mm }
              datum { z_zero: finished_front_face }
              safety { safe_index: (dia 100mm, z 5mm), clearance_rad: 3mm, clearance_z: 2mm, max_spindle: 2000 rpm }
              step "S1 - Rough front" {
                turn_rough { tool: od_rough, profile: od_front, doc: 1mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 150 m/min, feed: 0.2 mm/rev, coolant: flood }
              }
              step "S2 - Finish front" {
                turn_finish { tool: od_finish, profile: od_front, speed: 160 m/min, feed: 0.1 mm/rev, coolant: flood }
              }
              step "S3 - Relief groove" {
                groove { tool: od_groove, side: od, z_start: -50mm, width: 6mm, to_dia: dia 26mm, peck: 1mm, speed: 90 m/min, feed: 0.06 mm/rev, coolant: flood }
              }
              step "S4 - Rough rear" {
                turn_rough { tool: od_rough, profile: od_rear, doc: 1mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 150 m/min, feed: 0.2 mm/rev, coolant: flood }
              }
            }
        "#;
        let res = compile_program_with_options(src, Some("syntec_22ta"), None, None, Some(true));
        assert!(res.ok, "{}", res.validation.format_human());
        let opt = res.optimization.as_ref().expect("optimization summary");
        assert_eq!(
            opt.reordered_ops, 0,
            "S4 (rear turn_rough) MUST NOT be hoisted ahead of S2 (turn_finish) or S3 (relief groove)!"
        );
        assert_eq!(opt.tool_changes_before, 4);
        assert_eq!(opt.tool_changes_after, 4);
    }

    #[test]
    fn mill5_cross_step_hole_chain_never_hoists_drill_before_spot_drill() {
        let src = r#"
            clearnc v1
            program "Mill5_Hole_Chain_Guard" {
              flavor:   mill_5axis
              units:    metric
              material: "6061-T6"
              author:   engineer
            }
            machine {
              kinematics: trunnion_ac
              a_limits: -120deg..120deg
              b_limits: -30deg..30deg
              c_limits: -360deg..360deg
              clearance_sphere_rad: 130mm
            }
            stock { form: block, size: (100mm, 100mm, 30mm) }
            tools {
              tool spot8 { type: spot_drill,  dia: 8mm, flute_len: 16mm, reach: 34mm, shank_dia: 8mm, holder_dia: 32mm, holder_len: 40mm }
              tool d6    { type: twist_drill, dia: 6mm, flute_len: 30mm, reach: 45mm, max_depth: 35mm, shank_dia: 6mm, holder_dia: 32mm, holder_len: 42mm }
            }
            setup "Top" (axis: +Z) {
              datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
              safety { retract_z: 30mm, clearance_z: 2mm, clearance_sphere_rad: 130mm, cut_direction: climb }
              step "S1 - Pilot Hole A" {
                drill { tool: d6, at: [(0mm, 0mm)], z_top: 0mm, depth: 10mm, speed: 4000 rpm, feed: 350 mm/min, coolant: flood }
              }
              step "S2 - Spot Hole B" {
                spot_drill { tool: spot8, at: [(20mm, 0mm)], z_top: 0mm, depth: 2.5mm, speed: 5000 rpm, feed: 350 mm/min, coolant: flood }
              }
              step "S3 - Drill Hole B" {
                drill { tool: d6, at: [(20mm, 0mm)], z_top: 0mm, depth: 12mm, speed: 4000 rpm, feed: 350 mm/min, coolant: flood }
              }
            }
        "#;
        let res = compile_program_with_options(src, None, None, None, Some(true));
        assert!(res.ok, "{}", res.validation.format_human());
        let opt = res.optimization.as_ref().expect("optimization summary");
        assert_eq!(
            opt.reordered_ops, 0,
            "mill_5axis MUST NOT hoist S3 drill(20,0) ahead of S2 spot_drill(20,0)!"
        );
        assert_eq!(opt.tool_changes_before, 3);
        assert_eq!(opt.tool_changes_after, 3);
    }

    #[test]
    fn mill_turn_enforces_both_lathe_od_and_live_tool_mill_dependencies() {
        let src = r#"
            clearnc v1
            program "MillTurn_Dep_Guard" {
              flavor:   mill_turn
              units:    metric
              material: "4140 Alloy Steel"
              author:   engineer
            }
            machine {
              kinematics: integrex_mill_turn_bc
              b_limits: -30deg..210deg
              c_limits: -360deg..360deg
              has_sub_spindle: false
              clearance_sphere_rad: 150mm
            }
            stock { form: round_bar, dia: 40mm, stick_out: 90mm }
            tools {
              tool od_rough  { type: od_turn,     insert: "VNMG160408", nose_rad: 0.8mm, hand: right, approach: 93deg }
              tool od_finish { type: od_turn,     insert: "VNMG160404", nose_rad: 0.4mm, hand: right, approach: 93deg }
              tool od_groove { type: od_groove,   width: 3mm, max_depth: 10mm }
              tool spot6     { type: spot_drill,  dia: 6mm, flute_len: 14mm, reach: 30mm, shank_dia: 6mm, holder_dia: 28mm, holder_len: 36mm }
              tool d5        { type: twist_drill, dia: 5mm, flute_len: 25mm, reach: 38mm, max_depth: 28mm, shank_dia: 5mm, holder_dia: 26mm, holder_len: 36mm }
            }
            profile od_front (side: od) {
              start dia 32mm, z 0mm
              line  dia 32mm, z -30mm
              line  dia 40mm, z -30mm
              line  dia 40mm, z -65mm
            }
            profile od_rear (side: od) {
              start dia 34mm, z -45mm
              line  dia 34mm, z -65mm
            }
            setup "Op 1" {
              workholding { main_chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -75mm }
              datum { work_offset: G54 }
              safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, retract_z: 25mm, max_spindle: 3000 rpm, cut_direction: climb }
              step "S1 - Rough front" {
                turn_rough { tool: od_rough, profile: od_front, doc: 1.5mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 160 m/min, feed: 0.22 mm/rev, coolant: flood }
              }
              step "S2 - Finish front" {
                turn_finish { tool: od_finish, profile: od_front, speed: 180 m/min, feed: 0.12 mm/rev, coolant: flood }
              }
              step "S3 - Relief groove" {
                groove { tool: od_groove, side: od, z_start: -40mm, width: 6mm, to_dia: dia 34mm, peck: 1mm, speed: 100 m/min, feed: 0.06 mm/rev, coolant: flood }
              }
              step "S4 - Rough rear" {
                turn_rough { tool: od_rough, profile: od_rear, doc: 1.5mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 160 m/min, feed: 0.22 mm/rev, coolant: flood }
              }
              step "S5 - Live-tool Drill A" {
                work_plane "Front_Face" (tilt_b: 0deg, rotate_c: 0deg, origin: (0mm, 0mm, 0mm)) {
                  drill { tool: d5, at: [(8mm, 0mm)], z_top: 0mm, depth: 8mm, speed: 3500 rpm, feed: 250 mm/min, coolant: flood }
                }
              }
              step "S6 - Live-tool Spot B" {
                work_plane "Front_Face" (tilt_b: 0deg, rotate_c: 0deg, origin: (0mm, 0mm, 0mm)) {
                  spot_drill { tool: spot6, at: [(-8mm, 0mm)], z_top: 0mm, depth: 2mm, speed: 4000 rpm, feed: 250 mm/min, coolant: flood }
                }
              }
              step "S7 - Live-tool Drill B" {
                work_plane "Front_Face" (tilt_b: 0deg, rotate_c: 0deg, origin: (0mm, 0mm, 0mm)) {
                  drill { tool: d5, at: [(-8mm, 0mm)], z_top: 0mm, depth: 8mm, speed: 3500 rpm, feed: 250 mm/min, coolant: flood }
                }
              }
            }
        "#;
        let res = compile_program_with_options(src, None, None, None, Some(true));
        assert!(res.ok, "{}", res.validation.format_human());
        let opt = res.optimization.as_ref().expect("optimization summary");
        assert_eq!(
            opt.reordered_ops, 0,
            "mill_turn MUST preserve both OD turning order (S1..S4) and live-tool spot_drill -> drill order (S5..S7)!"
        );
    }

    #[test]
    fn dwell_acts_as_hard_barrier_and_blocks_hoisting_across_pause() {
        use super::{optimize_program, FlatOp};
        use crate::diagnostics::SourceSpan;
        use crate::expander::{EvalVal, ExpandedOp, ExpandedProgram, ExpandedSetup, ExpandedStep, Transform2D};
        use crate::units::{Dimension, Quantity};

        let mk_op = |kind: &str, tool: Option<&str>, step_index: usize, op_index: usize, x: Option<f64>| {
            let mut fields = HashMap::new();
            if let Some(t) = tool {
                fields.insert("tool".to_string(), EvalVal::Ident(t.to_string()));
            }
            if let Some(xv) = x {
                fields.insert(
                    "at".to_string(),
                    EvalVal::List(vec![EvalVal::Tuple(vec![
                        EvalVal::Qty(Quantity::new(xv, Dimension::Length)),
                        EvalVal::Qty(Quantity::new(0.0, Dimension::Length)),
                    ])]),
                );
            }
            ExpandedOp {
                kind: kind.to_string(),
                fields,
                setup_title: "S1".to_string(),
                step_title: format!("Step {step_index}"),
                step_index,
                op_index,
                transform: Transform2D::default(),
                work_plane: None,
                macro_trace: Vec::new(),
                span: SourceSpan::default(),
            }
        };

        let prog = ExpandedProgram {
            spec_version: "1".to_string(),
            name: "DwellBarrierTest".to_string(),
            flavor: "mill_3axis".to_string(),
            units: "metric".to_string(),
            material: "6061-T6".to_string(),
            hardness_hb: None,
            author: "test".to_string(),
            tool_order: None,
            params: HashMap::new(),
            machine: HashMap::new(),
            stock: HashMap::new(),
            tools: HashMap::new(),
            tools_declared: Vec::new(),
            tool_declared_slots: HashMap::new(),
            profiles: HashMap::new(),
            contours: HashMap::new(),
            points: HashMap::new(),
            setups: vec![ExpandedSetup {
                index: 0,
                title: "S1".to_string(),
                orientation: "+Z".to_string(),
                workholding: HashMap::new(),
                datum: HashMap::new(),
                safety: HashMap::new(),
                steps: vec![
                    ExpandedStep {
                        index: 0,
                        title: "Step 0".to_string(),
                        order: None,
                        already_done: false,
                        ops: vec![mk_op("drill", Some("d5"), 0, 0, Some(0.0))],
                        span: SourceSpan::default(),
                    },
                    ExpandedStep {
                        index: 1,
                        title: "Step 1".to_string(),
                        order: None,
                        already_done: false,
                        ops: vec![mk_op("dwell", None, 1, 1, None)],
                        span: SourceSpan::default(),
                    },
                    ExpandedStep {
                        index: 2,
                        title: "Step 2".to_string(),
                        order: None,
                        already_done: false,
                        ops: vec![mk_op("drill", Some("d5"), 2, 2, Some(20.0))],
                        span: SourceSpan::default(),
                    },
                ],
                span: SourceSpan::default(),
            }],
        };

        let (out, summary) = optimize_program(&prog, Some(true));
        let kinds: Vec<&str> = out.setups[0]
            .steps
            .iter()
            .flat_map(|s| s.ops.iter().map(|o| o.kind.as_str()))
            .collect();
        assert_eq!(kinds, vec!["drill", "dwell", "drill"]);
        assert_eq!(summary.reordered_ops, 0);
        let _ = std::marker::PhantomData::<FlatOp>;
    }

    #[test]
    fn rest_pocket_from_tool_waits_for_prior_tool_op_across_distinct_boundaries() {
        use super::optimize_program;
        use crate::diagnostics::SourceSpan;
        use crate::expander::{EvalVal, ExpandedOp, ExpandedProgram, ExpandedSetup, ExpandedStep, Transform2D};

        let mk_op = |kind: &str, tool: &str, boundary: &str, from_tool: Option<&str>, step_index: usize, op_index: usize| {
            let mut fields = HashMap::new();
            fields.insert("tool".to_string(), EvalVal::Ident(tool.to_string()));
            fields.insert("boundary".to_string(), EvalVal::Ident(boundary.to_string()));
            if let Some(ft) = from_tool {
                fields.insert("from_tool".to_string(), EvalVal::Ident(ft.to_string()));
            }
            ExpandedOp {
                kind: kind.to_string(),
                fields,
                setup_title: "S1".to_string(),
                step_title: format!("Step {step_index}"),
                step_index,
                op_index,
                transform: Transform2D::default(),
                work_plane: None,
                macro_trace: Vec::new(),
                span: SourceSpan::default(),
            }
        };

        // Op 0 uses em6 (unrelated pocket_a); Op 1 roughs outer_cav with em12;
        // Op 2 is rest_pocket on sub_corner referencing from_tool: em12 using tool: em6.
        // Without Rule 2f, greedy batching would hoist Op 2 (em6) right after Op 0 (em6),
        // executing rest_pocket BEFORE Op 1 (em12) even roughed the stock!
        let prog = ExpandedProgram {
            spec_version: "1".to_string(),
            name: "RestPocketFromToolTest".to_string(),
            flavor: "mill_3axis".to_string(),
            units: "metric".to_string(),
            material: "6061-T6".to_string(),
            hardness_hb: None,
            author: "test".to_string(),
            tool_order: None,
            params: HashMap::new(),
            machine: HashMap::new(),
            stock: HashMap::new(),
            tools: HashMap::new(),
            tools_declared: Vec::new(),
            tool_declared_slots: HashMap::new(),
            profiles: HashMap::new(),
            contours: HashMap::new(),
            points: HashMap::new(),
            setups: vec![ExpandedSetup {
                index: 0,
                title: "S1".to_string(),
                orientation: "+Z".to_string(),
                workholding: HashMap::new(),
                datum: HashMap::new(),
                safety: HashMap::new(),
                steps: vec![
                    ExpandedStep {
                        index: 0,
                        title: "Step 0".to_string(),
                        order: None,
                        already_done: false,
                        ops: vec![mk_op("pocket", "em6", "pocket_a", None, 0, 0)],
                        span: SourceSpan::default(),
                    },
                    ExpandedStep {
                        index: 1,
                        title: "Step 1".to_string(),
                        order: None,
                        already_done: false,
                        ops: vec![mk_op("pocket", "em12", "outer_cav", None, 1, 1)],
                        span: SourceSpan::default(),
                    },
                    ExpandedStep {
                        index: 2,
                        title: "Step 2".to_string(),
                        order: None,
                        already_done: false,
                        ops: vec![mk_op("rest_pocket", "em6", "sub_corner", Some("em12"), 2, 2)],
                        span: SourceSpan::default(),
                    },
                ],
                span: SourceSpan::default(),
            }],
        };

        let (out, summary) = optimize_program(&prog, Some(true));
        let op_indices: Vec<usize> = out.setups[0]
            .steps
            .iter()
            .flat_map(|s| s.ops.iter().map(|o| o.op_index))
            .collect();
        assert_eq!(
            op_indices,
            vec![0, 1, 2],
            "rest_pocket (op 2) with from_tool: em12 MUST NOT be hoisted ahead of op 1 (em12)!"
        );
        assert_eq!(summary.reordered_ops, 0);
    }
}
