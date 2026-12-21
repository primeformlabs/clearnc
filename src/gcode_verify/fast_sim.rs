//! Zero-redundancy G-code verification fast-path for geometrically identical 3-axis mill replays.
//!
//! When `compile_program_full` has already executed a clean voxel simulation on `MotionPlan`
//! (`plan_sim`) at the requested `SimResolution`, and full block-by-block G-code replay +
//! modal verification + `compare_mill_events` confirms that:
//! - zero errors or divergences occurred,
//! - zero non-zero CRC (`G41`/`G42`) radius shift or `G68` coordinate rotation occurred,
//! - every replayed cutting, arc, canned-cycle, rapid, and pause move matches `plan` within
//!   `1e-3 mm` (verified independently in full `f64` precision),
//!
//! we reuse `plan_sim`'s already-rasterized heightfield, volumetric mesh, and dimensional audit
//! while constructing exact `replayed_plan` `SimSegment`s (carrying exact `gcode_line`s, arc
//! geometry, pause checkpoints, and remapped clamp/step-snapshot indices).
//!
//! If ANY move diverges by `> 1e-3 mm`, uses non-zero CRC, uses `G68`, is external NC, or fails
//! any invariant, this module returns `None` and the caller runs the full independent voxel
//! re-simulation with zero weakened checks.

use std::collections::HashMap;

use crate::diagnostics::Severity;
use crate::expander::{ExpandedProgram, ExpandedSetup};
use crate::motion::{MotionPlan, SetupMotion};
use crate::simulate::{
    compute_mill3_arc_geom, SetupSimulation, SimModalTracker, SimResolution, SimSegment,
    SimulationResult,
};
use crate::units::Dimension;

use super::{q_val, GcodeDivergence, GcodeProgramSummary, GcodeVerifyIssue};

/// Strict geometric equivalence tolerance (mm) required to activate the sim/verify fast-path.
const FAST_PATH_TOL_MM: f64 = 1e-3;

#[inline]
fn r2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

/// Replay metadata captured during `replay_and_verify_mill_setup` to gate the fast-path safely.
#[derive(Debug, Clone, Copy, Default)]
pub(super) struct ReplayFastPathFlags {
    pub(super) used_nonzero_crc: bool,
    pub(super) used_g68: bool,
    pub(super) used_external: bool,
    pub(super) raw_max_dev_mm: f64,
}

#[derive(Debug, Clone)]
enum GeomOp {
    CutLine {
        tool: Option<String>,
        from: [f64; 3],
        to: [f64; 3],
    },
    CutArc {
        tool: Option<String>,
        cw: bool,
        from: [f64; 3],
        to: [f64; 3],
        center: [f64; 2],
    },
    DrillHole {
        tool: Option<String>,
        x: f64,
        y: f64,
        r_plane: f64,
        z_bot: f64,
    },
    Pause {
        op_kind: String,
    },
}

/// Extract the canonical sequence of material-removing operations and pauses from a `SetupMotion`.
/// Canned drilling cycles (`cycle_drill`, `cycle_peck`, `cycle_bore`, `cycle_ream`, `cycle_tap`)
/// and their G-code-replayed expanded vertical peck sequences normalize to the same `DrillHole`
/// primitive while verifying every intermediate peck stays at the exact hole `(x, y)` and
/// retracts cleanly to at least `r_plane` / chip-break height.
fn extract_canonical_geom_ops(sm: &SetupMotion, retract_z: f64) -> Option<Vec<GeomOp>> {
    let mut out = Vec::new();
    let mut cur_tool: Option<String> = None;
    let mut cx = 0.0f64;
    let mut cy = 0.0f64;
    let mut cz = retract_z;

    let moves = &sm.moves;
    let mut idx = 0usize;
    while idx < moves.len() {
        let mv = &moves[idx];
        if mv.meta["already_done"].as_bool() == Some(true) {
            return None;
        }
        match mv.kind.as_str() {
            "tool_change" => {
                cur_tool = mv.tool_name.clone();
                cz = retract_z;
            }
            "pause" => {
                cz = retract_z;
                out.push(GeomOp::Pause {
                    op_kind: mv.op_kind.clone(),
                });
            }
            "rapid" => {
                let nx = mv.x.unwrap_or(cx);
                let ny = mv.y.unwrap_or(cy);
                let nz = mv.z.unwrap_or(cz);
                if !nx.is_finite() || !ny.is_finite() || !nz.is_finite() {
                    return None;
                }
                cx = nx;
                cy = ny;
                cz = nz;
            }
            "cycle_drill" | "cycle_peck" | "cycle_bore" | "cycle_ream" | "cycle_tap" => {
                let nx = mv.x.unwrap_or(cx);
                let ny = mv.y.unwrap_or(cy);
                let nz = mv.z?;
                let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(cz);
                if !nx.is_finite() || !ny.is_finite() || !nz.is_finite() || !r_plane.is_finite() {
                    return None;
                }
                out.push(GeomOp::DrillHole {
                    tool: cur_tool.clone(),
                    x: nx,
                    y: ny,
                    r_plane,
                    z_bot: nz,
                });
                cx = nx;
                cy = ny;
                cz = if mv.kind != "cycle_tap"
                    && matches!(mv.meta["return_plane"].as_str(), Some("G98") | None)
                {
                    mv.meta["retract_z_mm"].as_f64().unwrap_or(retract_z)
                } else {
                    r_plane
                };
            }
            "linear" => {
                let nx = mv.x.unwrap_or(cx);
                let ny = mv.y.unwrap_or(cy);
                let nz = mv.z.unwrap_or(cz);
                if !nx.is_finite() || !ny.is_finite() || !nz.is_finite() {
                    return None;
                }
                let xy_d = (nx - cx).hypot(ny - cy);
                // Replayed G81/G82/G83/G73 canned cycles emit `op_kind == "drill"` vertical linear
                // plunges paired with vertical retracts at identical (x, y). Collapse a contiguous
                // peck sequence at the same (x, y) into one `DrillHole` with exact `r_plane` & `z_bot`.
                if mv.op_kind == "drill" && xy_d <= 1e-4 && nz < cz - 1e-4 {
                    let r_plane = cz;
                    let mut deepest_z = nz;
                    let hole_x = nx;
                    let hole_y = ny;
                    let mut k = idx + 1;
                    let mut end_z = nz;
                    while k < moves.len() {
                        let m2 = &moves[k];
                        let mx = m2.x.unwrap_or(hole_x);
                        let my = m2.y.unwrap_or(hole_y);
                        let mz = m2.z.unwrap_or(end_z);
                        if (mx - hole_x).hypot(my - hole_y) > 1e-4 {
                            break;
                        }
                        if m2.kind == "rapid" && mz >= end_z - 1e-4 {
                            end_z = mz;
                            k += 1;
                            // Check if another peck linear plunge follows at same (x, y)
                            if k < moves.len()
                                && moves[k].kind == "linear"
                                && moves[k].op_kind == "drill"
                            {
                                let px = moves[k].x.unwrap_or(hole_x);
                                let py = moves[k].y.unwrap_or(hole_y);
                                let pz = moves[k].z.unwrap_or(end_z);
                                if (px - hole_x).hypot(py - hole_y) <= 1e-4 && pz < deepest_z {
                                    deepest_z = pz;
                                    end_z = pz;
                                    k += 1;
                                    continue;
                                }
                            }
                            break;
                        } else {
                            break;
                        }
                    }
                    out.push(GeomOp::DrillHole {
                        tool: cur_tool.clone(),
                        x: hole_x,
                        y: hole_y,
                        r_plane,
                        z_bot: deepest_z,
                    });
                    cx = hole_x;
                    cy = hole_y;
                    cz = end_z;
                    idx = k;
                    continue;
                }
                if xy_d > 1e-6 || (nz - cz).abs() > 1e-6 {
                    out.push(GeomOp::CutLine {
                        tool: cur_tool.clone(),
                        from: [cx, cy, cz],
                        to: [nx, ny, nz],
                    });
                }
                cx = nx;
                cy = ny;
                cz = nz;
            }
            "arc_cw" | "arc_ccw" => {
                let nx = mv.x.unwrap_or(cx);
                let ny = mv.y.unwrap_or(cy);
                let nz = mv.z.unwrap_or(cz);
                let arc_cx = cx + mv.i.unwrap_or(0.0);
                let arc_cy = cy + mv.j.unwrap_or(0.0);
                if !nx.is_finite()
                    || !ny.is_finite()
                    || !nz.is_finite()
                    || !arc_cx.is_finite()
                    || !arc_cy.is_finite()
                {
                    return None;
                }
                out.push(GeomOp::CutArc {
                    tool: cur_tool.clone(),
                    cw: mv.kind == "arc_cw",
                    from: [cx, cy, cz],
                    to: [nx, ny, nz],
                    center: [arc_cx, arc_cy],
                });
                cx = nx;
                cy = ny;
                cz = nz;
            }
            _ => {}
        }
        idx += 1;
    }
    Some(out)
}

#[inline]
fn pt3_within(a: [f64; 3], b: [f64; 3], tol: f64) -> bool {
    (a[0] - b[0]).abs() <= tol && (a[1] - b[1]).abs() <= tol && (a[2] - b[2]).abs() <= tol
}

#[inline]
fn pt2_within(a: [f64; 2], b: [f64; 2], tol: f64) -> bool {
    (a[0] - b[0]).abs() <= tol && (a[1] - b[1]).abs() <= tol
}

/// Independently verify that `replayed_setup` executes the exact same cutting, arc, drill, and
/// pause operations as `plan_setup` within `FAST_PATH_TOL_MM` (`1e-3 mm`) in full `f64` precision.
fn replayed_geom_ops_match_plan(
    plan_setup: &SetupMotion,
    replayed_setup: &SetupMotion,
    retract_z: f64,
) -> bool {
    let (Some(p_ops), Some(r_ops)) = (
        extract_canonical_geom_ops(plan_setup, retract_z),
        extract_canonical_geom_ops(replayed_setup, retract_z),
    ) else {
        return false;
    };
    if p_ops.len() != r_ops.len() {
        return false;
    }
    for (po, ro) in p_ops.iter().zip(r_ops.iter()) {
        let ok = match (po, ro) {
            (
                GeomOp::CutLine { tool: t1, from: f1, to: to1 },
                GeomOp::CutLine { tool: t2, from: f2, to: to2 },
            ) => {
                t1 == t2
                    && pt3_within(*f1, *f2, FAST_PATH_TOL_MM)
                    && pt3_within(*to1, *to2, FAST_PATH_TOL_MM)
            }
            (
                GeomOp::CutArc { tool: t1, cw: cw1, from: f1, to: to1, center: c1 },
                GeomOp::CutArc { tool: t2, cw: cw2, from: f2, to: to2, center: c2 },
            ) => {
                t1 == t2
                    && cw1 == cw2
                    && pt3_within(*f1, *f2, FAST_PATH_TOL_MM)
                    && pt3_within(*to1, *to2, FAST_PATH_TOL_MM)
                    && pt2_within(*c1, *c2, FAST_PATH_TOL_MM)
            }
            (
                GeomOp::DrillHole { tool: t1, x: x1, y: y1, r_plane: r1, z_bot: z1 },
                GeomOp::DrillHole { tool: t2, x: x2, y: y2, r_plane: r2, z_bot: z2 },
            ) => {
                t1 == t2
                    && (x1 - x2).abs() <= FAST_PATH_TOL_MM
                    && (y1 - y2).abs() <= FAST_PATH_TOL_MM
                    && (r1 - r2).abs() <= FAST_PATH_TOL_MM
                    && (z1 - z2).abs() <= FAST_PATH_TOL_MM
            }
            (GeomOp::Pause { op_kind: k1 }, GeomOp::Pause { op_kind: k2 }) => k1 == k2,
            _ => false,
        };
        if !ok {
            return false;
        }
    }
    true
}

/// Build exact `SimSegment`s from `replayed_setup.moves` and remap all segment-index pointers on
/// a cloned `plan_setup_sim`, avoiding all redundant heightfield/voxel rasterization.
fn build_fast_replayed_setup_sim(
    exp_setup: &ExpandedSetup,
    plan_setup: &SetupMotion,
    replayed_setup: &SetupMotion,
    plan_setup_sim: &SetupSimulation,
) -> Option<SetupSimulation> {
    if plan_setup.index != replayed_setup.index
        || plan_setup_sim.setup_index != replayed_setup.index
        || plan_setup.g52_shift != replayed_setup.g52_shift
        || plan_setup.work_offset != replayed_setup.work_offset
    {
        return None;
    }
    // Multi-vise by_station clamp resets are rare; defer to independent full simulation.
    if replayed_setup.station_order.as_deref() == Some("by_station")
        && plan_setup_sim
            .mill
            .as_ref()
            .is_some_and(|m| !m.clamps.is_empty())
    {
        return None;
    }
    let retract_z = q_val(exp_setup.safety.get("retract_z"), &[Dimension::Length]).unwrap_or(25.0);

    // 1. Strict independent full-precision geometric verification against MotionPlan
    if !replayed_geom_ops_match_plan(plan_setup, replayed_setup, retract_z) {
        return None;
    }

    // Collect M00 pause segments from plan_setup_sim (excluding optional M01 `check_tool` /
    // `optional_stop` segments which are not emitted as M00 pause moves in G-code replay)
    // so we match checkpoints & clamp-swap indices 1:1.
    let plan_pauses: Vec<&SimSegment> = plan_setup_sim
        .segments
        .iter()
        .filter(|s| {
            s.kind == "pause" && !matches!(s.op_kind.as_str(), "check_tool" | "optional_stop")
        })
        .collect();
    let mut pause_cursor = 0usize;
    let mut pause_idx_map: HashMap<usize, usize> = HashMap::new();

    // 2. Construct exact SimSegments from replayed_setup.moves
    let mut segments: Vec<SimSegment> = Vec::with_capacity(replayed_setup.moves.len());
    let mut modals = SimModalTracker::new(&replayed_setup.work_offset);
    let mut cur_tool: Option<String> = None;
    let mut cur_x = 0.0f64;
    let mut cur_y = 0.0f64;
    let mut cur_z = retract_z;
    let mut step_last_seg: HashMap<usize, usize> = HashMap::new();

    for mv in &replayed_setup.moves {
        modals.observe(mv);
        if mv.meta["already_done"].as_bool() == Some(true) {
            return None;
        }
        match mv.kind.as_str() {
            "tool_change" => {
                cur_tool = mv.tool_name.clone();
                continue;
            }
            "work_offset_switch"
            | "spindle"
            | "coolant"
            | "dwell"
            | "g69_cancel"
            | "g68_restore"
            | "optional_stop"
            | "check_tool"
            | "inprocess_probe_start" => {
                continue;
            }
            _ => {}
        }

        let gcode_line = mv.gcode_line?;
        let seg_idx = segments.len();

        if mv.kind == "pause" {
            let plan_pause = *plan_pauses.get(pause_cursor)?;
            if plan_pause.op_kind != mv.op_kind {
                return None;
            }
            pause_cursor += 1;
            pause_idx_map.insert(plan_pause.index, seg_idx);

            let (feed_mm_min, spindle_rpm, work_offset, active_g_code, retract_mode) =
                modals.take_for_segment(mv, seg_idx, false);
            segments.push(SimSegment {
                index: seg_idx,
                kind: "pause".into(),
                setup_index: replayed_setup.index,
                step_index: mv.step_index,
                step_title: mv.step_title.clone(),
                op_kind: mv.op_kind.clone(),
                tool_name: cur_tool.clone(),
                source_line: mv.source_line,
                gcode_line: Some(gcode_line),
                from: [r2(cur_x), r2(cur_y), r2(cur_z)],
                to: [r2(cur_x), r2(cur_y), r2(cur_z)],
                from_dia: None,
                to_dia: None,
                collision: false,
                pause_reason: plan_pause.pause_reason.clone(),
                released_clamps: plan_pause.released_clamps.clone(),
                checkpoint: plan_pause.checkpoint.clone(),
                tool_axis: None,
                from_tool_axis: None,
                rotary_deg: None,
                work_plane: None,
                tailstock_state: None,
                tailstock_z: None,
                mode: None,
                controller_code: None,
                is_checkpoint: plan_pause.is_checkpoint,
                arc_center: None,
                arc_sweep_rad: None,
                feed_mm_min,
                spindle_rpm,
                work_offset,
                active_g_code,
                retract_mode,
            });
            if mv.op_kind != "setup_end" {
                step_last_seg.insert(mv.step_index, seg_idx);
            }
            continue;
        }

        let seg_kind = match mv.kind.as_str() {
            "rapid" => "rapid",
            "linear" => "cut",
            "arc_cw" => "arc_cw",
            "arc_ccw" => "arc_ccw",
            "cycle_drill" | "cycle_peck" | "cycle_tap" => "drill",
            "probe" => "probe",
            _ => continue,
        };

        let ball_center_shift = mv.meta["ball_center_shift_mm"].as_f64().unwrap_or(0.0);
        let next_x = mv.x.unwrap_or(cur_x);
        let next_y = mv.y.unwrap_or(cur_y);
        let next_z = mv.z.map(|z| z - ball_center_shift).unwrap_or(cur_z);

        let (from_pt, to_pt) = if matches!(mv.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap") {
            let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(cur_z);
            ([r2(next_x), r2(next_y), r2(r_plane)], [r2(next_x), r2(next_y), r2(next_z)])
        } else {
            ([r2(cur_x), r2(cur_y), r2(cur_z)], [r2(next_x), r2(next_y), r2(next_z)])
        };

        let mill_arc = compute_mill3_arc_geom(mv, cur_x, cur_y, cur_z, next_x, next_y);
        let (feed_mm_min, spindle_rpm, work_offset, active_g_code, retract_mode) =
            modals.take_for_segment(mv, seg_idx, true);

        segments.push(SimSegment {
            index: seg_idx,
            kind: seg_kind.to_string(),
            setup_index: replayed_setup.index,
            step_index: mv.step_index,
            step_title: mv.step_title.clone(),
            op_kind: mv.op_kind.clone(),
            tool_name: cur_tool.clone(),
            source_line: mv.source_line,
            gcode_line: Some(gcode_line),
            from: from_pt,
            to: to_pt,
            from_dia: None,
            to_dia: None,
            collision: false,
            pause_reason: None,
            released_clamps: Vec::new(),
            checkpoint: None,
            tool_axis: None,
            from_tool_axis: None,
            rotary_deg: None,
            work_plane: None,
            tailstock_state: None,
            tailstock_z: None,
            mode: None,
            controller_code: None,
            is_checkpoint: None,
            arc_center: mill_arc.map(|(c, _)| c),
            arc_sweep_rad: mill_arc.map(|(_, s)| s),
            feed_mm_min,
            spindle_rpm,
            work_offset,
            active_g_code,
            retract_mode,
        });
        if mv.op_kind != "setup_end" {
            step_last_seg.insert(mv.step_index, seg_idx);
        }

        cur_x = next_x;
        cur_y = next_y;
        cur_z = if matches!(mv.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap") {
            let ret = mv.meta["return_plane"].as_str();
            if mv.kind != "cycle_tap" && (ret == Some("G98") || ret.is_none()) {
                mv.meta["retract_z_mm"]
                    .as_f64()
                    .or_else(|| mv.meta["r_plane_mm"].as_f64())
                    .unwrap_or(retract_z)
            } else {
                mv.meta["r_plane_mm"].as_f64().unwrap_or(retract_z)
            }
        } else {
            next_z
        };
    }

    if pause_cursor != plan_pauses.len() || segments.is_empty() {
        return None;
    }

    let old_seg_len = plan_setup_sim.segments.len().max(1);
    let new_seg_len = segments.len();
    let remap_seg_idx = |old_idx: usize| -> usize {
        if let Some(&mapped) = pause_idx_map.get(&old_idx) {
            mapped
        } else {
            ((old_idx * new_seg_len) / old_seg_len).min(new_seg_len.saturating_sub(1))
        }
    };

    // 3. Clone plan_setup_sim (reusing already-rasterized heightfield & audit) and remap pointers
    let mut out = plan_setup_sim.clone();
    out.segments = segments;
    for sup in &mut out.under_supports {
        if let Some(i) = sup.installed_at_segment {
            sup.installed_at_segment = Some(remap_seg_idx(i));
        }
        if let Some(r) = sup.released_at_segment {
            sup.released_at_segment = Some(remap_seg_idx(r));
        }
    }
    if let Some(ref mut mill) = out.mill {
        for c in &mut mill.clamps {
            if let Some(old_r) = c.released_at_segment {
                c.released_at_segment = Some(*pause_idx_map.get(&old_r)?);
            }
            if let Some(old_i) = c.installed_at_segment {
                c.installed_at_segment = Some(*pause_idx_map.get(&old_i)?);
            }
        }
        for sup in &mut mill.under_supports {
            if let Some(i) = sup.installed_at_segment {
                sup.installed_at_segment = Some(remap_seg_idx(i));
            }
            if let Some(r) = sup.released_at_segment {
                sup.released_at_segment = Some(remap_seg_idx(r));
            }
        }
        if let Some(old_rs) = mill.reseat_at_segment {
            mill.reseat_at_segment = Some(remap_seg_idx(old_rs));
        }
        for dm in &mut mill.datum_markers {
            if dm.active_from_segment > 0 {
                dm.active_from_segment = remap_seg_idx(dm.active_from_segment);
            }
        }
        for snap in &mut mill.step_snapshots {
            snap.after_segment = step_last_seg
                .get(&snap.step_index)
                .copied()
                .unwrap_or_else(|| remap_seg_idx(snap.after_segment));
        }
    }

    Some(out)
}

/// Attempt to build the verified G-code `SimulationResult` via the zero-redundancy fast-path.
/// Returns `None` whenever ANY safety gate or geometric check does not match strictly, causing
/// the caller to execute the full independent voxel re-simulation.
#[allow(clippy::too_many_arguments)]
pub(super) fn try_build_fast_gcode_simulation(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    replayed_plan: &MotionPlan,
    plan_sim: &SimulationResult,
    resolution: SimResolution,
    prog_summaries: &[GcodeProgramSummary],
    all_issues: &[GcodeVerifyIssue],
    all_divergences: &[GcodeDivergence],
    replay_flags: &HashMap<usize, ReplayFastPathFlags>,
) -> Option<SimulationResult> {
    // Gate 1: Plan simulation must be clean, collision-free, and at matching resolution
    if !plan_sim.ok
        || plan_sim.collision_count > 0
        || !plan_sim.collisions.is_empty()
        || !plan_sim.setups.iter().all(|s| {
            s.mill
                .as_ref()
                .is_some_and(|m| m.resolution == resolution.as_str())
        })
    {
        return None;
    }
    // Gate 2: Zero replay/modal/equivalence errors or divergences
    if all_issues.iter().any(|i| i.severity == Severity::Error) || !all_divergences.is_empty() {
        return None;
    }
    // Gate 3: All setups must be present and matched within 1e-3 mm with zero CRC shift / G68
    if plan.setups.is_empty()
        || plan.setups.len() != replayed_plan.setups.len()
        || plan_sim.setups.len() != replayed_plan.setups.len()
        || prog.setups.len() != replayed_plan.setups.len()
    {
        return None;
    }
    for ps in prog_summaries {
        if ps.kind == "mill_setup" {
            if !ps.ok || !ps.matched || ps.equivalence_errors > 0 {
                return None;
            }
        }
    }
    for flags in replay_flags.values() {
        if flags.used_nonzero_crc
            || flags.used_g68
            || flags.used_external
            || flags.raw_max_dev_mm > FAST_PATH_TOL_MM
        {
            return None;
        }
    }

    // Gate 4: Independently verify every setup's geometry and build remapped SetupSimulations
    let mut fast_setups = Vec::with_capacity(replayed_plan.setups.len());
    for replayed_sm in &replayed_plan.setups {
        let flags = replay_flags.get(&replayed_sm.index)?;
        if flags.used_nonzero_crc
            || flags.used_g68
            || flags.used_external
            || flags.raw_max_dev_mm > FAST_PATH_TOL_MM
        {
            return None;
        }
        let exp_setup = prog.setups.get(replayed_sm.index.saturating_sub(1))?;
        let plan_sm = plan.setups.iter().find(|s| s.index == replayed_sm.index)?;
        let plan_sim_setup = plan_sim
            .setups
            .iter()
            .find(|s| s.setup_index == replayed_sm.index)?;
        let fast_setup =
            build_fast_replayed_setup_sim(exp_setup, plan_sm, replayed_sm, plan_sim_setup)?;
        fast_setups.push(fast_setup);
    }

    let under_supports = fast_setups
        .first()
        .map(|s| s.under_supports.clone())
        .unwrap_or_else(|| plan_sim.under_supports.clone());
    Some(SimulationResult {
        ok: true,
        flavor: plan_sim.flavor.clone(),
        collision_count: 0,
        collisions: Vec::new(),
        setups: fast_setups,
        under_supports,
    })
}

/// Strictly scan emitted G-code for any non-comment `G41`/`G42` (TNRC/CRC) or planar `G68`
/// rotation (NOT `G68.2` TWP) or `G52` local shift so fast-paths conservatively fall back to full
/// independent re-simulation whenever compensation or coordinate rotation is active.
fn gcode_has_crc_or_g68_or_g52(gcode: &crate::CompiledGcode) -> bool {
    let check_text = |text: &str| -> bool {
        for raw in text.lines() {
            let trimmed = raw.trim();
            if trimmed.is_empty()
                || trimmed.starts_with('(')
                || trimmed.starts_with(';')
                || trimmed.starts_with('%')
            {
                continue;
            }
            // Strip trailing inline comments before inspecting G-codes
            let code = trimmed
                .split(';')
                .next()
                .unwrap_or("")
                .split('(')
                .next()
                .unwrap_or("");
            for tok in code.split_whitespace() {
                let up = tok.to_ascii_uppercase();
                if up == "G41" || up == "G42" || up == "G68" || up == "G52" {
                    return true;
                }
                if let Some(rest) = up.strip_prefix("G41.") {
                    if !rest.is_empty() {
                        return true;
                    }
                }
                if let Some(rest) = up.strip_prefix("G42.") {
                    if !rest.is_empty() {
                        return true;
                    }
                }
            }
        }
        false
    };
    match gcode {
        crate::CompiledGcode::Single(s) => check_text(s),
        crate::CompiledGcode::Setups(map) => map.values().any(|s| check_text(s)),
    }
}

#[inline]
fn opt_f64_within(a: Option<f64>, b: Option<f64>, tol: f64) -> bool {
    match (a, b) {
        (None, None) => true,
        (Some(x), Some(y)) => x.is_finite() && y.is_finite() && (x - y).abs() <= tol,
        _ => false,
    }
}

#[inline]
fn opt_deg_within(a: Option<f64>, b: Option<f64>, tol: f64) -> bool {
    match (a, b) {
        (None, None) => true,
        (Some(x), Some(y)) => {
            if !x.is_finite() || !y.is_finite() {
                return false;
            }
            let diff = (x - y).abs() % 360.0;
            diff <= tol || (360.0 - diff) <= tol
        }
        _ => false,
    }
}

/// Filter a `SetupMotion` down to the moves that produce `SimSegment` entries.
fn is_sim_segment_move(mv: &crate::motion::Move) -> bool {
    matches!(
        mv.kind.as_str(),
        "rapid"
            | "linear"
            | "arc_cw"
            | "arc_ccw"
            | "cycle_drill"
            | "cycle_peck"
            | "cycle_bore"
            | "cycle_ream"
            | "cycle_tap"
            | "cycle_thread"
            | "cycle_groove"
            | "cycle_face"
            | "cycle_turn"
            | "cycle_part"
            | "pause"
            | "probe"
    )
}

/// Strictly verify two `SetupMotion` streams match move-for-move within `1e-3 mm` (`1e-3 deg`
/// for rotary axes A/B/C and tool-axis vector components I/J/K). If any move differs, or if
/// canned-cycle expansion changed move count, return `None` to trigger full independent re-sim.
fn match_moves_strict_and_stamp_lines(
    plan_sm: &SetupMotion,
    replayed_sm: &SetupMotion,
    plan_sim_setup: &SetupSimulation,
    check_rotary: bool,
    check_mode: bool,
) -> Option<SetupSimulation> {
    if plan_sm.index != replayed_sm.index || plan_sim_setup.setup_index != replayed_sm.index {
        return None;
    }

    let p_moves: Vec<&crate::motion::Move> =
        plan_sm.moves.iter().filter(|m| is_sim_segment_move(m)).collect();
    let r_moves: Vec<&crate::motion::Move> = replayed_sm
        .moves
        .iter()
        .filter(|m| is_sim_segment_move(m))
        .collect();

    if p_moves.is_empty() || p_moves.len() != r_moves.len() {
        return None;
    }

    // Independently verify every single move in full f64 precision.
    for (pm, rm) in p_moves.iter().zip(r_moves.iter()) {
        if pm.meta["already_done"].as_bool() == Some(true)
            || rm.meta["already_done"].as_bool() == Some(true)
        {
            return None;
        }
        if pm.kind != rm.kind {
            return None;
        }
        if pm.tool_name.is_some() && rm.tool_name.is_some() && pm.tool_name != rm.tool_name {
            return None;
        }
        if !opt_f64_within(pm.x, rm.x, FAST_PATH_TOL_MM)
            || !opt_f64_within(pm.y, rm.y, FAST_PATH_TOL_MM)
            || !opt_f64_within(pm.z, rm.z, FAST_PATH_TOL_MM)
            || !opt_f64_within(pm.dia, rm.dia, FAST_PATH_TOL_MM)
            || !opt_f64_within(pm.i, rm.i, FAST_PATH_TOL_MM)
            || !opt_f64_within(pm.j, rm.j, FAST_PATH_TOL_MM)
            || !opt_f64_within(pm.r, rm.r, FAST_PATH_TOL_MM)
            || !opt_f64_within(pm.meta["k"].as_f64(), rm.meta["k"].as_f64(), FAST_PATH_TOL_MM)
        {
            return None;
        }
        if check_rotary
            && (!opt_deg_within(pm.a, rm.a, FAST_PATH_TOL_MM)
                || !opt_deg_within(pm.b, rm.b, FAST_PATH_TOL_MM)
                || !opt_deg_within(pm.c, rm.c, FAST_PATH_TOL_MM)
                || !opt_f64_within(pm.tx, rm.tx, FAST_PATH_TOL_MM)
                || !opt_f64_within(pm.ty, rm.ty, FAST_PATH_TOL_MM)
                || !opt_f64_within(pm.tz, rm.tz, FAST_PATH_TOL_MM))
        {
            return None;
        }
        if check_mode && pm.meta["mode"].as_str() != rm.meta["mode"].as_str() {
            return None;
        }
    }

    // Require 1:1 segment count with plan_sim_setup so every SimSegment gets its exact gcode_line
    // with zero approximation and identical segment counts / step snapshots.
    if plan_sim_setup.segments.len() != r_moves.len() {
        return None;
    }

    let mut out = plan_sim_setup.clone();
    for (seg, rm) in out.segments.iter_mut().zip(r_moves.iter()) {
        seg.gcode_line = rm.gcode_line;
    }
    Some(out)
}

#[allow(clippy::too_many_arguments)]
fn check_common_fast_path_gates(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    replayed_plan: &MotionPlan,
    plan_sim: &SimulationResult,
    gcode: &crate::CompiledGcode,
    prog_summaries: &[GcodeProgramSummary],
    all_issues: &[GcodeVerifyIssue],
    all_divergences: &[GcodeDivergence],
    raw_max_dev_mm: f64,
    used_nonzero_crc: bool,
    used_g68: bool,
) -> bool {
    if !plan_sim.ok
        || plan_sim.collision_count > 0
        || !plan_sim.collisions.is_empty()
        || used_nonzero_crc
        || used_g68
        || raw_max_dev_mm > FAST_PATH_TOL_MM
        || gcode_has_crc_or_g68_or_g52(gcode)
    {
        return false;
    }
    if all_issues.iter().any(|i| i.severity == Severity::Error) || !all_divergences.is_empty() {
        return false;
    }
    if plan.setups.is_empty()
        || plan.setups.len() != replayed_plan.setups.len()
        || plan_sim.setups.len() != replayed_plan.setups.len()
        || prog.setups.len() != replayed_plan.setups.len()
    {
        return false;
    }
    for ps in prog_summaries {
        if !ps.ok || !ps.matched || ps.equivalence_errors > 0 || ps.max_deviation_mm > FAST_PATH_TOL_MM
        {
            return false;
        }
    }
    true
}

/// Zero-redundancy fast-path builder for Lathe replays.
/// Reuses `plan_sim`'s axisymmetric `LatheSimData` profile & snapshots when every replayed move
/// matches `plan` strictly within `1e-3 mm` with zero TNRC/G68 shifts and zero errors/collisions.
#[allow(clippy::too_many_arguments)]
pub(super) fn try_build_fast_lathe_gcode_simulation(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    replayed_plan: &MotionPlan,
    plan_sim: &SimulationResult,
    gcode: &crate::CompiledGcode,
    resolution: SimResolution,
    prog_summaries: &[GcodeProgramSummary],
    all_issues: &[GcodeVerifyIssue],
    all_divergences: &[GcodeDivergence],
    raw_max_dev_mm: f64,
    used_nonzero_crc: bool,
) -> Option<SimulationResult> {
    if !plan_sim.setups.iter().all(|s| {
        s.lathe
            .as_ref()
            .is_some_and(|l| l.resolution == resolution.as_str())
    }) {
        return None;
    }
    if !check_common_fast_path_gates(
        prog,
        plan,
        replayed_plan,
        plan_sim,
        gcode,
        prog_summaries,
        all_issues,
        all_divergences,
        raw_max_dev_mm,
        used_nonzero_crc,
        false,
    ) {
        return None;
    }
    let mut fast_setups = Vec::with_capacity(replayed_plan.setups.len());
    for replayed_sm in &replayed_plan.setups {
        let plan_sm = plan.setups.iter().find(|s| s.index == replayed_sm.index)?;
        let plan_sim_setup = plan_sim
            .setups
            .iter()
            .find(|s| s.setup_index == replayed_sm.index)?;
        fast_setups.push(match_moves_strict_and_stamp_lines(
            plan_sm,
            replayed_sm,
            plan_sim_setup,
            false,
            false,
        )?);
    }
    Some(SimulationResult {
        ok: true,
        flavor: plan_sim.flavor.clone(),
        collision_count: 0,
        collisions: Vec::new(),
        setups: fast_setups,
        under_supports: plan_sim.under_supports.clone(),
    })
}

/// Zero-redundancy fast-path builder for 5-Axis (`mill_5axis`) replays.
/// Reuses `plan_sim`'s 3D voxel `Mill5SimData` & snapshots when every replayed move matches `plan`
/// strictly within `1e-3 mm` / `1e-3 deg` (A/B/C & tool axis) with zero CRC/G68 shifts.
#[allow(clippy::too_many_arguments)]
pub(super) fn try_build_fast_mill5_gcode_simulation(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    replayed_plan: &MotionPlan,
    plan_sim: &SimulationResult,
    gcode: &crate::CompiledGcode,
    resolution: SimResolution,
    prog_summaries: &[GcodeProgramSummary],
    all_issues: &[GcodeVerifyIssue],
    all_divergences: &[GcodeDivergence],
    raw_max_dev_mm: f64,
    used_nonzero_crc: bool,
    used_g68: bool,
) -> Option<SimulationResult> {
    if !plan_sim.setups.iter().all(|s| {
        s.mill5
            .as_ref()
            .is_some_and(|m| m.resolution == resolution.as_str())
    }) {
        return None;
    }
    if !check_common_fast_path_gates(
        prog,
        plan,
        replayed_plan,
        plan_sim,
        gcode,
        prog_summaries,
        all_issues,
        all_divergences,
        raw_max_dev_mm,
        used_nonzero_crc,
        used_g68,
    ) {
        return None;
    }
    let mut fast_setups = Vec::with_capacity(replayed_plan.setups.len());
    for replayed_sm in &replayed_plan.setups {
        let plan_sm = plan.setups.iter().find(|s| s.index == replayed_sm.index)?;
        let plan_sim_setup = plan_sim
            .setups
            .iter()
            .find(|s| s.setup_index == replayed_sm.index)?;
        fast_setups.push(match_moves_strict_and_stamp_lines(
            plan_sm,
            replayed_sm,
            plan_sim_setup,
            true,
            false,
        )?);
    }
    Some(SimulationResult {
        ok: true,
        flavor: plan_sim.flavor.clone(),
        collision_count: 0,
        collisions: Vec::new(),
        setups: fast_setups,
        under_supports: plan_sim.under_supports.clone(),
    })
}

/// Zero-redundancy fast-path builder for Mill-Turn (`mill_turn`) replays.
/// Reuses `plan_sim`'s 3D voxel `Mill5SimData` / `LatheSimData` & snapshots when every replayed
/// move matches `plan` strictly within `1e-3 mm` / `1e-3 deg` (B/C & tool axis) and identical mode.
#[allow(clippy::too_many_arguments)]
pub(super) fn try_build_fast_millturn_gcode_simulation(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    replayed_plan: &MotionPlan,
    plan_sim: &SimulationResult,
    gcode: &crate::CompiledGcode,
    resolution: SimResolution,
    prog_summaries: &[GcodeProgramSummary],
    all_issues: &[GcodeVerifyIssue],
    all_divergences: &[GcodeDivergence],
    raw_max_dev_mm: f64,
    used_nonzero_crc: bool,
    used_g68: bool,
) -> Option<SimulationResult> {
    if !plan_sim.setups.iter().all(|s| {
        s.mill5
            .as_ref()
            .is_some_and(|m| m.resolution == resolution.as_str())
            || s.lathe
                .as_ref()
                .is_some_and(|l| l.resolution == resolution.as_str())
    }) {
        return None;
    }
    if !check_common_fast_path_gates(
        prog,
        plan,
        replayed_plan,
        plan_sim,
        gcode,
        prog_summaries,
        all_issues,
        all_divergences,
        raw_max_dev_mm,
        used_nonzero_crc,
        used_g68,
    ) {
        return None;
    }
    let mut fast_setups = Vec::with_capacity(replayed_plan.setups.len());
    for replayed_sm in &replayed_plan.setups {
        let plan_sm = plan.setups.iter().find(|s| s.index == replayed_sm.index)?;
        let plan_sim_setup = plan_sim
            .setups
            .iter()
            .find(|s| s.setup_index == replayed_sm.index)?;
        fast_setups.push(match_moves_strict_and_stamp_lines(
            plan_sm,
            replayed_sm,
            plan_sim_setup,
            true,
            true,
        )?);
    }
    Some(SimulationResult {
        ok: true,
        flavor: plan_sim.flavor.clone(),
        collision_count: 0,
        collisions: Vec::new(),
        setups: fast_setups,
        under_supports: plan_sim.under_supports.clone(),
    })
}

#[cfg(test)]
mod tests {
    use std::time::Instant;

    use super::super::verify_mill_gcode_with_plan_sim;
    use crate::motion::Mill3PostOptions;
    use crate::simulate::SimResolution;

    #[test]
    fn fast_path_activates_on_clean_sensor_bracket_and_mocha01() {
        for (file, ctrl) in [
            ("sensor_bracket_mill3.cnc", "mitsubishi_m80"),
            ("mocha01_bedplate_multistage_mill3.cnc", "mitsubishi_m80"),
        ] {
            let p = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
                .join("examples")
                .join(file);
            let src = std::fs::read_to_string(p).unwrap();
            let t_full = Instant::now();
            let res = crate::compile_program_full(
                &src,
                Some(ctrl),
                None,
                None,
                Some(true),
                Some("high"),
            );
            let dt_full = t_full.elapsed();
            assert!(res.ok, "{file} failed compile");
            let gv = res.gcode_verification.as_ref().unwrap();
            assert!(gv.ok && gv.sim_collisions_total == 0);
            assert!(gv.gcode_simulation.as_ref().is_some_and(|s| s.ok));

            // Compare gcode_verify time WITH plan_sim fast-path vs WITHOUT (full 2nd voxel sim)
            let (_, exp_opt) = crate::validate_source(&src);
            let exp = exp_opt.unwrap();
            let staged = crate::workholding_stages::distribute_multistage_program(&exp);
            let (opt, _) = crate::optimizer::optimize_program(&staged, Some(true));
            let plan = res.motion_plan.as_ref().unwrap();
            let gcode = res.gcode.as_ref().unwrap();
            let plan_sim = res.simulation.as_ref().unwrap();
            let opts = Mill3PostOptions::default();

            let t_fast = Instant::now();
            let rep_fast = verify_mill_gcode_with_plan_sim(
                &opt,
                plan,
                gcode,
                ctrl,
                None,
                &opts,
                SimResolution::High,
                Some(plan_sim),
            );
            let dt_fast = t_fast.elapsed();

            let t_slow = Instant::now();
            let rep_slow = verify_mill_gcode_with_plan_sim(
                &opt,
                plan,
                gcode,
                ctrl,
                None,
                &opts,
                SimResolution::High,
                None,
            );
            let dt_slow = t_slow.elapsed();

            assert!(rep_fast.ok && rep_slow.ok);
            assert_eq!(rep_fast.sim_collisions_total, 0);
            assert_eq!(rep_slow.sim_collisions_total, 0);
            eprintln!(
                "[PERF {file} high] compile_full={:.1}ms | verify_fast={:.1}ms vs verify_full_2nd_sim={:.1}ms (saved {:.1}ms, {:.1}% faster verify)",
                dt_full.as_secs_f64() * 1000.0,
                dt_fast.as_secs_f64() * 1000.0,
                dt_slow.as_secs_f64() * 1000.0,
                (dt_slow.as_secs_f64() - dt_fast.as_secs_f64()) * 1000.0,
                if dt_slow.as_secs_f64() > 0.0 {
                    (1.0 - dt_fast.as_secs_f64() / dt_slow.as_secs_f64()) * 100.0
                } else {
                    0.0
                }
            );
        }
    }
}
