//! Compiler-Level Path Smoothing for 3-Axis Milling (`mill_3axis`).
//!
//! Runs automatically after 3-axis motion-plan lowering and auto-parameter annotation as a
//! zero-syntax, geometry-safe compiler optimization pass:
//! 1. **Chord-to-Arc Fitting (`fit_arcs_in_plan`)**: compresses dense coplanar XY faceted linear
//!    chains (`>= 4` consecutive segments approximating a circular arc within `<= 0.005mm` max
//!    radial deviation, sweep `10°..=180°`, radius `0.5..=5000mm`, and exact perpendicular-bisector
//!    center giving `|r_start - r_end| < 0.002mm`) into exact `arc_cw`/`arc_ccw` moves while
//!    respecting Lean 4 `SafetyGate.lean` (`arcConsistentIntB`, `COMP_ON_ARC_MOVE`,
//!    `ARC_INTO_KEEPOUT_BOX`), `gouge_verify`, and `cad_event`/`auto_derived` metadata.
//! 2. **Smooth Corner Feed Modulation (`smooth_corners_in_plan`) & Rolling Corner Arcs
//!    (`roll_sharp_roughing_corners`)**: applies smooth variable-engagement corner deceleration on
//!    sharp (`>= 45°`) linear-to-linear roughing corners (bounded above by programmed feed and
//!    below by the material/tool rubbing floor), plus a safe opt-in tangent corner-rolling helper
//!    (`r = 0.2..=0.5mm`) for roughing interior transitions.
//! 3. **Overlap-Free Finish Lead-In / Lead-Out (`add_finish_overlap`)**: inserts a smooth
//!    `0.5..=1.0mm` tangent overlap along the entry segment on closed finish profiles
//!    (`profile_inside` / `profile_outside`, `leave_wall == 0`, tangential arc lead-out) before
//!    rolling off — eliminating entry/exit witness seams while keeping `G40` cancellation safely
//!    on a linear move in open air.

use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_4, PI, TAU};

use serde_json::json;

use crate::expander::{EvalVal, EvaluatedContour, ExpandedOp, ExpandedProgram, ExpandedSetup};
use crate::gouge_verify::signed_dist_contour;
use crate::motion::{MotionPlan, Move};
use crate::turning_geom::milling_chip_load_bounds;
use crate::units::Dimension;

/// Minimum consecutive coplanar XY linear segments required to fit a circular arc.
pub const MIN_ARC_FIT_SEGMENTS: usize = 4;
/// Maximum allowed vertex radial deviation from the fitted circle (mm).
pub const MAX_ARC_FIT_RADIAL_DEV_MM: f64 = 0.005;
/// Maximum allowed chord-midpoint sagitta deviation from the fitted circle (mm),
/// preventing giant circles from bowing across long straight segments (`CNC-GC06`)
/// while still permitting legitimate coarse circular arc tessellations.
pub const MAX_ARC_FIT_SAGITTA_MM: f64 = 0.15;
/// Maximum chord length ratio (`max_len / min_len`) before tight sagitta enforcement
/// rejects straight-wall + tiny-fillet chains.
const MAX_NONUNIFORM_CHORD_RATIO: f64 = 3.0;
/// Maximum allowed start/end radius mismatch (mm), strictly tighter than Lean 4's 0.050mm gate.
pub const MAX_ARC_END_RAD_ERR_MM: f64 = 0.002;
/// Minimum arc sweep angle (degrees) for chord-to-arc compression.
pub const MIN_ARC_SWEEP_DEG: f64 = 10.0;
/// Maximum arc sweep angle (degrees) for a single fitted arc.
pub const MAX_ARC_SWEEP_DEG: f64 = 180.0;
/// Minimum fitted arc radius (mm).
pub const MIN_ARC_RADIUS_MM: f64 = 0.5;
/// Maximum fitted arc radius (mm).
pub const MAX_ARC_RADIUS_MM: f64 = 5000.0;
/// Maximum per-segment angular step (degrees) so coarse polygons (squares/hexagons/octagons)
/// are never mistaken for circular arcs.
const MAX_SEG_STEP_DEG: f64 = 25.0;
/// Minimum chord length (mm) for any emitted arc (well above Lean 4's 0.020mm degenerate check).
const MIN_ARC_CHORD_MM: f64 = 0.05;
/// Lean 4 `arcConsistentIntB` radial tolerance in microns (50um = 0.050mm).
const LEAN4_ARC_TOL_UM: i64 = 50;
/// Safe finished-part clearance margin (strictly tighter than `gouge_verify::GOUGE_TOL_MM = 0.025`).
const SAFE_GOUGE_MARGIN_MM: f64 = 0.015;
/// Minimum linear-to-linear turn angle (degrees) for roughing corner modulation/rolling.
pub const MIN_SHARP_CORNER_DEG: f64 = 45.0;
/// Target finish overlap distance (mm) along the entry segment before tangential roll-off.
pub const DEFAULT_FINISH_OVERLAP_MM: f64 = 0.75;

/// Diagnostic summary returned by [`optimize_mill3_plan`].
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct PathSmoothingSummary {
    pub arcs_fitted: usize,
    pub linear_moves_compressed: usize,
    pub corners_modulated: usize,
    pub corners_rolled: usize,
    pub finish_overlaps_added: usize,
}

/// Run the full geometry-safe 3-axis path-smoothing optimization pipeline in place.
///
/// Order:
/// 1. Chord-to-arc fitting (`fit_arcs_in_plan`) so dense faceted curves become exact arcs first.
/// 2. Overlap-free finish transitions (`add_finish_overlap`) on closed finish profiles.
/// 3. Smooth corner-approach feed modulation (`smooth_corners_in_plan`) on sharp roughing corners.
pub fn optimize_mill3_plan(
    plan: &mut MotionPlan,
    prog: &ExpandedProgram,
) -> PathSmoothingSummary {
    if plan.flavor != "mill_3axis" {
        return PathSmoothingSummary::default();
    }
    let (arcs_fitted, linear_moves_compressed) = fit_arcs_in_plan(plan, Some(prog));
    let finish_overlaps_added = add_finish_overlap(plan, prog);
    let corners_modulated = smooth_corners_in_plan(plan, prog);
    PathSmoothingSummary {
        arcs_fitted,
        linear_moves_compressed,
        corners_modulated,
        corners_rolled: 0,
        finish_overlaps_added,
    }
}

// ---------------------------------------------------------------------------
// Internal geometry, Lean 4 exact micron safety & program lookup helpers
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy)]
struct KeepOutBoxUm {
    x_min: i64,
    x_max: i64,
    y_min: i64,
    y_max: i64,
    z_min: i64,
    z_max: i64,
}

impl KeepOutBoxUm {
    /// Exact 1:1 Rust port of Lean 4 `SafetyGate.lean::KeepOutBox.arcIntersectsB`.
    fn arc_intersects(&self, x0: i64, y0: i64, z0: i64, z1: i64, i_off: i64, j_off: i64) -> bool {
        if !(self.x_min <= self.x_max && self.y_min <= self.y_max && self.z_min <= self.z_max) {
            return false;
        }
        let z_lo = z0.min(z1);
        let z_hi = z0.max(z1);
        if z_hi < self.z_min || self.z_max < z_lo {
            return false;
        }
        let cx = (x0 as i128) + (i_off as i128);
        let cy = (y0 as i128) + (j_off as i128);
        let r_sq = (i_off as i128) * (i_off as i128) + (j_off as i128) * (j_off as i128);
        let px = cx.clamp(self.x_min as i128, self.x_max as i128);
        let py = cy.clamp(self.y_min as i128, self.y_max as i128);
        let closest_sq = (px - cx) * (px - cx) + (py - cy) * (py - cy);
        let dx_min = (self.x_min as i128) - cx;
        let dx_max = (self.x_max as i128) - cx;
        let dy_min = (self.y_min as i128) - cy;
        let dy_max = (self.y_max as i128) - cy;
        let far_sq = (dx_min * dx_min).max(dx_max * dx_max) + (dy_min * dy_min).max(dy_max * dy_max);
        closest_sq <= r_sq && r_sq <= far_sq
    }
}

#[inline]
fn mm_to_um(mm: f64) -> i64 {
    (mm * 1000.0).round() as i64
}

#[inline]
fn r3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

#[inline]
fn eval_qty_mm(val: Option<&EvalVal>) -> Option<f64> {
    match val {
        Some(EvalVal::Qty(q))
            if matches!(
                q.dimension,
                Dimension::Length | Dimension::Diameter | Dimension::Radius | Dimension::Count
            ) =>
        {
            Some(q.value)
        }
        _ => None,
    }
}

fn extract_setup_keep_outs(setup: &ExpandedSetup) -> Vec<KeepOutBoxUm> {
    let mut out = Vec::new();
    let Some(EvalVal::List(items)) = setup.workholding.get("keep_out") else {
        return out;
    };
    for it in items {
        if let EvalVal::Call { name, kwargs, .. } = it {
            if name != "clamp" {
                continue;
            }
            let center = match kwargs.get("center") {
                Some(EvalVal::Tuple(t)) if t.len() >= 2 => {
                    match (eval_qty_mm(t.first()), eval_qty_mm(t.get(1))) {
                        (Some(cx), Some(cy)) => Some((cx, cy)),
                        _ => None,
                    }
                }
                _ => None,
            };
            let size = match kwargs.get("size") {
                Some(EvalVal::Tuple(t)) if t.len() >= 2 => {
                    match (eval_qty_mm(t.first()), eval_qty_mm(t.get(1))) {
                        (Some(sx), Some(sy)) => Some((sx, sy)),
                        _ => None,
                    }
                }
                _ => None,
            };
            let z_top = eval_qty_mm(kwargs.get("z_top")).unwrap_or(16.0);
            if let (Some((cx, cy)), Some((sx, sy))) = (center, size) {
                out.push(KeepOutBoxUm {
                    x_min: mm_to_um(cx - sx * 0.5),
                    x_max: mm_to_um(cx + sx * 0.5),
                    y_min: mm_to_um(cy - sy * 0.5),
                    y_max: mm_to_um(cy + sy * 0.5),
                    z_min: 0,
                    z_max: mm_to_um(z_top),
                });
            }
        }
    }
    out
}

/// Exact 1:1 Rust port of Lean 4 `SafetyGate.lean::arcConsistentIntB`.
fn arc_consistent_int_b(
    x0: i64,
    y0: i64,
    x1: i64,
    y1: i64,
    i_off: i64,
    j_off: i64,
    tol: i64,
) -> bool {
    let i = i_off as i128;
    let j = j_off as i128;
    let r_start_sq = i * i + j * j;
    let dx_end = (x1 as i128) - ((x0 as i128) + i);
    let dy_end = (y1 as i128) - ((y0 as i128) + j);
    let r_end_sq = dx_end * dx_end + dy_end * dy_end;
    let diff = (r_start_sq - r_end_sq).abs();
    let min_sq = r_start_sq.min(r_end_sq);
    let tol_sq = (tol as i128) * (tol as i128);
    r_start_sq > 0 && (diff <= tol_sq || (diff - tol_sq) * (diff - tol_sq) <= 4 * tol_sq * min_sq)
}

/// Exact 1:1 Rust port of `certify.rs::degenerate_arc_int`.
fn degenerate_arc_int(x0: i64, y0: i64, x1: i64, y1: i64, i_off: i64, j_off: i64) -> bool {
    let dx = (x1 as i128) - (x0 as i128);
    let dy = (y1 as i128) - (y0 as i128);
    let chord_sq = dx * dx + dy * dy;
    let r_sq = (i_off as i128) * (i_off as i128) + (j_off as i128) * (j_off as i128);
    0 < chord_sq && chord_sq <= 400 && 10_000 <= r_sq
}

/// Verify an XY arc after 3-decimal G-code rounding passes strict radial consistency,
/// non-degeneracy, Lean 4 `arcConsistentIntB`, and swept-arc keep-out box clearance.
fn verify_arc_safety(
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    z: f64,
    i_off: f64,
    j_off: f64,
    keep_outs: &[KeepOutBoxUm],
) -> bool {
    let r_start = i_off.hypot(j_off);
    let r_end = (x1 - (x0 + i_off)).hypot(y1 - (y0 + j_off));
    if !r_start.is_finite() || !r_end.is_finite() || r_start < 1e-3 {
        return false;
    }
    if (r_start - r_end).abs() >= MAX_ARC_END_RAD_ERR_MM {
        return false;
    }
    let x0_u = mm_to_um(x0);
    let y0_u = mm_to_um(y0);
    let x1_u = mm_to_um(x1);
    let y1_u = mm_to_um(y1);
    let z_u = mm_to_um(z);
    let i_u = mm_to_um(i_off);
    let j_u = mm_to_um(j_off);

    // Check rounded 3-decimal radius delta as well (matching post_mill3.rs fmt_num)
    let rs_r3 = (i_u as f64 / 1000.0).hypot(j_u as f64 / 1000.0);
    let re_r3 = (((x1_u - (x0_u + i_u)) as f64) / 1000.0)
        .hypot(((y1_u - (y0_u + j_u)) as f64) / 1000.0);
    if (rs_r3 - re_r3).abs() >= MAX_ARC_END_RAD_ERR_MM {
        return false;
    }
    if !arc_consistent_int_b(x0_u, y0_u, x1_u, y1_u, i_u, j_u, LEAN4_ARC_TOL_UM) {
        return false;
    }
    if degenerate_arc_int(x0_u, y0_u, x1_u, y1_u, i_u, j_u) {
        return false;
    }
    if keep_outs
        .iter()
        .any(|ko| ko.arc_intersects(x0_u, y0_u, z_u, z_u, i_u, j_u))
    {
        return false;
    }
    true
}

type OpKey = (usize, String, usize);

fn build_op_lookup<'a>(setup: &'a ExpandedSetup) -> HashMap<OpKey, Vec<&'a ExpandedOp>> {
    let mut map: HashMap<OpKey, Vec<&'a ExpandedOp>> = HashMap::new();
    for step in &setup.steps {
        for op in &step.ops {
            map.entry((step.index, op.kind.clone(), op.span.line))
                .or_default()
                .push(op);
        }
    }
    map
}

fn resolved_tool_name<'a>(mv: &'a Move, ops: Option<&[&'a ExpandedOp]>) -> Option<&'a str> {
    mv.tool_name.as_deref().or_else(|| {
        ops.and_then(|list| {
            list.first()
                .and_then(|op| op.fields.get("tool").and_then(EvalVal::as_str))
        })
    })
}

fn tool_dia_and_flutes(prog: &ExpandedProgram, tool_name: Option<&str>) -> (f64, f64, String) {
    let Some(tn) = tool_name else {
        return (10.0, 3.0, "flat_end_mill".into());
    };
    let Some(tool) = prog.tools.get(tn) else {
        return (10.0, 3.0, "flat_end_mill".into());
    };
    let dia = eval_qty_mm(tool.get("dia")).unwrap_or(10.0).max(0.5);
    let flutes = eval_qty_mm(tool.get("flutes")).unwrap_or(3.0).max(1.0);
    let ttype = tool
        .get("type")
        .and_then(EvalVal::as_str)
        .unwrap_or("flat_end_mill")
        .to_string();
    (dia, flutes, ttype)
}

fn contour_for_op<'a>(
    prog: &'a ExpandedProgram,
    op: &ExpandedOp,
) -> Option<&'a EvaluatedContour> {
    let field_name = match op.kind.as_str() {
        "profile_inside" | "profile_outside" => "contour",
        "pocket" | "rest_pocket" => "boundary",
        _ => return None,
    };
    let cname = op.fields.get(field_name).and_then(EvalVal::as_str)?;
    prog.contours.get(cname)
}

fn islands_for_op<'a>(prog: &'a ExpandedProgram, op: &ExpandedOp) -> Vec<&'a EvaluatedContour> {
    let mut out = Vec::new();
    if let Some(EvalVal::List(items)) = op.fields.get("islands") {
        for it in items {
            if let Some(name) = it.as_str() {
                if let Some(c) = prog.contours.get(name) {
                    out.push(c);
                }
            }
        }
    }
    out
}

/// Evaluate the worst finished-part encroachment (positive = gouge in mm) of a candidate XY point
/// against all matching `ExpandedOp` instances for that move.
fn point_gouge_depth_mm(
    pt: (f64, f64),
    mv: &Move,
    prog: &ExpandedProgram,
    ops: &[&ExpandedOp],
) -> f64 {
    if mv.meta["comp_mode"].as_str() == Some("controller") {
        return 0.0;
    }
    let (dia, _, _) = tool_dia_and_flutes(prog, resolved_tool_name(mv, Some(ops)));
    let tool_r = dia * 0.5;
    let mut worst = 0.0_f64;

    match mv.op_kind.as_str() {
        "profile_inside" | "pocket" | "rest_pocket" => {
            // Point must stay inside at least one matching boundary (if multiple transformed copies)
            // and outside all islands of every matching op.
            let mut best_inside_gouge: Option<f64> = None;
            for op in ops {
                let lw = eval_qty_mm(op.fields.get("leave_wall")).unwrap_or(0.0);
                let req = tool_r + lw;
                if let Some(cont) = contour_for_op(prog, op) {
                    if let Some(sd) = signed_dist_contour(pt, cont, &op.transform) {
                        let g = (req - sd).max(0.0);
                        best_inside_gouge = Some(best_inside_gouge.map_or(g, |cur| cur.min(g)));
                    }
                }
                for isl in islands_for_op(prog, op) {
                    if let Some(sd) = signed_dist_contour(pt, isl, &op.transform) {
                        let g = (req + sd).max(0.0);
                        worst = worst.max(g);
                    }
                }
            }
            if let Some(g) = best_inside_gouge {
                worst = worst.max(g);
            }
        }
        "profile_outside" => {
            for op in ops {
                let lw = eval_qty_mm(op.fields.get("leave_wall")).unwrap_or(0.0);
                let req = tool_r + lw;
                if let Some(cont) = contour_for_op(prog, op) {
                    if let Some(sd) = signed_dist_contour(pt, cont, &op.transform) {
                        let g = (req + sd).max(0.0);
                        worst = worst.max(g);
                    }
                }
            }
        }
        _ => {}
    }
    worst
}

/// Sample an arc from `p0` to `p1` with center `(cx, cy)` and winding `ccw`, checking that no
/// sampled point increases encroachment beyond `max_allowed_gouge` (which respects both
/// `SAFE_GOUGE_MARGIN_MM` and any pre-existing open-pocket overrun on the original endpoints).
fn arc_samples_clear_part(
    p0: (f64, f64),
    p1: (f64, f64),
    cx: f64,
    cy: f64,
    ccw: bool,
    mv: &Move,
    prog: Option<&ExpandedProgram>,
    ops: Option<&[&ExpandedOp]>,
    orig_pts: &[(f64, f64)],
) -> bool {
    let (Some(prog), Some(ops)) = (prog, ops) else {
        return true;
    };
    if ops.is_empty()
        || !matches!(
            mv.op_kind.as_str(),
            "profile_inside" | "profile_outside" | "pocket" | "rest_pocket"
        )
    {
        return true;
    }
    let r = (p0.0 - cx).hypot(p0.1 - cy);
    let a0 = (p0.1 - cy).atan2(p0.0 - cx);
    let a1 = (p1.1 - cy).atan2(p1.0 - cx);
    let mut sweep = a1 - a0;
    if ccw {
        while sweep <= 0.0 {
            sweep += TAU;
        }
    } else {
        while sweep >= 0.0 {
            sweep -= TAU;
        }
    }

    // If original points already crossed an open-pocket edge, allow no additional encroachment.
    let orig_max_g = orig_pts
        .iter()
        .map(|&p| point_gouge_depth_mm(p, mv, prog, ops))
        .fold(0.0_f64, f64::max);
    let limit = if orig_max_g > SAFE_GOUGE_MARGIN_MM {
        orig_max_g + 0.005
    } else {
        SAFE_GOUGE_MARGIN_MM
    };

    let samples = 16usize;
    for k in 1..samples {
        let t = (k as f64) / (samples as f64);
        let ang = a0 + sweep * t;
        let pt = (cx + r * ang.cos(), cy + r * ang.sin());
        if point_gouge_depth_mm(pt, mv, prog, ops) > limit {
            return false;
        }
    }
    true
}

fn has_barrier_meta(mv: &Move) -> bool {
    let Some(obj) = mv.meta.as_object() else {
        return false;
    };
    obj.contains_key("crc")
        || obj.contains_key("crc_lead_in")
        || obj.contains_key("crc_lead_out")
        || obj.contains_key("arc_lead_in")
        || obj.contains_key("arc_lead_out")
        || obj.contains_key("auto_params_summary")
        || obj.contains_key("auto_derived")
        || obj.contains_key("probe")
        || obj.contains_key("inprocess_probe")
        || obj.contains_key("finish_overlap")
}

fn has_cad_event(mv: &Move) -> bool {
    mv.meta.get("cad_event").is_some()
}

fn is_pure_3axis_xy_linear(mv: &Move) -> bool {
    mv.kind == "linear"
        && mv.feed.is_some_and(|f| f > 0.0)
        && mv.a.is_none()
        && mv.b.is_none()
        && mv.c.is_none()
        && mv.tx.is_none()
        && mv.ty.is_none()
        && mv.tz.is_none()
        && !has_barrier_meta(mv)
}

fn moves_compatible_for_arc_run(a: &Move, b: &Move) -> bool {
    a.tool_name == b.tool_name
        && a.step_index == b.step_index
        && a.op_kind == b.op_kind
        && a.source_line == b.source_line
        && a.transform_label == b.transform_label
        && a.feed_mode == b.feed_mode
        && a.coolant == b.coolant
        && a.spindle_dir == b.spindle_dir
        && a.spindle_rpm.zip(b.spindle_rpm).map_or(a.spindle_rpm.is_none() && b.spindle_rpm.is_none(), |(x, y)| (x - y).abs() <= 1e-3)
        && a.feed.zip(b.feed).is_some_and(|(x, y)| (x - y).abs() <= 1e-3)
        && a.meta.get("crc_active") == b.meta.get("crc_active")
        && a.meta.get("comp_mode") == b.meta.get("comp_mode")
}

#[inline]
fn wrap_angle_signed(mut a: f64) -> f64 {
    while a > PI {
        a -= TAU;
    }
    while a <= -PI {
        a += TAU;
    }
    a
}

// ---------------------------------------------------------------------------
// 1. Chord-to-Arc Fitting (`fit_arcs_in_plan`)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy)]
struct FittedArc {
    ccw: bool,
    i_off: f64,
    j_off: f64,
}

#[derive(Debug, Clone, Copy)]
enum ArcFitOutcome {
    /// Fits circle within radial tolerance and passes all safety checks.
    Valid(FittedArc),
    /// Fits circle cleanly, but sweep is still below `MIN_ARC_SWEEP_DEG` — keep extending.
    TooShortSweep,
    /// Circle fit failed (radial deviation, winding reversal, coarse polygon step, >180°, etc.).
    Invalid,
}

/// Fit an exact circular arc to a chain of `>= 5` consecutive XY points (`>= 4` linear moves).
///
/// Uses centroid-shifted Kåsa algebraic least-squares followed by projection onto the exact
/// perpendicular bisector of `(pts[0], pts[last])` so `r_start == r_end` holds to `< 0.002mm`
/// even after 3-decimal G-code formatting.
fn try_fit_arc_to_points(
    pts: &[(f64, f64)],
    z: f64,
    keep_outs: &[KeepOutBoxUm],
    mv_template: &Move,
    prog: Option<&ExpandedProgram>,
    ops: Option<&[&ExpandedOp]>,
) -> ArcFitOutcome {
    if pts.len() < MIN_ARC_FIT_SEGMENTS + 1 {
        return ArcFitOutcome::Invalid;
    }
    let n = pts.len() as f64;
    let mx = pts.iter().map(|p| p.0).sum::<f64>() / n;
    let my = pts.iter().map(|p| p.1).sum::<f64>() / n;

    let mut suu = 0.0;
    let mut suv = 0.0;
    let mut svv = 0.0;
    let mut suuu = 0.0;
    let mut svvv = 0.0;
    let mut suvv = 0.0;
    let mut svuu = 0.0;
    for &(x, y) in pts {
        let u = x - mx;
        let v = y - my;
        let uu = u * u;
        let vv = v * v;
        suu += uu;
        suv += u * v;
        svv += vv;
        suuu += uu * u;
        svvv += vv * v;
        suvv += u * vv;
        svuu += v * uu;
    }

    let det = suu * svv - suv * suv;
    if !det.is_finite() || det.abs() < 1e-12 {
        return ArcFitOutcome::Invalid;
    }
    let rhs_u = 0.5 * (suuu + suvv);
    let rhs_v = 0.5 * (svvv + svuu);
    let cx0 = mx + (rhs_u * svv - rhs_v * suv) / det;
    let cy0 = my + (suu * rhs_v - suv * rhs_u) / det;
    if !cx0.is_finite() || !cy0.is_finite() {
        return ArcFitOutcome::Invalid;
    }

    let p0 = pts[0];
    let pk = *pts.last().unwrap();
    let cdx = pk.0 - p0.0;
    let cdy = pk.1 - p0.1;
    let chord = cdx.hypot(cdy);
    if chord < MIN_ARC_CHORD_MM {
        return ArcFitOutcome::Invalid;
    }

    // Project initial center onto the exact perpendicular bisector of P0..Pk so r_start == r_end.
    let mid_x = 0.5 * (p0.0 + pk.0);
    let mid_y = 0.5 * (p0.1 + pk.1);
    let nx = -cdy / chord;
    let ny = cdx / chord;
    let h = (cx0 - mid_x) * nx + (cy0 - mid_y) * ny;
    let cx = mid_x + h * nx;
    let cy = mid_y + h * ny;
    let r = (p0.0 - cx).hypot(p0.1 - cy);

    if !r.is_finite() || !(MIN_ARC_RADIUS_MM..=MAX_ARC_RADIUS_MM).contains(&r) {
        return ArcFitOutcome::Invalid;
    }

    // Check tight radial deviation at every vertex AND chord-midpoint sagitta bounds,
    // so a long straight wall segment + small corner fillet chords can never be fit with a
    // bowing arc whose sagitta gouges the straight wall (`CNC-GC06`), while still permitting
    // uniformly tessellated circular arcs (e.g. 9° chords on R=20mm, sagitta ≈ 0.062mm).
    for &(px, py) in pts {
        let err = ((px - cx).hypot(py - cy) - r).abs();
        if err > MAX_ARC_FIT_RADIAL_DEV_MM {
            return ArcFitOutcome::Invalid;
        }
    }
    let mut min_seg_len = f64::INFINITY;
    let mut max_seg_len = 0.0_f64;
    let mut max_sagitta = 0.0_f64;
    for win in pts.windows(2) {
        let seg_len = (win[1].0 - win[0].0).hypot(win[1].1 - win[0].1);
        min_seg_len = min_seg_len.min(seg_len);
        max_seg_len = max_seg_len.max(seg_len);
        let mx = 0.5 * (win[0].0 + win[1].0);
        let my = 0.5 * (win[0].1 + win[1].1);
        let sagitta = ((mx - cx).hypot(my - cy) - r).abs();
        max_sagitta = max_sagitta.max(sagitta);
        if sagitta > MAX_ARC_FIT_SAGITTA_MM {
            return ArcFitOutcome::Invalid;
        }
    }
    if min_seg_len > 1e-6
        && (max_seg_len / min_seg_len) > MAX_NONUNIFORM_CHORD_RATIO
        && max_sagitta > SAFE_GOUGE_MARGIN_MM
    {
        return ArcFitOutcome::Invalid;
    }

    // Check monotonic angular progression, consistent winding, and per-segment smoothness.
    let max_step_rad = MAX_SEG_STEP_DEG.to_radians();
    let mut prev_ang = (p0.1 - cy).atan2(p0.0 - cx);
    let mut dir_sign = 0.0_f64;
    let mut total_sweep = 0.0_f64;
    for &(px, py) in &pts[1..] {
        let ang = (py - cy).atan2(px - cx);
        let da = wrap_angle_signed(ang - prev_ang);
        if da.abs() < 1e-6 || da.abs() > max_step_rad + 1e-4 {
            return ArcFitOutcome::Invalid;
        }
        if dir_sign == 0.0 {
            dir_sign = da.signum();
        } else if da.signum() != dir_sign {
            return ArcFitOutcome::Invalid;
        }
        total_sweep += da.abs();
        prev_ang = ang;
    }

    let max_sweep_rad = MAX_ARC_SWEEP_DEG.to_radians() + 1e-3;
    if total_sweep > max_sweep_rad {
        return ArcFitOutcome::Invalid;
    }
    let min_sweep_rad = MIN_ARC_SWEEP_DEG.to_radians() - 1e-4;
    if total_sweep < min_sweep_rad {
        return ArcFitOutcome::TooShortSweep;
    }

    let ccw = dir_sign > 0.0;
    let i_off = cx - p0.0;
    let j_off = cy - p0.1;

    if !verify_arc_safety(p0.0, p0.1, pk.0, pk.1, z, i_off, j_off, keep_outs) {
        return ArcFitOutcome::Invalid;
    }
    if !arc_samples_clear_part(p0, pk, cx, cy, ccw, mv_template, prog, ops, pts) {
        return ArcFitOutcome::Invalid;
    }

    ArcFitOutcome::Valid(FittedArc {
        ccw,
        i_off,
        j_off,
    })
}

/// Compress consecutive coplanar XY linear cutting chains approximating circular arcs into
/// exact `arc_cw` / `arc_ccw` moves across every setup in `plan`.
///
/// Returns `(arcs_fitted, linear_moves_compressed)`.
pub fn fit_arcs_in_plan(
    plan: &mut MotionPlan,
    prog: Option<&ExpandedProgram>,
) -> (usize, usize) {
    let mut total_arcs = 0usize;
    let mut total_compressed = 0usize;

    for setup in &mut plan.setups {
        let exp_setup = prog.and_then(|p| p.setups.iter().find(|s| s.index == setup.index));
        let keep_outs = exp_setup.map(extract_setup_keep_outs).unwrap_or_default();
        let op_lookup = exp_setup.map(build_op_lookup);

        let old_moves = std::mem::take(&mut setup.moves);
        let mut new_moves: Vec<Move> = Vec::with_capacity(old_moves.len());

        let mut cur_x: Option<f64> = None;
        let mut cur_y: Option<f64> = None;
        let mut cur_z: Option<f64> = None;

        let mut i = 0usize;
        while i < old_moves.len() {
            let mv = &old_moves[i];
            let can_start_run = is_pure_3axis_xy_linear(mv)
                && !has_cad_event(mv)
                && cur_x.is_some()
                && cur_y.is_some()
                && cur_z.is_some();

            if can_start_run {
                let start_x = cur_x.unwrap();
                let start_y = cur_y.unwrap();
                let run_z = cur_z.unwrap();
                let first_nx = mv.x.unwrap_or(start_x);
                let first_ny = mv.y.unwrap_or(start_y);
                let first_nz = mv.z.unwrap_or(run_z);

                if (first_nz - run_z).abs() <= 1e-4
                    && (first_nx - start_x).hypot(first_ny - start_y) > 1e-4
                {
                    // Collect maximal contiguous run of compatible coplanar XY linear moves.
                    let mut run_pts: Vec<(f64, f64)> = vec![(start_x, start_y), (first_nx, first_ny)];
                    let mut run_end = i + 1;
                    let mut px = first_nx;
                    let mut py = first_ny;

                    while run_end < old_moves.len() {
                        let cand = &old_moves[run_end];
                        if !is_pure_3axis_xy_linear(cand) || !moves_compatible_for_arc_run(mv, cand)
                        {
                            break;
                        }
                        let nx = cand.x.unwrap_or(px);
                        let ny = cand.y.unwrap_or(py);
                        let nz = cand.z.unwrap_or(run_z);
                        if (nz - run_z).abs() > 1e-4 || (nx - px).hypot(ny - py) <= 1e-4 {
                            break;
                        }
                        run_pts.push((nx, ny));
                        px = nx;
                        py = ny;
                        run_end += 1;
                        // A move carrying `cad_event` may ONLY terminate a run (never be interior)
                        // so `cad_event` is never shifted earlier or dropped.
                        if has_cad_event(cand) {
                            break;
                        }
                    }

                    let run_len = run_end - i;
                    if run_len >= MIN_ARC_FIT_SEGMENTS {
                        let op_key = (mv.step_index, mv.op_kind.clone(), mv.source_line);
                        let ops_slice = op_lookup
                            .as_ref()
                            .and_then(|m| m.get(&op_key))
                            .map(|v| v.as_slice());

                        let mut local = 0usize;
                        while local < run_len {
                            let mut best: Option<(usize, FittedArc)> = None;
                            if local + MIN_ARC_FIT_SEGMENTS <= run_len {
                                for end in (local + MIN_ARC_FIT_SEGMENTS)..=run_len {
                                    match try_fit_arc_to_points(
                                        &run_pts[local..=end],
                                        run_z,
                                        &keep_outs,
                                        mv,
                                        prog,
                                        ops_slice,
                                    ) {
                                        ArcFitOutcome::Valid(arc) => {
                                            best = Some((end, arc));
                                        }
                                        ArcFitOutcome::TooShortSweep => {
                                            // Keep extending until sweep >= MIN_ARC_SWEEP_DEG.
                                        }
                                        ArcFitOutcome::Invalid => {
                                            break;
                                        }
                                    }
                                }
                            }

                            if let Some((end, arc)) = best {
                                let last_mv = &old_moves[i + end - 1];
                                let end_pt = run_pts[end];
                                let mut arc_mv = last_mv.clone();
                                arc_mv.kind = if arc.ccw {
                                    "arc_ccw".into()
                                } else {
                                    "arc_cw".into()
                                };
                                arc_mv.x = Some(end_pt.0);
                                arc_mv.y = Some(end_pt.1);
                                arc_mv.z = Some(run_z);
                                arc_mv.i = Some(arc.i_off);
                                arc_mv.j = Some(arc.j_off);
                                arc_mv.r = None;
                                // Note: `last_mv.clone()` preserves any `cad_event` on the final
                                // move of the fitted arc, as well as `crc_active`/`comp_mode`.
                                new_moves.push(arc_mv);
                                total_arcs += 1;
                                total_compressed += end - local;
                                local = end;
                            } else {
                                new_moves.push(old_moves[i + local].clone());
                                local += 1;
                            }
                        }

                        cur_x = Some(px);
                        cur_y = Some(py);
                        cur_z = Some(run_z);
                        i = run_end;
                        continue;
                    }
                }
            }

            // Default: emit move unchanged and update tracked position.
            update_tracked_pos(mv, &mut cur_x, &mut cur_y, &mut cur_z);
            new_moves.push(mv.clone());
            i += 1;
        }

        setup.moves = new_moves;
    }

    (total_arcs, total_compressed)
}

fn update_tracked_pos(
    mv: &Move,
    cur_x: &mut Option<f64>,
    cur_y: &mut Option<f64>,
    cur_z: &mut Option<f64>,
) {
    match mv.kind.as_str() {
        "rapid" | "linear" | "arc_cw" | "arc_ccw" | "cycle_drill" | "cycle_peck" | "cycle_tap"
        | "cycle_bore" | "cycle_ream" | "probe" => {
            if let Some(x) = mv.x {
                *cur_x = Some(x);
            }
            if let Some(y) = mv.y {
                *cur_y = Some(y);
            }
            if let Some(z) = mv.z {
                *cur_z = Some(z);
            }
        }
        "tool_change" | "home" => {
            *cur_x = None;
            *cur_y = None;
            *cur_z = None;
        }
        _ => {}
    }
}

// ---------------------------------------------------------------------------
// 2. Smooth Corner Feed Modulation (`smooth_corners_in_plan`)
//    & Opt-In Rolling Corner Arcs (`roll_sharp_roughing_corners`)
// ---------------------------------------------------------------------------

fn is_roughing_corner_op(mv: &Move, ops: Option<&[&ExpandedOp]>) -> bool {
    match mv.op_kind.as_str() {
        "pocket" | "rest_pocket" | "slot" => true,
        "profile_outside" | "profile_inside" => ops.is_some_and(|list| {
            list.iter()
                .any(|op| eval_qty_mm(op.fields.get("leave_wall")).unwrap_or(0.0) > 1e-4)
        }),
        _ => false,
    }
}

/// Compute safe corner-approach feed for a sharp (`>= 45°`) linear-to-linear roughing corner,
/// bounded above by `base_feed` and below by the material/tool rubbing floor.
fn compute_corner_feed(
    base_feed: f64,
    turn_rad: f64,
    mv: &Move,
    prog: &ExpandedProgram,
    ops: Option<&[&ExpandedOp]>,
) -> f64 {
    let turn_deg = turn_rad.to_degrees().clamp(MIN_SHARP_CORNER_DEG, 180.0);
    // Smooth variable-engagement scaling: 45° -> 0.85x, 90° -> 0.70x, 135°+ -> 0.55x.
    let t = ((turn_deg - MIN_SHARP_CORNER_DEG) / 90.0).clamp(0.0, 1.0);
    let scale = 0.85 - 0.30 * t;

    let (dia, flutes, ttype) = tool_dia_and_flutes(prog, resolved_tool_name(mv, ops));
    let rpm = mv.spindle_rpm.unwrap_or(6000.0).max(500.0);
    let fz_bounds = milling_chip_load_bounds(&prog.material, &mv.op_kind, &ttype, dia);
    // Rubbing floor: at least 65% of optimal minimum chip load AND at least 45% of programmed feed.
    let fz_floor = fz_bounds.opt_min * 0.65 * flutes * rpm;
    let rubbing_floor = fz_floor.max(base_feed * 0.45).max(40.0).min(base_feed);

    let raw = (base_feed * scale).clamp(rubbing_floor, base_feed);
    ((raw * 10.0).round() / 10.0).clamp(rubbing_floor, base_feed)
}

fn mark_corner_decel(mv: &mut Move) {
    if let Some(obj) = mv.meta.as_object_mut() {
        obj.insert("corner_decel".into(), json!(true));
    } else {
        mv.meta = json!({ "corner_decel": true });
    }
}

/// Apply smooth corner-approach feed deceleration on sharp (`>= 45°`) linear-to-linear
/// roughing corners across all setups without exceeding programmed feed or dropping below
/// the rubbing floor.
///
/// Returns the number of sharp roughing corners modulated.
pub fn smooth_corners_in_plan(plan: &mut MotionPlan, prog: &ExpandedProgram) -> usize {
    let mut modulated = 0usize;

    for setup in &mut plan.setups {
        let Some(exp_setup) = prog.setups.iter().find(|s| s.index == setup.index) else {
            continue;
        };
        let op_lookup = build_op_lookup(exp_setup);

        // First compute max programmed feed per (step_index, op_kind, source_line) so we never
        // double-decelerate segments already slowed by `rest_pocket` or `adaptive_mill`.
        let mut op_max_feed: HashMap<OpKey, f64> = HashMap::new();
        for mv in &setup.moves {
            if mv.kind == "linear" {
                if let Some(f) = mv.feed {
                    if f > 0.0 {
                        let key = (mv.step_index, mv.op_kind.clone(), mv.source_line);
                        op_max_feed
                            .entry(key)
                            .and_modify(|cur| *cur = cur.max(f))
                            .or_insert(f);
                    }
                }
            }
        }

        // Precompute start/end positions for each move so we can inspect (prev, next) pairs cleanly.
        let n = setup.moves.len();
        let mut starts: Vec<Option<(f64, f64, f64)>> = Vec::with_capacity(n);
        let mut ends: Vec<Option<(f64, f64, f64)>> = Vec::with_capacity(n);
        let mut cx: Option<f64> = None;
        let mut cy: Option<f64> = None;
        let mut cz: Option<f64> = None;
        for mv in &setup.moves {
            starts.push(cx.and_then(|x| cy.and_then(|y| cz.map(|z| (x, y, z)))));
            update_tracked_pos(mv, &mut cx, &mut cy, &mut cz);
            ends.push(cx.and_then(|x| cy.and_then(|y| cz.map(|z| (x, y, z)))));
        }

        let old_moves = std::mem::take(&mut setup.moves);
        let mut new_moves: Vec<Move> = Vec::with_capacity(old_moves.len());

        for idx in 0..n {
            let mv = &old_moves[idx];
            let mut handled = false;

            if idx + 1 < n
                && is_pure_3axis_xy_linear(mv)
                && is_pure_3axis_xy_linear(&old_moves[idx + 1])
                && !has_cad_event(mv)
                && mv.meta.get("corner_decel").is_none()
            {
                let next_mv = &old_moves[idx + 1];
                let same_op = mv.tool_name == next_mv.tool_name
                    && mv.step_index == next_mv.step_index
                    && mv.op_kind == next_mv.op_kind
                    && mv.source_line == next_mv.source_line
                    && mv.transform_label == next_mv.transform_label;

                let op_key = (mv.step_index, mv.op_kind.clone(), mv.source_line);
                let ops_slice = op_lookup.get(&op_key).map(|v| v.as_slice());

                if same_op && is_roughing_corner_op(mv, ops_slice) {
                    if let (Some(p0), Some(p1), Some(p2)) = (starts[idx], ends[idx], ends[idx + 1])
                    {
                        let same_z = (p1.2 - p0.2).abs() <= 1e-4 && (p2.2 - p1.2).abs() <= 1e-4;
                        let dx1 = p1.0 - p0.0;
                        let dy1 = p1.1 - p0.1;
                        let dx2 = p2.0 - p1.0;
                        let dy2 = p2.1 - p1.1;
                        let l1 = dx1.hypot(dy1);
                        let l2 = dx2.hypot(dy2);

                        if same_z && l1 >= 0.25 && l2 >= 0.25 {
                            let dot = ((dx1 * dx2 + dy1 * dy2) / (l1 * l2)).clamp(-1.0, 1.0);
                            let turn_rad = dot.acos();
                            if turn_rad >= FRAC_PI_4 - 1e-4 {
                                let base_feed = mv.feed.unwrap();
                                let max_f = op_max_feed.get(&op_key).copied().unwrap_or(base_feed);
                                // Avoid double-decelerating segments already slowed by rest/adaptive.
                                if base_feed >= max_f * 0.85 {
                                    let corner_feed =
                                        compute_corner_feed(base_feed, turn_rad, mv, prog, ops_slice);
                                    if corner_feed < base_feed - 1.0 {
                                        let (dia, _, _) =
                                            tool_dia_and_flutes(prog, resolved_tool_name(mv, ops_slice));
                                        let tool_r = dia * 0.5;
                                        let decel_zone = (tool_r * 0.9).clamp(1.0, 5.0).min(l1 * 0.40);
                                        if l1 > decel_zone * 1.8 && decel_zone >= 0.5 {
                                            // Split into full-speed cruise leg + smooth corner decel leg.
                                            let t_split = 1.0 - decel_zone / l1;
                                            let mid_x = p0.0 + dx1 * t_split;
                                            let mid_y = p0.1 + dy1 * t_split;
                                            let mut cruise = mv.clone();
                                            cruise.x = Some(mid_x);
                                            cruise.y = Some(mid_y);
                                            cruise.z = Some(p1.2);
                                            new_moves.push(cruise);

                                            let mut decel = mv.clone();
                                            decel.x = Some(p1.0);
                                            decel.y = Some(p1.1);
                                            decel.z = Some(p1.2);
                                            decel.feed = Some(corner_feed);
                                            mark_corner_decel(&mut decel);
                                            new_moves.push(decel);
                                        } else {
                                            let mut decel = mv.clone();
                                            decel.feed = Some(corner_feed);
                                            mark_corner_decel(&mut decel);
                                            new_moves.push(decel);
                                        }
                                        modulated += 1;
                                        handled = true;
                                    }
                                }
                            }
                        }
                    }
                }
            }

            if !handled {
                new_moves.push(mv.clone());
            }
        }

        setup.moves = new_moves;
    }

    modulated
}

/// Opt-in safe corner-rolling helper for roughing interior linear-to-linear corners (`>= 45°`).
///
/// Inserts a small tangent blend arc (`r` clamped to `0.2..=0.5mm`) strictly clear of finished
/// walls, islands, and keep-out boxes so machine velocity stays smooth without altering finished
/// contour geometry. Never modifies comp transitions, finishing passes, or metadata events.
///
/// Returns the number of sharp roughing corners rolled.
pub fn roll_sharp_roughing_corners(
    plan: &mut MotionPlan,
    prog: &ExpandedProgram,
    blend_radius_mm: f64,
) -> usize {
    let blend_r = blend_radius_mm.clamp(0.2, 0.5);
    let mut rolled = 0usize;

    for setup in &mut plan.setups {
        let Some(exp_setup) = prog.setups.iter().find(|s| s.index == setup.index) else {
            continue;
        };
        let keep_outs = extract_setup_keep_outs(exp_setup);
        let op_lookup = build_op_lookup(exp_setup);

        let old_moves = std::mem::take(&mut setup.moves);
        let n = old_moves.len();
        let mut new_moves: Vec<Move> = Vec::with_capacity(n);

        let mut cur_x: Option<f64> = None;
        let mut cur_y: Option<f64> = None;
        let mut cur_z: Option<f64> = None;

        for idx in 0..n {
            let mv = &old_moves[idx];
            let p0_opt = cur_x.and_then(|x| cur_y.and_then(|y| cur_z.map(|z| (x, y, z))));

            // Peek next move to see if (mv -> next_mv) forms a sharp roughing corner we can roll.
            if idx + 1 < n
                && is_pure_3axis_xy_linear(mv)
                && !has_cad_event(mv)
                && is_pure_3axis_xy_linear(&old_moves[idx + 1])
            {
                let next_mv = &old_moves[idx + 1];
                let same_op = mv.tool_name == next_mv.tool_name
                    && mv.step_index == next_mv.step_index
                    && mv.op_kind == next_mv.op_kind
                    && mv.source_line == next_mv.source_line
                    && mv.transform_label == next_mv.transform_label
                    && mv.meta.get("crc_active") == next_mv.meta.get("crc_active")
                    && mv.meta.get("comp_mode") == next_mv.meta.get("comp_mode");

                let op_key = (mv.step_index, mv.op_kind.clone(), mv.source_line);
                let ops_slice = op_lookup.get(&op_key).map(|v| v.as_slice());

                // Only roll roughing passes that still have wall allowance (or interior clearing
                // well away from the finished wall) so finished contour geometry is never altered.
                if same_op && is_roughing_corner_op(mv, ops_slice) {
                    if let Some((x0, y0, z0)) = p0_opt {
                        let x1 = mv.x.unwrap_or(x0);
                        let y1 = mv.y.unwrap_or(y0);
                        let z1 = mv.z.unwrap_or(z0);
                        let x2 = next_mv.x.unwrap_or(x1);
                        let y2 = next_mv.y.unwrap_or(y1);
                        let z2 = next_mv.z.unwrap_or(z1);

                        if (z1 - z0).abs() <= 1e-4 && (z2 - z1).abs() <= 1e-4 {
                            let dx1 = x1 - x0;
                            let dy1 = y1 - y0;
                            let dx2 = x2 - x1;
                            let dy2 = y2 - y1;
                            let l1 = dx1.hypot(dy1);
                            let l2 = dx2.hypot(dy2);
                            if l1 > 0.5 && l2 > 0.5 {
                                let u1 = (dx1 / l1, dy1 / l1);
                                let u2 = (dx2 / l2, dy2 / l2);
                                let dot = (u1.0 * u2.0 + u1.1 * u2.1).clamp(-1.0, 1.0);
                                let turn_rad = dot.acos();
                                let cross = u1.0 * u2.1 - u1.1 * u2.0;

                                if turn_rad >= FRAC_PI_4 - 1e-4
                                    && turn_rad <= 150.0_f64.to_radians()
                                    && cross.abs() > 1e-4
                                {
                                    let setback = blend_r * (turn_rad * 0.5).tan();
                                    if setback >= 0.05 && setback <= 0.35 * l1.min(l2) {
                                        let t1 = (x1 - u1.0 * setback, y1 - u1.1 * setback);
                                        let t2 = (x1 + u2.0 * setback, y1 + u2.1 * setback);
                                        let chord = (t2.0 - t1.0).hypot(t2.1 - t1.1);
                                        let ccw = cross > 0.0;
                                        let n1 = if ccw {
                                            (-u1.1, u1.0)
                                        } else {
                                            (u1.1, -u1.0)
                                        };
                                        let cx0 = t1.0 + n1.0 * blend_r;
                                        let cy0 = t1.1 + n1.1 * blend_r;

                                        // Project center onto perpendicular bisector of T1..T2
                                        // for exact r_start == r_end consistency.
                                        if chord >= MIN_ARC_CHORD_MM {
                                            let mx = 0.5 * (t1.0 + t2.0);
                                            let my = 0.5 * (t1.1 + t2.1);
                                            let bnx = -(t2.1 - t1.1) / chord;
                                            let bny = (t2.0 - t1.0) / chord;
                                            let bh = (cx0 - mx) * bnx + (cy0 - my) * bny;
                                            let acx = mx + bh * bnx;
                                            let acy = my + bh * bny;
                                            let i_off = acx - t1.0;
                                            let j_off = acy - t1.1;

                                            let safe_arc = verify_arc_safety(
                                                t1.0, t1.1, t2.0, t2.1, z1, i_off, j_off,
                                                &keep_outs,
                                            ) && arc_samples_clear_part(
                                                t1,
                                                t2,
                                                acx,
                                                acy,
                                                ccw,
                                                mv,
                                                Some(prog),
                                                ops_slice,
                                                &[(x0, y0), (x1, y1), (x2, y2)],
                                            );

                                            if safe_arc {
                                                let mut leg1 = mv.clone();
                                                leg1.x = Some(t1.0);
                                                leg1.y = Some(t1.1);
                                                leg1.z = Some(z1);
                                                new_moves.push(leg1);

                                                let mut blend = mv.clone();
                                                blend.kind = if ccw {
                                                    "arc_ccw".into()
                                                } else {
                                                    "arc_cw".into()
                                                };
                                                blend.x = Some(t2.0);
                                                blend.y = Some(t2.1);
                                                blend.z = Some(z1);
                                                blend.i = Some(i_off);
                                                blend.j = Some(j_off);
                                                blend.r = None;
                                                blend.feed = mv
                                                    .feed
                                                    .zip(next_mv.feed)
                                                    .map(|(a, b)| a.min(b))
                                                    .or(mv.feed);
                                                if let Some(obj) = blend.meta.as_object_mut() {
                                                    obj.insert("corner_roll".into(), json!(true));
                                                } else {
                                                    blend.meta = json!({ "corner_roll": true });
                                                }
                                                new_moves.push(blend);

                                                // Advance current position to T2 so next_mv starts
                                                // cleanly from T2 -> (x2, y2).
                                                cur_x = Some(t2.0);
                                                cur_y = Some(t2.1);
                                                cur_z = Some(z1);
                                                rolled += 1;
                                                continue;
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }

            update_tracked_pos(mv, &mut cur_x, &mut cur_y, &mut cur_z);
            new_moves.push(mv.clone());
        }

        setup.moves = new_moves;
    }

    rolled
}

// ---------------------------------------------------------------------------
// 3. Overlap-Free Finish Lead-In / Lead-Out (`add_finish_overlap`)
// ---------------------------------------------------------------------------

fn rotate_pt_around(pt: (f64, f64), center: (f64, f64), angle: f64) -> (f64, f64) {
    let c = angle.cos();
    let s = angle.sin();
    let dx = pt.0 - center.0;
    let dy = pt.1 - center.1;
    (center.0 + dx * c - dy * s, center.1 + dx * s + dy * c)
}

fn arc_start_tangent(p_start: (f64, f64), i_off: f64, j_off: f64, ccw: bool) -> Option<(f64, f64)> {
    let r = i_off.hypot(j_off);
    if r < 1e-4 {
        return None;
    }
    // Vector from center to start point is (-i_off, -j_off).
    let rx = -i_off / r;
    let ry = -j_off / r;
    let _ = p_start;
    if ccw {
        Some((-ry, rx))
    } else {
        Some((ry, -rx))
    }
}

/// Add a smooth `0.5..=1.0mm` tangent overlap along the entry segment before tangential roll-off
/// on closed finish profiles (`profile_inside`, `profile_outside` with `leave_wall == 0` and
/// clean tangential `arc_lead_out`), ensuring `G40` cancellation remains on a linear move in open
/// air and zero gouges or keep-out violations are introduced.
///
/// Returns the number of finish passes enhanced with an overlap.
pub fn add_finish_overlap(plan: &mut MotionPlan, prog: &ExpandedProgram) -> usize {
    let mut overlaps_added = 0usize;

    for setup in &mut plan.setups {
        let Some(exp_setup) = prog.setups.iter().find(|s| s.index == setup.index) else {
            continue;
        };
        let keep_outs = extract_setup_keep_outs(exp_setup);
        let op_lookup = build_op_lookup(exp_setup);

        // Track start/end XYZ of every move before transforming.
        let n = setup.moves.len();
        let mut ends: Vec<Option<(f64, f64, f64)>> = Vec::with_capacity(n);
        let mut cx: Option<f64> = None;
        let mut cy: Option<f64> = None;
        let mut cz: Option<f64> = None;
        for mv in &setup.moves {
            update_tracked_pos(mv, &mut cx, &mut cy, &mut cz);
            ends.push(cx.and_then(|x| cy.and_then(|y| cz.map(|z| (x, y, z)))));
        }

        let old_moves = std::mem::take(&mut setup.moves);
        let mut new_moves: Vec<Move> = Vec::with_capacity(n + 8);

        let mut i = 0usize;
        while i < n {
            // Detect a closed finish profile pass bounded by `arc_lead_in` .. `arc_lead_out`.
            let mv = &old_moves[i];
            let is_arc_lead_in = matches!(mv.kind.as_str(), "arc_cw" | "arc_ccw")
                && mv.meta["arc_lead_in"].as_bool() == Some(true)
                && matches!(mv.op_kind.as_str(), "profile_inside" | "profile_outside");

            if is_arc_lead_in {
                let op_key = (mv.step_index, mv.op_kind.clone(), mv.source_line);
                let ops_slice = op_lookup.get(&op_key).map(|v| v.as_slice());
                let is_zero_leave_wall = ops_slice.is_some_and(|list| {
                    !list.is_empty()
                        && list.iter().all(|op| {
                            eval_qty_mm(op.fields.get("leave_wall"))
                                .unwrap_or(0.0)
                                .abs()
                                <= 1e-6
                        })
                });

                // Find matching `arc_lead_out` within the same Z pass / op.
                let mut lead_out_idx: Option<usize> = None;
                if is_zero_leave_wall {
                    for j in (i + 2)..n {
                        let cand = &old_moves[j];
                        if cand.step_index != mv.step_index
                            || cand.op_kind != mv.op_kind
                            || cand.source_line != mv.source_line
                            || matches!(cand.kind.as_str(), "rapid" | "tool_change" | "pause")
                        {
                            break;
                        }
                        if matches!(cand.kind.as_str(), "arc_cw" | "arc_ccw")
                            && cand.meta["arc_lead_out"].as_bool() == Some(true)
                        {
                            lead_out_idx = Some(j);
                            break;
                        }
                    }
                }

                if let Some(lo_idx) = lead_out_idx {
                    // Idempotency guard: skip if overlap already inserted.
                    let already_overlapped = old_moves[lo_idx - 1]
                        .meta
                        .get("finish_overlap")
                        .and_then(|v| v.as_bool())
                        == Some(true);

                    if !already_overlapped {
                        if let (Some(p_start), Some(p_end), Some(a_out_pos)) =
                            (ends[i], ends[lo_idx - 1], ends[lo_idx])
                        {
                            let z_cut = p_start.2;
                            let closed = (p_end.0 - p_start.0).hypot(p_end.1 - p_start.1) <= 0.02
                                && (p_end.2 - z_cut).abs() <= 1e-4
                                && (a_out_pos.2 - z_cut).abs() <= 1e-4;

                            let first_cut = &old_moves[i + 1];
                            let lead_out_mv = &old_moves[lo_idx];
                            let has_crc_lead_out = lo_idx + 1 < n
                                && old_moves[lo_idx + 1].kind == "linear"
                                && old_moves[lo_idx + 1].meta["crc"].as_str() == Some("G40");

                            if closed {
                                if let Some((overlap_mv, new_lo_mv, new_crc_mv)) =
                                    build_finish_overlap_moves(
                                        (p_start.0, p_start.1),
                                        (p_end.0, p_end.1),
                                        z_cut,
                                        first_cut,
                                        ends[i + 1],
                                        lead_out_mv,
                                        (a_out_pos.0, a_out_pos.1),
                                        if has_crc_lead_out {
                                            Some((&old_moves[lo_idx + 1], ends[lo_idx + 1]))
                                        } else {
                                            None
                                        },
                                        &keep_outs,
                                        prog,
                                        ops_slice,
                                    )
                                {
                                    // Emit lead-in + full contour cut untouched.
                                    for k in i..lo_idx {
                                        new_moves.push(old_moves[k].clone());
                                    }
                                    // Emit smooth tangent overlap along entry segment.
                                    new_moves.push(overlap_mv);
                                    // Emit shifted/rotated tangential lead-out arc.
                                    new_moves.push(new_lo_mv);
                                    if let Some(crc_mv) = new_crc_mv {
                                        new_moves.push(crc_mv);
                                        i = lo_idx + 2;
                                    } else {
                                        i = lo_idx + 1;
                                    }
                                    overlaps_added += 1;
                                    continue;
                                }
                            }
                        }
                    }
                }
            }

            new_moves.push(old_moves[i].clone());
            i += 1;
        }

        setup.moves = new_moves;
    }

    overlaps_added
}

#[allow(clippy::too_many_arguments)]
fn build_finish_overlap_moves(
    p_start: (f64, f64),
    p_end: (f64, f64),
    z_cut: f64,
    first_cut: &Move,
    first_cut_end: Option<(f64, f64, f64)>,
    lead_out_mv: &Move,
    a_out: (f64, f64),
    crc_lead_out: Option<(&Move, Option<(f64, f64, f64)>)>,
    keep_outs: &[KeepOutBoxUm],
    prog: &ExpandedProgram,
    ops_slice: Option<&[&ExpandedOp]>,
) -> Option<(Move, Move, Option<Move>)> {
    let lo_i = lead_out_mv.i?;
    let lo_j = lead_out_mv.j?;
    let lo_ccw = lead_out_mv.kind == "arc_ccw";
    let t_lo = arc_start_tangent(p_end, lo_i, lo_j, lo_ccw)?;
    let c_out = (p_end.0 + lo_i, p_end.1 + lo_j);

    // Helper to strip `cad_event` / `crc` from cloned template for the new overlap move.
    let make_overlap_meta = |src: &Move| -> serde_json::Value {
        let mut obj = src.meta.as_object().cloned().unwrap_or_default();
        obj.remove("cad_event");
        obj.remove("crc");
        obj.remove("crc_lead_in");
        obj.remove("crc_lead_out");
        obj.remove("arc_lead_in");
        obj.remove("arc_lead_out");
        obj.remove("auto_params_summary");
        obj.remove("auto_derived");
        obj.insert("finish_overlap".into(), json!(true));
        serde_json::Value::Object(obj)
    };

    match first_cut.kind.as_str() {
        "linear" => {
            let p1 = first_cut_end?;
            if (p1.2 - z_cut).abs() > 1e-4 {
                return None;
            }
            let dx = p1.0 - p_start.0;
            let dy = p1.1 - p_start.1;
            let seg_len = dx.hypot(dy);
            if seg_len < 1.5 {
                return None;
            }
            let t0 = (dx / seg_len, dy / seg_len);
            // Must be tangential at the seam.
            if t0.0 * t_lo.0 + t0.1 * t_lo.1 < 0.98 {
                return None;
            }

            let ov = DEFAULT_FINISH_OVERLAP_MM
                .min(seg_len * 0.35)
                .clamp(0.5, 1.0);
            let shift = (t0.0 * ov, t0.1 * ov);
            let p_ov = (p_end.0 + shift.0, p_end.1 + shift.1);
            let new_a_out = (a_out.0 + shift.0, a_out.1 + shift.1);
            let new_c_out = (c_out.0 + shift.0, c_out.1 + shift.1);

            if !verify_arc_safety(
                p_ov.0,
                p_ov.1,
                new_a_out.0,
                new_a_out.1,
                z_cut,
                lo_i,
                lo_j,
                keep_outs,
            ) {
                return None;
            }
            if !arc_samples_clear_part(
                p_ov,
                new_a_out,
                new_c_out.0,
                new_c_out.1,
                lo_ccw,
                lead_out_mv,
                Some(prog),
                ops_slice,
                &[p_end, a_out],
            ) {
                return None;
            }

            let new_crc = if let Some((crc_mv, crc_end_opt)) = crc_lead_out {
                let l_out = crc_end_opt?;
                let new_l_out = (l_out.0 + shift.0, l_out.1 + shift.1);
                if let Some(ops) = ops_slice {
                    let orig_g = point_gouge_depth_mm((l_out.0, l_out.1), crc_mv, prog, ops);
                    let new_g = point_gouge_depth_mm(new_l_out, crc_mv, prog, ops);
                    if new_g > orig_g.max(SAFE_GOUGE_MARGIN_MM) + 0.005 {
                        return None;
                    }
                }
                let mut m = crc_mv.clone();
                m.x = Some(new_l_out.0);
                m.y = Some(new_l_out.1);
                m.z = Some(z_cut);
                Some(m)
            } else {
                None
            };

            let mut ov_mv = first_cut.clone();
            ov_mv.kind = "linear".into();
            ov_mv.x = Some(p_ov.0);
            ov_mv.y = Some(p_ov.1);
            ov_mv.z = Some(z_cut);
            ov_mv.i = None;
            ov_mv.j = None;
            ov_mv.r = None;
            ov_mv.meta = make_overlap_meta(first_cut);

            let mut new_lo = lead_out_mv.clone();
            new_lo.x = Some(new_a_out.0);
            new_lo.y = Some(new_a_out.1);
            new_lo.z = Some(z_cut);
            new_lo.i = Some(lo_i);
            new_lo.j = Some(lo_j);

            Some((ov_mv, new_lo, new_crc))
        }
        "arc_cw" | "arc_ccw" => {
            let f_i = first_cut.i?;
            let f_j = first_cut.j?;
            let f_ccw = first_cut.kind == "arc_ccw";
            let r_bore = f_i.hypot(f_j);
            if r_bore < 1.5 {
                return None;
            }
            let t0 = arc_start_tangent(p_start, f_i, f_j, f_ccw)?;
            if t0.0 * t_lo.0 + t0.1 * t_lo.1 < 0.98 {
                return None;
            }
            // Compute available sweep of first_cut so overlap stays strictly within first_cut.
            let c_bore = (p_start.0 + f_i, p_start.1 + f_j);
            let p1 = first_cut_end?;
            let a0 = (p_start.1 - c_bore.1).atan2(p_start.0 - c_bore.0);
            let a1 = (p1.1 - c_bore.1).atan2(p1.0 - c_bore.0);
            let first_sweep = if (p1.0 - p_start.0).hypot(p1.1 - p_start.1) <= 1e-3 {
                TAU
            } else {
                let mut d = a1 - a0;
                if f_ccw {
                    while d <= 0.0 {
                        d += TAU;
                    }
                    d
                } else {
                    while d >= 0.0 {
                        d -= TAU;
                    }
                    -d
                }
            };
            let first_arc_len = r_bore * first_sweep;
            if first_arc_len < 1.5 {
                return None;
            }
            let max_ov = (first_arc_len * 0.25).min(r_bore * 0.45);
            if max_ov < 0.5 {
                return None;
            }
            let ov = DEFAULT_FINISH_OVERLAP_MM.min(max_ov).clamp(0.5, 1.0);
            let d_theta = if f_ccw { ov / r_bore } else { -ov / r_bore };

            // Rigid rotation of p_end, c_out, a_out (and l_out) around c_bore by d_theta.
            let p_ov = rotate_pt_around(p_end, c_bore, d_theta);
            let new_c_out = rotate_pt_around(c_out, c_bore, d_theta);
            let new_a_out = rotate_pt_around(a_out, c_bore, d_theta);

            // Round p_ov to 3 decimals and recompute exact bisector center for zero-drift G02/G03.
            let p_ov_r = (r3(p_ov.0), r3(p_ov.1));
            let ov_i = c_bore.0 - p_end.0;
            let ov_j = c_bore.1 - p_end.1;
            let new_lo_i = new_c_out.0 - p_ov_r.0;
            let new_lo_j = new_c_out.1 - p_ov_r.1;

            // Project rotated lead-out center onto perpendicular bisector of p_ov_r -> new_a_out.
            let lo_chord = (new_a_out.0 - p_ov_r.0).hypot(new_a_out.1 - p_ov_r.1);
            if lo_chord < MIN_ARC_CHORD_MM {
                return None;
            }
            let lo_mx = 0.5 * (p_ov_r.0 + new_a_out.0);
            let lo_my = 0.5 * (p_ov_r.1 + new_a_out.1);
            let lo_nx = -(new_a_out.1 - p_ov_r.1) / lo_chord;
            let lo_ny = (new_a_out.0 - p_ov_r.0) / lo_chord;
            let lo_h = (new_c_out.0 - lo_mx) * lo_nx + (new_c_out.1 - lo_my) * lo_ny;
            let exact_c_out = (lo_mx + lo_h * lo_nx, lo_my + lo_h * lo_ny);
            let exact_lo_i = exact_c_out.0 - p_ov_r.0;
            let exact_lo_j = exact_c_out.1 - p_ov_r.1;
            let _ = (new_lo_i, new_lo_j);

            if !verify_arc_safety(p_end.0, p_end.1, p_ov_r.0, p_ov_r.1, z_cut, ov_i, ov_j, keep_outs)
            {
                return None;
            }
            if !verify_arc_safety(
                p_ov_r.0,
                p_ov_r.1,
                new_a_out.0,
                new_a_out.1,
                z_cut,
                exact_lo_i,
                exact_lo_j,
                keep_outs,
            ) {
                return None;
            }
            if !arc_samples_clear_part(
                p_end,
                p_ov_r,
                c_bore.0,
                c_bore.1,
                f_ccw,
                first_cut,
                Some(prog),
                ops_slice,
                &[p_start, p_end],
            ) {
                return None;
            }
            if !arc_samples_clear_part(
                p_ov_r,
                new_a_out,
                exact_c_out.0,
                exact_c_out.1,
                lo_ccw,
                lead_out_mv,
                Some(prog),
                ops_slice,
                &[p_end, a_out],
            ) {
                return None;
            }

            let new_crc = if let Some((crc_mv, crc_end_opt)) = crc_lead_out {
                let l_out = crc_end_opt?;
                let new_l_out = rotate_pt_around((l_out.0, l_out.1), c_bore, d_theta);
                if let Some(ops) = ops_slice {
                    let orig_g = point_gouge_depth_mm((l_out.0, l_out.1), crc_mv, prog, ops);
                    let new_g = point_gouge_depth_mm(new_l_out, crc_mv, prog, ops);
                    if new_g > orig_g.max(SAFE_GOUGE_MARGIN_MM) + 0.005 {
                        return None;
                    }
                }
                let mut m = crc_mv.clone();
                m.x = Some(new_l_out.0);
                m.y = Some(new_l_out.1);
                m.z = Some(z_cut);
                Some(m)
            } else {
                None
            };

            let mut ov_mv = first_cut.clone();
            ov_mv.kind = first_cut.kind.clone();
            ov_mv.x = Some(p_ov_r.0);
            ov_mv.y = Some(p_ov_r.1);
            ov_mv.z = Some(z_cut);
            ov_mv.i = Some(ov_i);
            ov_mv.j = Some(ov_j);
            ov_mv.r = None;
            ov_mv.meta = make_overlap_meta(first_cut);

            let mut new_lo = lead_out_mv.clone();
            new_lo.x = Some(new_a_out.0);
            new_lo.y = Some(new_a_out.1);
            new_lo.z = Some(z_cut);
            new_lo.i = Some(exact_lo_i);
            new_lo.j = Some(exact_lo_j);

            Some((ov_mv, new_lo, new_crc))
        }
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion::SetupMotion;

    fn make_xy_linear(x: f64, y: f64, z: f64, feed: f64) -> Move {
        Move {
            kind: "linear".into(),
            x: Some(x),
            y: Some(y),
            z: Some(z),
            feed: Some(feed),
            feed_mode: Some("mm_min".into()),
            tool_name: Some("em_10".into()),
            op_kind: "profile_outside".into(),
            step_index: 1,
            source_line: 42,
            ..Default::default()
        }
    }

    fn make_plan_with_moves(moves: Vec<Move>) -> MotionPlan {
        MotionPlan {
            program_name: "UnitTest".into(),
            flavor: "mill_3axis".into(),
            material: "6061-T6".into(),
            tools_used: vec!["em_10".into()],
            tools_declared: vec!["em_10".into()],
            tool_declared_slots: HashMap::new(),
            setups: vec![SetupMotion {
                index: 1,
                title: "Op 1".into(),
                orientation: "+Z".into(),
                work_offset: "G54".into(),
                work_offsets: Vec::new(),
                station_order: None,
                g52_shift: None,
                datum_comments: vec![],
                soft_jaw: None,
                flipped: false,
                setup_pause: None,
                engagement_opt: None,
                moves,
            }],
        }
    }

    #[test]
    fn keepout_box_guard_blocks_full_circle_arc_collision() {
        // Arc of R=20mm centered at (0, 0) at Z=5mm passes through (0, -20) on its full circle,
        // even if the arc segment itself is only in the +Y half (0..90 deg).
        // Lean 4 `KeepOutBox.arcIntersectsB` checks the full circle, so our guard must reject it!
        let clamp = KeepOutBoxUm {
            x_min: mm_to_um(-5.0),
            x_max: mm_to_um(5.0),
            y_min: mm_to_um(-25.0),
            y_max: mm_to_um(-15.0),
            z_min: 0,
            z_max: mm_to_um(16.0),
        };
        assert!(
            !verify_arc_safety(20.0, 0.0, 0.0, 20.0, 5.0, -20.0, 0.0, &[clamp]),
            "arc whose full circle intersects a keep-out box at Z=5mm must be rejected"
        );
        // Same arc at Z=-5mm (below clamp z_min=0) is strictly clear!
        assert!(
            verify_arc_safety(20.0, 0.0, 0.0, 20.0, -5.0, -20.0, 0.0, &[clamp]),
            "arc at Z=-5mm below clamp Z=[0,16] must be accepted"
        );
    }

    #[test]
    fn metadata_barriers_never_dropped_or_merged_across() {
        // 10-segment 90° arc with a `cad_event` on segment 5 (interior) and segment 10 (final).
        let r = 20.0;
        let mut moves = vec![Move {
            kind: "rapid".into(),
            x: Some(r),
            y: Some(0.0),
            z: Some(-3.0),
            tool_name: Some("em_10".into()),
            op_kind: "profile_outside".into(),
            step_index: 1,
            source_line: 42,
            ..Default::default()
        }];
        for k in 1..=10 {
            let ang = (PI * 0.5) * (k as f64) / 10.0;
            let mut mv = make_xy_linear(r * ang.cos(), r * ang.sin(), -3.0, 1000.0);
            if k == 5 {
                mv.meta = json!({ "cad_event": { "kind": "marker_mid" } });
            } else if k == 10 {
                mv.meta = json!({ "cad_event": { "kind": "marker_end" } });
            }
            moves.push(mv);
        }
        let mut plan = make_plan_with_moves(moves);
        let (arcs, compressed) = fit_arcs_in_plan(&mut plan, None);
        assert_eq!(arcs, 2, "should split cleanly into 2 arcs at interior cad_event");
        assert_eq!(compressed, 10);

        let cad_kinds: Vec<&str> = plan.setups[0]
            .moves
            .iter()
            .filter_map(|m| m.meta.get("cad_event")?.get("kind")?.as_str())
            .collect();
        assert_eq!(
            cad_kinds,
            vec!["marker_mid", "marker_end"],
            "both interior and final cad_event metadata must be preserved in order"
        );
    }

    #[test]
    fn crc_toggle_and_auto_derived_never_merged_into_arcs() {
        let r = 25.0;
        let mut moves = vec![Move {
            kind: "rapid".into(),
            x: Some(r),
            y: Some(0.0),
            z: Some(-2.0),
            tool_name: Some("em_10".into()),
            op_kind: "profile_outside".into(),
            step_index: 1,
            source_line: 42,
            ..Default::default()
        }];
        for k in 1..=8 {
            let ang = (PI * 0.5) * (k as f64) / 8.0;
            let mut mv = make_xy_linear(r * ang.cos(), r * ang.sin(), -2.0, 1000.0);
            if k == 1 {
                mv.meta = json!({ "crc": "G41", "crc_lead_in": true });
            } else if k == 8 {
                mv.meta = json!({ "crc": "G40", "crc_lead_out": true });
            } else if k == 4 {
                mv.meta = json!({ "auto_derived": true });
            }
            moves.push(mv);
        }
        let mut plan = make_plan_with_moves(moves);
        let (arcs, _) = fit_arcs_in_plan(&mut plan, None);
        assert_eq!(arcs, 0, "barriers break chain into runs < 4 segments, so 0 arcs fitted");
        for mv in &plan.setups[0].moves {
            if mv.meta.get("crc").is_some() {
                assert_eq!(mv.kind, "linear", "G41/G40 must stay linear");
            }
        }
    }

    #[test]
    fn smooth_corners_and_overlap_are_idempotent() {
        // 1. Corner modulation idempotency on sensor_bracket_mill3.cnc (whose multi-depth finish
        //    profiles use continuous helical ramping).
        let src = include_str!("../examples/sensor_bracket_mill3.cnc");
        let (rep, exp_opt) = crate::validate_source(src);
        assert!(rep.ok());
        let exp = exp_opt.unwrap();
        let (opt, _) = crate::optimizer::optimize_program(&exp, Some(true));
        let mut plan = crate::compiler_mill3::compile_mill3(&opt);
        let first = optimize_mill3_plan(&mut plan, &opt);
        assert!(first.corners_modulated >= 4);

        let second = optimize_mill3_plan(&mut plan, &opt);
        assert_eq!(second.arcs_fitted, 0, "second pass should be idempotent for arcs");
        assert_eq!(second.finish_overlaps_added, 0, "second pass should be idempotent for overlaps");
        assert_eq!(second.corners_modulated, 0, "second pass should be idempotent for corners");

        // 2. Finish-overlap idempotency on a single-pass planar closed finish bore.
        let bore_src = r#"clearnc v1
program "Planar_Finish_Overlap_Idempotent" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 100mm, 20mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 22mm, reach: 35mm, center_cutting: true }
}
contour bore { circle center: (0mm, 0mm), dia: 40mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -14mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Finish Bore" {
    profile_inside {
      tool: em10
      contour: bore
      z_top: 0mm
      z_bottom: -5mm
      step_down: 5mm
      lead_in: arc(rad: 4mm)
      speed: 6000 rpm
      feed: 800 mm/min
      coolant: flood
    }
  }
}
"#;
        let (brep, bexp_opt) = crate::validate_source(bore_src);
        assert!(brep.ok());
        let bexp = bexp_opt.unwrap();
        let (bopt, _) = crate::optimizer::optimize_program(&bexp, Some(true));
        let mut bplan = crate::compiler_mill3::compile_mill3(&bopt);
        let bfirst = optimize_mill3_plan(&mut bplan, &bopt);
        assert_eq!(bfirst.finish_overlaps_added, 1, "planar finish bore should get 1 overlap");
        let bsecond = optimize_mill3_plan(&mut bplan, &bopt);
        assert_eq!(bsecond.finish_overlaps_added, 0, "second pass should be idempotent for overlaps");
    }

    #[test]
    fn arc_fit_rejects_long_straight_wall_plus_tiny_fillet_sagitta_gouge() {
        // Reproduces CNC-GC06 on a 92.1 mm straight pocket wall followed by tiny R0.2 mm
        // offset-fillet chords: vertices alone lie within 0.01 mm of a giant R≈429 mm circle,
        // but the segment midpoint sagitta bows 2.47 mm into the straight wall.
        let pts = [
            (92.0, -220.9),
            (92.0, -128.8),
            (91.99, -128.7),
            (91.95, -128.62),
            (91.88, -128.56),
        ];
        let mv = make_xy_linear(92.0, -220.9, -5.0, 800.0);
        assert!(
            matches!(
                try_fit_arc_to_points(&pts, -5.0, &[], &mv, None, None),
                ArcFitOutcome::Invalid
            ),
            "must reject giant arc whose midpoint sagitta bows into straight wall"
        );
    }
}
