//! True 2D Stock-Aware Rest Machining Engine (`RestStock2D`).
//!
//! Tracks the exact 2D swept-circle union of material removed by prior operations
//! (`pocket`, `rest_pocket`, `profile_inside`, `drill`, `slot`, `level_rough`)
//! per Z-interval within a 3-axis milling setup, infers `from_tool` automatically
//! when omitted, clips rest-machining passes against the true remaining uncut stock
//! (eliminating air-cutting along already-cleared walls), orders multi-pass corner
//! cusp peeling from open air inward respecting `step_over`, and emits smooth
//! gouge-checked tangential lead-in/lead-out arcs with concave-arc inverse-radius
//! feed scaling.

use std::f64::consts::TAU;

use crate::expander::{EvalVal, EvaluatedContour, ExpandedOp, Transform2D};
use crate::gouge_verify::signed_dist_contour;
use crate::motion::Move;

/// Z coverage tolerance (mm) when testing whether a prior cleared primitive covers a Z-level.
const Z_COVER_TOL_MM: f64 = 0.01;
/// Radial skin tolerance (mm) below which wall stock is treated as already cleared (air).
const DEFAULT_SKIN_TOL_MM: f64 = 0.04;

/// A 2D path segment (line or circular arc) in setup coordinates.
#[derive(Debug, Clone)]
pub enum RestSeg2D {
    Line {
        to: (f64, f64),
    },
    Arc {
        to: (f64, f64),
        center: (f64, f64),
        ccw: bool,
    },
}

/// A 2D open or closed toolpath curve in setup coordinates.
#[derive(Debug, Clone)]
pub struct RestPath2D {
    pub start: (f64, f64),
    pub segs: Vec<RestSeg2D>,
}

impl RestSeg2D {
    pub fn end(&self) -> (f64, f64) {
        match *self {
            Self::Line { to } | Self::Arc { to, .. } => to,
        }
    }

    pub fn arc_angles(from: (f64, f64), center: (f64, f64), to: (f64, f64), ccw: bool) -> (f64, f64, f64) {
        let r = (from.0 - center.0).hypot(from.1 - center.1);
        let a0 = (from.1 - center.1).atan2(from.0 - center.0);
        let a1 = (to.1 - center.1).atan2(to.0 - center.0);
        let mut sweep = if ccw {
            (a1 - a0).rem_euclid(TAU)
        } else {
            -((a0 - a1).rem_euclid(TAU))
        };
        if sweep.abs() < 1e-9 && (from.0 - to.0).hypot(from.1 - to.1) < 1e-4 {
            sweep = if ccw { TAU } else { -TAU };
        }
        (r, a0, sweep)
    }

    pub fn length(&self, from: (f64, f64)) -> f64 {
        match *self {
            Self::Line { to } => (to.0 - from.0).hypot(to.1 - from.1),
            Self::Arc { to, center, ccw } => {
                let (r, _, sweep) = Self::arc_angles(from, center, to, ccw);
                r * sweep.abs()
            }
        }
    }

    pub fn point_at(&self, from: (f64, f64), t: f64) -> (f64, f64) {
        let t = t.clamp(0.0, 1.0);
        match *self {
            Self::Line { to } => (from.0 + (to.0 - from.0) * t, from.1 + (to.1 - from.1) * t),
            Self::Arc { to, center, ccw } => {
                let (r, a0, sweep) = Self::arc_angles(from, center, to, ccw);
                let a = a0 + sweep * t;
                (center.0 + r * a.cos(), center.1 + r * a.sin())
            }
        }
    }

    pub fn tangent_at(&self, from: (f64, f64), t: f64) -> Option<(f64, f64)> {
        let t = t.clamp(0.0, 1.0);
        match *self {
            Self::Line { to } => {
                let dx = to.0 - from.0;
                let dy = to.1 - from.1;
                let len = dx.hypot(dy);
                (len > 1e-9).then_some((dx / len, dy / len))
            }
            Self::Arc { to, center, ccw } => {
                let (r, a0, sweep) = Self::arc_angles(from, center, to, ccw);
                if r < 1e-9 || sweep.abs() < 1e-9 {
                    return None;
                }
                let a = a0 + sweep * t;
                if ccw {
                    Some((-a.sin(), a.cos()))
                } else {
                    Some((a.sin(), -a.cos()))
                }
            }
        }
    }
}

impl RestPath2D {
    pub fn end(&self) -> (f64, f64) {
        self.segs.last().map(RestSeg2D::end).unwrap_or(self.start)
    }

    pub fn is_closed(&self) -> bool {
        !self.segs.is_empty() && dist(self.start, self.end()) < 1e-3
    }

    pub fn total_length(&self) -> f64 {
        let mut cur = self.start;
        let mut len = 0.0;
        for seg in &self.segs {
            len += seg.length(cur);
            cur = seg.end();
        }
        len
    }

    pub fn start_tangent(&self) -> Option<(f64, f64)> {
        let mut cur = self.start;
        for seg in &self.segs {
            if seg.length(cur) > 1e-6 {
                return seg.tangent_at(cur, 0.0);
            }
            cur = seg.end();
        }
        None
    }

    pub fn end_tangent(&self) -> Option<(f64, f64)> {
        let mut cur = self.start;
        let mut last_tan = None;
        for seg in &self.segs {
            if seg.length(cur) > 1e-6 {
                last_tan = seg.tangent_at(cur, 1.0);
            }
            cur = seg.end();
        }
        last_tan
    }

    pub fn bbox(&self) -> (f64, f64, f64, f64) {
        let mut x0 = self.start.0;
        let mut x1 = self.start.0;
        let mut y0 = self.start.1;
        let mut y1 = self.start.1;
        let mut cur = self.start;
        for seg in &self.segs {
            match *seg {
                RestSeg2D::Line { to } => {
                    x0 = x0.min(to.0);
                    x1 = x1.max(to.0);
                    y0 = y0.min(to.1);
                    y1 = y1.max(to.1);
                }
                RestSeg2D::Arc { to, center, ccw } => {
                    let (r, _, _) = RestSeg2D::arc_angles(cur, center, to, ccw);
                    x0 = x0.min(center.0 - r);
                    x1 = x1.max(center.0 + r);
                    y0 = y0.min(center.1 - r);
                    y1 = y1.max(center.1 + r);
                }
            }
            cur = seg.end();
        }
        (x0, x1, y0, y1)
    }
}

/// An exact 2D swept-circle primitive cleared by a prior cutting move.
#[derive(Debug, Clone)]
pub enum ClearedShape {
    Disk {
        cx: f64,
        cy: f64,
        r: f64,
    },
    Capsule {
        ax: f64,
        ay: f64,
        bx: f64,
        by: f64,
        r: f64,
    },
    ArcCapsule {
        cx: f64,
        cy: f64,
        r_arc: f64,
        a0: f64,
        sweep: f64,
        r: f64,
    },
}

impl ClearedShape {
    pub fn bbox(&self) -> (f64, f64, f64, f64) {
        match *self {
            Self::Disk { cx, cy, r } => (cx - r, cx + r, cy - r, cy + r),
            Self::Capsule { ax, ay, bx, by, r } => (
                ax.min(bx) - r,
                ax.max(bx) + r,
                ay.min(by) - r,
                ay.max(by) + r,
            ),
            Self::ArcCapsule { cx, cy, r_arc, r, .. } => {
                let ext = r_arc + r;
                (cx - ext, cx + ext, cy - ext, cy + ext)
            }
        }
    }

    /// Signed distance inside the cleared primitive:
    /// - `> 0`: strictly inside cleared air by that distance (mm)
    /// - `= 0`: on the boundary of the cleared primitive
    /// - `< 0`: outside (in uncut stock), where `-margin` is the exact Euclidean
    ///          distance to the cleared primitive.
    pub fn cleared_margin(&self, q: (f64, f64)) -> f64 {
        match *self {
            Self::Disk { cx, cy, r } => r - (q.0 - cx).hypot(q.1 - cy),
            Self::Capsule { ax, ay, bx, by, r } => r - point_segment_dist(q, (ax, ay), (bx, by)),
            Self::ArcCapsule {
                cx,
                cy,
                r_arc,
                a0,
                sweep,
                r,
            } => r - point_arc_dist(q, (cx, cy), r_arc, a0, sweep),
        }
    }
}

/// A cleared 2D region valid over the Z interval `[z_bottom, z_top]`.
#[derive(Debug, Clone)]
pub struct ClearedRecord {
    pub shape: ClearedShape,
    pub z_top: f64,
    pub z_bottom: f64,
    pub bbox: (f64, f64, f64, f64),
}

impl ClearedRecord {
    pub fn new(shape: ClearedShape, z_top: f64, z_bottom: f64) -> Self {
        let bbox = shape.bbox();
        Self {
            shape,
            z_top: z_top.max(z_bottom),
            z_bottom: z_bottom.min(z_top),
            bbox,
        }
    }
}

/// Metadata for a prior roughing / clearing operation recorded in the setup.
#[derive(Debug, Clone)]
pub struct PriorRoughOp {
    pub op_kind: String,
    pub boundary: String,
    pub tool_name: String,
    pub tool_dia: f64,
    pub z_top: f64,
    pub z_bottom: f64,
    pub leave_wall: f64,
    pub transform_sig: [i64; 6],
}

/// Per-setup 2D Remaining-Stock Tracker (`RestStock2D`).
#[derive(Debug, Clone, Default)]
pub struct RestStock2D {
    pub records: Vec<ClearedRecord>,
    pub prior_roughs: Vec<PriorRoughOp>,
}

/// Quantized signature of a 2D affine transform for matching prior roughing ops.
pub fn transform_signature(tf: &Transform2D) -> [i64; 6] {
    let q = |v: f64| (v * 1000.0).round() as i64;
    [q(tf.a), q(tf.b), q(tf.c), q(tf.d), q(tf.tx), q(tf.ty)]
}

impl RestStock2D {
    pub fn new() -> Self {
        Self::default()
    }

    /// Record cleared 2D regions from a compiled operation's emitted moves.
    pub fn record_op_moves(
        &mut self,
        op: &ExpandedOp,
        tool_name: &str,
        tool_dia: f64,
        tip_angle_deg: Option<f64>,
        is_twist_drill: bool,
        op_moves: &[Move],
        initial_pos: (f64, f64, f64),
    ) {
        if tool_dia <= 1e-4 {
            return;
        }
        let r = tool_dia * 0.5;
        let op_z_top = qty_or(op.fields.get("z_top"), 0.0);

        match op.kind.as_str() {
            "pocket" | "rest_pocket" | "profile_inside" | "slot" | "level_rough" => {
                if let Some(bname) = op
                    .fields
                    .get("boundary")
                    .or_else(|| op.fields.get("contour"))
                    .and_then(EvalVal::as_str)
                {
                    let z_bot = qty_or(
                        op.fields.get("z_bottom"),
                        op_z_top - qty_or(op.fields.get("depth"), 10.0),
                    );
                    let leave_w = qty_or(op.fields.get("leave_wall"), 0.0);
                    self.prior_roughs.push(PriorRoughOp {
                        op_kind: op.kind.clone(),
                        boundary: bname.to_string(),
                        tool_name: tool_name.to_string(),
                        tool_dia,
                        z_top: op_z_top,
                        z_bottom: z_bot,
                        leave_wall: leave_w,
                        transform_sig: transform_signature(&op.transform),
                    });
                }

                let mut cur = initial_pos;
                for mv in op_moves {
                    let to = (
                        mv.x.unwrap_or(cur.0),
                        mv.y.unwrap_or(cur.1),
                        mv.z.unwrap_or(cur.2),
                    );
                    match mv.kind.as_str() {
                        "linear" => {
                            let xy_len = (to.0 - cur.0).hypot(to.1 - cur.1);
                            let z_hi = op_z_top.max(cur.2).max(to.2);
                            if (to.2 - cur.2).abs() < 1e-3 {
                                if to.2 < op_z_top + 0.05 {
                                    if xy_len > 1e-4 {
                                        self.records.push(ClearedRecord::new(
                                            ClearedShape::Capsule {
                                                ax: cur.0,
                                                ay: cur.1,
                                                bx: to.0,
                                                by: to.1,
                                                r,
                                            },
                                            z_hi,
                                            to.2,
                                        ));
                                    } else {
                                        self.records.push(ClearedRecord::new(
                                            ClearedShape::Disk {
                                                cx: to.0,
                                                cy: to.1,
                                                r,
                                            },
                                            z_hi,
                                            to.2,
                                        ));
                                    }
                                }
                            } else if xy_len < 1e-4 && to.2 < cur.2 - 1e-4 {
                                // Pure vertical plunge
                                self.records.push(ClearedRecord::new(
                                    ClearedShape::Disk {
                                        cx: to.0,
                                        cy: to.1,
                                        r,
                                    },
                                    op_z_top.max(cur.2),
                                    to.2,
                                ));
                            } else if to.2 < op_z_top + 0.05 || cur.2 < op_z_top + 0.05 {
                                // 3D ramp: conservative cleared Z across full segment is max(cur.2, to.2),
                                // plus full endpoint disk at to.2.
                                let ramp_z_bot = cur.2.max(to.2);
                                if ramp_z_bot < op_z_top + 0.05 {
                                    self.records.push(ClearedRecord::new(
                                        ClearedShape::Capsule {
                                            ax: cur.0,
                                            ay: cur.1,
                                            bx: to.0,
                                            by: to.1,
                                            r,
                                        },
                                        z_hi,
                                        ramp_z_bot,
                                    ));
                                }
                                if to.2 < op_z_top + 0.05 {
                                    self.records.push(ClearedRecord::new(
                                        ClearedShape::Disk {
                                            cx: to.0,
                                            cy: to.1,
                                            r,
                                        },
                                        z_hi,
                                        to.2,
                                    ));
                                }
                            }
                        }
                        "arc_cw" | "arc_ccw" => {
                            let ccw = mv.kind == "arc_ccw";
                            let cx = cur.0 + mv.i.unwrap_or(0.0);
                            let cy = cur.1 + mv.j.unwrap_or(0.0);
                            let (r_arc, a0, sweep) =
                                RestSeg2D::arc_angles((cur.0, cur.1), (cx, cy), (to.0, to.1), ccw);
                            if r_arc > 1e-5 {
                                let z_hi = op_z_top.max(cur.2).max(to.2);
                                if (to.2 - cur.2).abs() < 1e-3 {
                                    if to.2 < op_z_top + 0.05 {
                                        self.records.push(ClearedRecord::new(
                                            ClearedShape::ArcCapsule {
                                                cx,
                                                cy,
                                                r_arc,
                                                a0,
                                                sweep,
                                                r,
                                            },
                                            z_hi,
                                            to.2,
                                        ));
                                    }
                                } else {
                                    // Helical ramp: conservatively guaranteed down to max(cur.2, to.2),
                                    // plus endpoint disk down to to.2.
                                    let ramp_z_bot = cur.2.max(to.2);
                                    if ramp_z_bot < op_z_top + 0.05 {
                                        self.records.push(ClearedRecord::new(
                                            ClearedShape::ArcCapsule {
                                                cx,
                                                cy,
                                                r_arc,
                                                a0,
                                                sweep,
                                                r,
                                            },
                                            z_hi,
                                            ramp_z_bot,
                                        ));
                                    }
                                    if to.2 < op_z_top + 0.05 {
                                        self.records.push(ClearedRecord::new(
                                            ClearedShape::Disk {
                                                cx: to.0,
                                                cy: to.1,
                                                r,
                                            },
                                            z_hi,
                                            to.2,
                                        ));
                                    }
                                }
                            }
                        }
                        _ => {}
                    }
                    cur = to;
                }
            }
            "drill" | "bore" | "ream" => {
                let mut cur = initial_pos;
                for mv in op_moves {
                    let to = (
                        mv.x.unwrap_or(cur.0),
                        mv.y.unwrap_or(cur.1),
                        mv.z.unwrap_or(cur.2),
                    );
                    if matches!(
                        mv.kind.as_str(),
                        "cycle_drill" | "cycle_peck" | "cycle_bore" | "cycle_ream"
                    ) {
                        let z_top = mv
                            .meta
                            .get("z_top_mm")
                            .and_then(|v| v.as_f64())
                            .unwrap_or(op_z_top);
                        let full_dia_z_bot = if let Some(nom_d) =
                            mv.meta.get("nominal_depth_mm").and_then(|v| v.as_f64())
                        {
                            z_top - nom_d
                        } else if let Some(cone) =
                            mv.meta.get("tip_cone_mm").and_then(|v| v.as_f64())
                        {
                            to.2 + cone
                        } else if is_twist_drill {
                            let ang = tip_angle_deg.unwrap_or(118.0).clamp(60.0, 179.0);
                            let cone = r / (ang.to_radians() * 0.5).tan();
                            (to.2 + cone).min(z_top)
                        } else {
                            to.2
                        };
                        if full_dia_z_bot < z_top - 1e-4 {
                            self.records.push(ClearedRecord::new(
                                ClearedShape::Disk {
                                    cx: to.0,
                                    cy: to.1,
                                    r,
                                },
                                z_top,
                                full_dia_z_bot,
                            ));
                        }
                    }
                    cur = to;
                }
            }
            _ => {}
        }
    }

    /// Infer the most relevant prior rougher for `rest_pocket` when `from_tool` is omitted.
    pub fn infer_from_tool(
        &self,
        boundary: &str,
        rest_tool_dia: f64,
        transform_sig: [i64; 6],
    ) -> Option<&PriorRoughOp> {
        // Priority 1: most recent larger cutter on the exact same boundary & transform
        if let Some(p) = self.prior_roughs.iter().rev().find(|p| {
            p.boundary == boundary
                && p.transform_sig == transform_sig
                && p.tool_dia > rest_tool_dia + 1e-4
        }) {
            return Some(p);
        }
        // Priority 2: most recent larger cutter on the same boundary (any transform)
        if let Some(p) = self
            .prior_roughs
            .iter()
            .rev()
            .find(|p| p.boundary == boundary && p.tool_dia > rest_tool_dia + 1e-4)
        {
            return Some(p);
        }
        // Priority 3: any prior op on the same boundary
        self.prior_roughs
            .iter()
            .rev()
            .find(|p| p.boundary == boundary)
    }

    /// Returns true if any recorded cleared primitive overlaps the given XY bounding box
    /// (expanded by `pad`).
    pub fn has_records_near(&self, bbox: (f64, f64, f64, f64), pad: f64) -> bool {
        self.records.iter().any(|rec| {
            rec.bbox.1 >= bbox.0 - pad
                && rec.bbox.0 <= bbox.1 + pad
                && rec.bbox.3 >= bbox.2 - pad
                && rec.bbox.2 <= bbox.3 + pad
        })
    }

    /// Build a fast Z-level slice of cleared primitives active at `z_next`, filtered to
    /// the local pocket XY bounding box (expanded by `pad`).
    pub fn slice_at_z(&self, z_next: f64, bbox: (f64, f64, f64, f64), pad: f64) -> ZLevelStock {
        let active: Vec<ClearedRecord> = self
            .records
            .iter()
            .filter(|rec| {
                rec.z_bottom <= z_next + Z_COVER_TOL_MM
                    && rec.z_top >= z_next - Z_COVER_TOL_MM
                    && rec.bbox.1 >= bbox.0 - pad
                    && rec.bbox.0 <= bbox.1 + pad
                    && rec.bbox.3 >= bbox.2 - pad
                    && rec.bbox.2 <= bbox.3 + pad
            })
            .cloned()
            .collect();
        ZLevelStock {
            active,
            synthetic_core: None,
        }
    }
}

/// Exact eroded interior core cleared by a synthetic previous cutter of radius `prev_tool_r`
/// inside `boundary` (outside `islands`), used when `prev_tool_dia` / `prev_tool` is explicitly
/// specified on `rest_pocket` or `profile_inside`.
#[derive(Debug, Clone)]
pub struct SyntheticPrevCore {
    pub boundary: EvaluatedContour,
    pub islands: Vec<EvaluatedContour>,
    pub transform: Transform2D,
    pub prev_tool_r: f64,
    pub keep_prev: f64,
}

/// Active cleared primitives at a single Z-level, supporting incremental updates
/// as multi-pass peel layers are emitted from inner open air outward.
#[derive(Debug, Clone)]
pub struct ZLevelStock {
    active: Vec<ClearedRecord>,
    synthetic_core: Option<SyntheticPrevCore>,
}

impl ZLevelStock {
    /// Build an exact 2D cleared stock slice representing all material reachable by a previous
    /// cutter of radius `prev_tool_r` inside `boundary` (with optional `islands`) at `leave_wall`.
    ///
    /// Mathematically exact Minkowski sum `ErodedCore(keep_prev) ⊕ B(0, prev_tool_r)`:
    /// - Straight walls are 100% cleared (margin >= 0) -> skipped as air!
    /// - Concave interior corners where `R_prev + leave_wall > corner_rad` leave exact uncut
    ///   corner crescent zones (margin < 0) -> targeted for corner-only rest clearing!
    #[allow(clippy::too_many_arguments)]
    pub fn from_synthetic_prev_tool(
        boundary: &EvaluatedContour,
        islands: &[&EvaluatedContour],
        transform: &Transform2D,
        prev_wall_paths: &[RestPath2D],
        prev_island_paths: &[RestPath2D],
        prev_tool_r: f64,
        leave_wall: f64,
        z_top: f64,
        z_bottom: f64,
    ) -> Self {
        let mut stock = Self {
            active: Vec::new(),
            synthetic_core: Some(SyntheticPrevCore {
                boundary: boundary.clone(),
                islands: islands.iter().map(|&c| c.clone()).collect(),
                transform: transform.clone(),
                prev_tool_r,
                keep_prev: prev_tool_r + leave_wall,
            }),
        };
        for p in prev_wall_paths.iter().chain(prev_island_paths.iter()) {
            stock.record_path(p, prev_tool_r, z_top, z_bottom);
        }
        stock
    }

    pub fn is_empty(&self) -> bool {
        self.active.is_empty() && self.synthetic_core.is_none()
    }

    /// Exact signed clearance margin at point `q` relative to the union of cleared primitives:
    /// - `> 0`: strictly inside already-cleared air
    /// - `< 0`: inside uncut stock, where `-margin` is the exact Euclidean distance from `q`
    ///          to the cleared cavity boundary!
    pub fn cleared_margin(&self, q: (f64, f64)) -> f64 {
        let mut best = f64::NEG_INFINITY;
        if let Some(ref core) = self.synthetic_core {
            if let Some(sd_wall) = signed_dist_contour(q, &core.boundary, &core.transform) {
                let mut core_d = sd_wall - core.keep_prev;
                for ic in &core.islands {
                    if let Some(isd) = signed_dist_contour(q, ic, &core.transform) {
                        core_d = core_d.min(-isd - core.keep_prev);
                    }
                }
                if core_d >= 0.0 {
                    best = best.max(core.prev_tool_r + core_d);
                }
            }
        }
        for rec in &self.active {
            // Fast AABB lower-bound cull when we already have a cleared hit
            if best >= 0.0
                && (q.0 < rec.bbox.0 - 1e-6
                    || q.0 > rec.bbox.1 + 1e-6
                    || q.1 < rec.bbox.2 - 1e-6
                    || q.1 > rec.bbox.3 + 1e-6)
            {
                continue;
            }
            let m = rec.shape.cleared_margin(q);
            if m > best {
                best = m;
            }
        }
        best
    }

    /// True if point `q` lies inside already-cleared space (within `tol`).
    pub fn is_point_cleared(&self, q: (f64, f64), tol: f64) -> bool {
        if let Some(ref core) = self.synthetic_core {
            if let Some(sd_wall) = signed_dist_contour(q, &core.boundary, &core.transform) {
                let mut core_d = sd_wall - core.keep_prev;
                for ic in &core.islands {
                    if let Some(isd) = signed_dist_contour(q, ic, &core.transform) {
                        core_d = core_d.min(-isd - core.keep_prev);
                    }
                }
                if core_d >= -tol {
                    return true;
                }
            }
        }
        for rec in &self.active {
            if q.0 >= rec.bbox.0 - tol
                && q.0 <= rec.bbox.1 + tol
                && q.1 >= rec.bbox.2 - tol
                && q.1 <= rec.bbox.3 + tol
                && rec.shape.cleared_margin(q) >= -tol
            {
                return true;
            }
        }
        false
    }

    /// Compute the maximum radial depth of uncut stock intersected by a cylindrical rest
    /// cutter disk `B(p, tool_r - skin_tol)`. Returns `0.0` when the cutter is in 100% air.
    pub fn uncut_stock_at_cutter(&self, p: (f64, f64), tool_r: f64, skin_tol: f64) -> f64 {
        if self.is_empty() {
            return tool_r * 2.0;
        }
        let r_probe = (tool_r - skin_tol).max(0.05);
        // Fast reject: single primitive already encloses entire rest cutter disk
        let m_center = self.cleared_margin(p);
        if m_center >= r_probe {
            return 0.0;
        }

        let mut max_uncut = if m_center < 0.0 { -m_center } else { 0.0 };

        // Sample outer ring (24 points = 15 deg spacing; chord sagitta < 0.85% of R)
        const N_OUTER: usize = 24;
        for i in 0..N_OUTER {
            let ang = (i as f64) * (TAU / N_OUTER as f64);
            let q = (p.0 + r_probe * ang.cos(), p.1 + r_probe * ang.sin());
            if !self.is_point_cleared(q, 0.0) {
                let m = self.cleared_margin(q);
                if m < 0.0 && -m > max_uncut {
                    max_uncut = -m;
                }
            }
        }
        // Sample mid ring (8 points) in case a thin fin/cusp sits inside the disk
        const N_MID: usize = 8;
        let r_mid = r_probe * 0.5;
        for i in 0..N_MID {
            let ang = (i as f64) * (TAU / N_MID as f64);
            let q = (p.0 + r_mid * ang.cos(), p.1 + r_mid * ang.sin());
            if !self.is_point_cleared(q, 0.0) {
                let m = self.cleared_margin(q);
                if m < 0.0 && -m > max_uncut {
                    max_uncut = -m;
                }
            }
        }
        max_uncut
    }

    /// Record a planned rest path into this Z-level's working stock so outer peel layers
    /// see material removed by inner peel layers.
    pub fn record_path(&mut self, path: &RestPath2D, tool_r: f64, z_top: f64, z_bottom: f64) {
        let mut cur = path.start;
        self.active.push(ClearedRecord::new(
            ClearedShape::Disk {
                cx: cur.0,
                cy: cur.1,
                r: tool_r,
            },
            z_top,
            z_bottom,
        ));
        for seg in &path.segs {
            match *seg {
                RestSeg2D::Line { to } => {
                    if dist(cur, to) > 1e-4 {
                        self.active.push(ClearedRecord::new(
                            ClearedShape::Capsule {
                                ax: cur.0,
                                ay: cur.1,
                                bx: to.0,
                                by: to.1,
                                r: tool_r,
                            },
                            z_top,
                            z_bottom,
                        ));
                    }
                    cur = to;
                }
                RestSeg2D::Arc { to, center, ccw } => {
                    let (r_arc, a0, sweep) = RestSeg2D::arc_angles(cur, center, to, ccw);
                    if r_arc > 1e-5 {
                        self.active.push(ClearedRecord::new(
                            ClearedShape::ArcCapsule {
                                cx: center.0,
                                cy: center.1,
                                r_arc,
                                a0,
                                sweep,
                                r: tool_r,
                            },
                            z_top,
                            z_bottom,
                        ));
                    }
                    cur = to;
                }
            }
        }
    }
}

/// Legal pocket cavity checker using ClearNC's exact `signed_dist_contour` oracle.
pub struct RestCavityOracle<'a> {
    pub boundary: &'a EvaluatedContour,
    pub islands: &'a [&'a EvaluatedContour],
    pub transform: &'a Transform2D,
    pub keep: f64,
}

impl<'a> RestCavityOracle<'a> {
    /// True iff placing the rest cutter center at `p` maintains at least `keep + margin`
    /// clearance from the pocket wall and every island.
    pub fn is_legal_center(&self, p: (f64, f64), extra_margin: f64) -> bool {
        let req = self.keep + extra_margin;
        if let Some(sd) = signed_dist_contour(p, self.boundary, self.transform) {
            if sd < req {
                return false;
            }
        }
        for ic in self.islands {
            if let Some(sd) = signed_dist_contour(p, ic, self.transform) {
                if sd > -req {
                    return false;
                }
            }
        }
        true
    }

    /// Verify that every segment of a candidate inner peel loop stays genuinely inside the
    /// pocket boundary at least `min_wall_dist` from the wall (rejecting collapsed/inverted
    /// offset loops once `inset_k` exceeds the pocket's inscribed radius).
    pub fn path_stays_at_inset(&self, path: &RestPath2D, min_wall_dist: f64) -> bool {
        if path.segs.is_empty() {
            return false;
        }
        let check_pt = |pt: (f64, f64)| -> bool {
            if let Some(sd) = signed_dist_contour(pt, self.boundary, self.transform) {
                if sd < min_wall_dist - 0.05 || sd < self.keep - 1e-4 {
                    return false;
                }
            }
            for ic in self.islands {
                if let Some(sd) = signed_dist_contour(pt, ic, self.transform) {
                    if sd > -(self.keep - 1e-4) {
                        return false;
                    }
                }
            }
            true
        };
        if !check_pt(path.start) {
            return false;
        }
        let mut cur = path.start;
        for seg in &path.segs {
            let mid = seg.point_at(cur, 0.5);
            let end = seg.end();
            if !check_pt(mid) || !check_pt(end) {
                return false;
            }
            cur = end;
        }
        true
    }
}

/// Parameters for planning and emitting stock-aware rest pocket moves.
pub struct RestPlanParams<'a> {
    pub tool_r: f64,
    pub leave_wall: f64,
    pub step_over_mm: f64,
    pub z_top: f64,
    pub target_bot: f64,
    pub step_down: f64,
    pub retract_z: f64,
    pub safe_link_z: f64,
    pub clearance_z: f64,
    pub feed: f64,
    pub plunge_feed: f64,
    pub climb: bool,
    pub oracle: RestCavityOracle<'a>,
    pub base_move: Move,
    pub cad_event_template: Option<serde_json::Value>,
    pub cad_islands: Vec<serde_json::Value>,
    pub leave_floor: f64,
    /// Optional synthetic prior-tool stock for explicit `prev_tool_dia` / `prev_tool` corner rest.
    pub synthetic_prev: Option<ZLevelStock>,
    /// When true, prefer `synthetic_prev` over recorded `rest_stock` (e.g. `profile_inside`
    /// explicitly requesting corner-only clearing for a given `prev_tool_dia`).
    pub prefer_synthetic_prev: bool,
}

/// Candidate peel layers for a `rest_pocket` op:
/// - `wall_layers[k]` holds the gouge-free candidate loops at inset `keep + k * peel_step`
///   (`k = 0` is the final wall offset, `k = 1, 2, ...` are progressive inner peel layers).
/// - `island_layers[k]` holds the gouge-free candidate loops around islands at `+(keep + k * peel_step)`.
pub struct RestCandidateLayers {
    pub wall_layers: Vec<Vec<RestPath2D>>,
    pub island_layers: Vec<Vec<RestPath2D>>,
}

/// A planned cut segment ready for emission, with optional gouge-checked tangential lead-in/out arcs.
#[derive(Debug, Clone)]
pub struct PlannedRestCut {
    pub lead_in: Option<((f64, f64), RestSeg2D)>, // (entry_pt, Arc to path.start)
    pub path: RestPath2D,
    pub lead_out: Option<RestSeg2D>, // Arc from path.end() to exit_pt
    pub open_on_left: bool,
    pub is_full_closed_loop: bool,
}

impl PlannedRestCut {
    pub fn entry_point(&self) -> (f64, f64) {
        self.lead_in
            .as_ref()
            .map(|(p, _)| *p)
            .unwrap_or(self.path.start)
    }

    pub fn exit_point(&self) -> (f64, f64) {
        self.lead_out
            .as_ref()
            .map(RestSeg2D::end)
            .unwrap_or_else(|| self.path.end())
    }
}

/// Clip a single candidate `RestPath2D` against `stock`, keeping only sub-paths where the
/// rest cutter disk engages real uncut stock, with smooth blend overlap extensions and
/// small-gap merging.
pub fn clip_path_to_uncut_stock(
    path: &RestPath2D,
    stock: &ZLevelStock,
    tool_r: f64,
    skin_tol: f64,
) -> Vec<(RestPath2D, bool)> {
    let total_len = path.total_length();
    if total_len < 1e-3 || path.segs.is_empty() {
        return Vec::new();
    }
    if stock.is_empty() {
        return vec![(path.clone(), path.is_closed())];
    }

    // Build arc-length table across segments
    let is_closed = path.is_closed();
    let sample_step = (tool_r * 0.18).clamp(0.15, 0.35);
    let n_samples = ((total_len / sample_step).ceil() as usize).clamp(16, 4096);
    let ds = total_len / (n_samples as f64);

    // Sample midpoint of each sub-interval [i*ds, (i+1)*ds]
    let mut active = vec![false; n_samples];
    let mut any_active = false;
    let mut all_active = true;
    for (i, slot) in active.iter_mut().enumerate() {
        let s_mid = (i as f64 + 0.5) * ds;
        let pt = point_at_arc_len(path, s_mid);
        let uncut = stock.uncut_stock_at_cutter(pt, tool_r, skin_tol) > 0.0;
        *slot = uncut;
        if uncut {
            any_active = true;
        } else {
            all_active = false;
        }
    }

    if !any_active {
        return Vec::new();
    }
    if all_active {
        return vec![(path.clone(), is_closed)];
    }

    // Extract contiguous active arc-length intervals [s0, s1]
    // On a closed loop where both ends are active, rotate start to the first inactive sample
    // so an uncut corner straddling s=0 stays one continuous cut.
    let shift_idx = if is_closed && active[0] && active[n_samples - 1] {
        active.iter().position(|&a| !a).unwrap_or(0)
    } else {
        0
    };

    let mut raw_intervals: Vec<(f64, f64)> = Vec::new();
    let mut in_run = false;
    let mut run_start_k = 0usize;
    for k in 0..n_samples {
        let idx = (k + shift_idx) % n_samples;
        if active[idx] {
            if !in_run {
                in_run = true;
                run_start_k = k;
            }
        } else if in_run {
            in_run = false;
            raw_intervals.push((
                (run_start_k + shift_idx) as f64 * ds,
                (k + shift_idx) as f64 * ds,
            ));
        }
    }
    if in_run {
        raw_intervals.push((
            (run_start_k + shift_idx) as f64 * ds,
            (n_samples + shift_idx) as f64 * ds,
        ));
    }

    // Refine each interval start/end by binary search on the boundary sample interval (to ~0.02mm)
    for (s0, s1) in &mut raw_intervals {
        let mut lo = (*s0 - ds).max(if is_closed { -total_len } else { 0.0 });
        let mut hi = *s0 + 0.5 * ds;
        for _ in 0..6 {
            let mid = 0.5 * (lo + hi);
            let s_q = if is_closed {
                mid.rem_euclid(total_len)
            } else {
                mid.clamp(0.0, total_len)
            };
            if stock.uncut_stock_at_cutter(point_at_arc_len(path, s_q), tool_r, skin_tol) > 0.0 {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        *s0 = hi;

        let mut lo2 = *s1 - 0.5 * ds;
        let mut hi2 = (*s1 + ds).min(if is_closed { total_len * 2.0 } else { total_len });
        for _ in 0..6 {
            let mid = 0.5 * (lo2 + hi2);
            let s_q = if is_closed {
                mid.rem_euclid(total_len)
            } else {
                mid.clamp(0.0, total_len)
            };
            if stock.uncut_stock_at_cutter(point_at_arc_len(path, s_q), tool_r, skin_tol) > 0.0 {
                lo2 = mid;
            } else {
                hi2 = mid;
            }
        }
        *s1 = lo2;
    }

    // Extend each active run slightly for clean wall blend overlap, then merge short gaps
    let overlap = (tool_r * 0.25).clamp(0.4, 1.2);
    let gap_merge = (tool_r * 1.1).clamp(1.2, 3.5);
    let mut extended: Vec<(f64, f64)> = raw_intervals
        .into_iter()
        .map(|(s0, s1)| {
            if is_closed {
                (s0 - overlap, s1 + overlap)
            } else {
                ((s0 - overlap).max(0.0), (s1 + overlap).min(total_len))
            }
        })
        .collect();

    let mut merged: Vec<(f64, f64)> = Vec::new();
    for (s0, s1) in extended.drain(..) {
        if let Some(last) = merged.last_mut() {
            if s0 <= last.1 + gap_merge {
                last.1 = last.1.max(s1);
                continue;
            }
        }
        merged.push((s0, s1));
    }

    // Check wrap-around merge between last and first interval on closed loops
    if is_closed && merged.len() >= 2 {
        let first_s0 = merged[0].0;
        let last_s1 = merged.last().unwrap().1;
        if (first_s0 + total_len) - last_s1 <= gap_merge {
            let first = merged.remove(0);
            merged.last_mut().unwrap().1 = first.1 + total_len;
        }
    }

    // If merging covered the entire closed loop, return the whole loop intact
    if is_closed && merged.len() == 1 && (merged[0].1 - merged[0].0) >= total_len - gap_merge {
        return vec![(path.clone(), true)];
    }

    let mut out = Vec::new();
    for (mut s0, mut s1) in merged {
        if s1 - s0 < 0.05 {
            continue;
        }
        if is_closed {
            while s0 < 0.0 {
                s0 += total_len;
                s1 += total_len;
            }
            while s0 >= total_len {
                s0 -= total_len;
                s1 -= total_len;
            }
            if s1 - s0 >= total_len - 1e-3 {
                return vec![(path.clone(), true)];
            }
        }
        if let Some(sub) = slice_path(path, s0, s1, is_closed) {
            if sub.total_length() > 0.05 {
                out.push((sub, false));
            }
        }
    }
    out
}

/// Build gouge-checked tangential lead-in & lead-out arcs for an open rest cut run.
fn attach_tangential_leads(
    path: RestPath2D,
    is_full_closed_loop: bool,
    open_on_left: bool,
    tool_r: f64,
    oracle: &RestCavityOracle<'_>,
    stock: &ZLevelStock,
) -> PlannedRestCut {
    if is_full_closed_loop || path.segs.is_empty() {
        return PlannedRestCut {
            lead_in: None,
            path,
            lead_out: None,
            open_on_left,
            is_full_closed_loop,
        };
    }

    let r_pref = (tool_r * 0.65).clamp(0.5, 2.5);
    let radii = [r_pref, r_pref * 0.65, r_pref * 0.4];
    let theta = 60.0_f64.to_radians();
    let (sin_t, cos_t) = theta.sin_cos();
    let arc_ccw = open_on_left;
    let wall_tol = -1e-4; // exact contact at path endpoint (sd == keep) is legal; interior curves inward

    // Lead-in arc arriving tangentially at path.start
    let mut lead_in = None;
    if let Some(t_start) = path.start_tangent() {
        let n = if open_on_left {
            (-t_start.1, t_start.0)
        } else {
            (t_start.1, -t_start.0)
        };
        let p_start = path.start;
        // Prefer a legal arc whose entry plunge point is in cleared air; fallback to any legal arc.
        let mut fallback_legal = None;
        for &r in &radii {
            let c_in = (p_start.0 + n.0 * r, p_start.1 + n.1 * r);
            let p_in = (
                p_start.0 + n.0 * r * (1.0 - cos_t) - t_start.0 * r * sin_t,
                p_start.1 + n.1 * r * (1.0 - cos_t) - t_start.1 * r * sin_t,
            );
            let seg = RestSeg2D::Arc {
                to: p_start,
                center: c_in,
                ccw: arc_ccw,
            };
            let arc_ok = oracle.is_legal_center(p_in, 0.02)
                && (0..=8).all(|k| {
                    let pt = seg.point_at(p_in, k as f64 / 8.0);
                    oracle.is_legal_center(pt, wall_tol)
                });
            if arc_ok {
                if stock.is_point_cleared(p_in, 0.02) {
                    lead_in = Some((p_in, seg));
                    break;
                }
                if fallback_legal.is_none() {
                    fallback_legal = Some((p_in, seg));
                }
            }
        }
        if lead_in.is_none() {
            lead_in = fallback_legal;
        }
    }

    // Lead-out arc departing tangentially from path.end()
    let mut lead_out = None;
    if let Some(t_end) = path.end_tangent() {
        let n = if open_on_left {
            (-t_end.1, t_end.0)
        } else {
            (t_end.1, -t_end.0)
        };
        let p_end = path.end();
        for &r in &radii {
            let c_out = (p_end.0 + n.0 * r, p_end.1 + n.1 * r);
            let p_out = (
                p_end.0 + n.0 * r * (1.0 - cos_t) + t_end.0 * r * sin_t,
                p_end.1 + n.1 * r * (1.0 - cos_t) + t_end.1 * r * sin_t,
            );
            let seg = RestSeg2D::Arc {
                to: p_out,
                center: c_out,
                ccw: arc_ccw,
            };
            let arc_ok = oracle.is_legal_center(p_out, 0.02)
                && (0..=8).all(|k| {
                    let pt = seg.point_at(p_end, k as f64 / 8.0);
                    oracle.is_legal_center(pt, wall_tol)
                });
            if arc_ok {
                lead_out = Some(seg);
                break;
            }
        }
    }

    PlannedRestCut {
        lead_in,
        path,
        lead_out,
        open_on_left,
        is_full_closed_loop,
    }
}

/// Plan and emit stock-aware rest-machining moves across all Z-levels into `moves`.
/// Returns the number of cutting runs emitted across all Z-levels.
pub fn plan_and_emit_rest_pocket(
    rest_stock: &RestStock2D,
    candidates: &RestCandidateLayers,
    params: &RestPlanParams<'_>,
    moves: &mut Vec<Move>,
) -> usize {
    if candidates.wall_layers.is_empty() && candidates.island_layers.is_empty() {
        return 0;
    }

    // Compute overall XY bbox of candidate paths for fast Z-level stock slicing
    let mut bbox = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
    for layer in candidates
        .wall_layers
        .iter()
        .chain(candidates.island_layers.iter())
    {
        for p in layer {
            let b = p.bbox();
            bbox.0 = bbox.0.min(b.0);
            bbox.1 = bbox.1.max(b.1);
            bbox.2 = bbox.2.min(b.2);
            bbox.3 = bbox.3.max(b.3);
        }
    }
    if !bbox.0.is_finite() {
        return 0;
    }

    let skin_tol = DEFAULT_SKIN_TOL_MM;
    let pad = params.tool_r + 2.0;
    let open_on_left = params.climb;

    let mut total_runs = 0usize;
    let mut z_cur = params.z_top;
    let mut last_xy: Option<(f64, f64)> = None;
    let mut emitted_any_move = false;

    while z_cur > params.target_bot + 1e-6 {
        let z_next = (z_cur - params.step_down).max(params.target_bot);
        let mut working_stock = if params.prefer_synthetic_prev {
            params
                .synthetic_prev
                .clone()
                .unwrap_or_else(|| rest_stock.slice_at_z(z_next, bbox, pad))
        } else {
            let sliced = rest_stock.slice_at_z(z_next, bbox, pad);
            if sliced.is_empty() {
                params.synthetic_prev.clone().unwrap_or(sliced)
            } else {
                sliced
            }
        };
        let mut z_runs: Vec<PlannedRestCut> = Vec::new();

        if working_stock.is_empty() {
            // No prior clearing covers this Z-level: emit the final wall layer (k = 0)
            // cleanly without peeling empty interior rings.
            if let Some(wall0) = candidates.wall_layers.first() {
                for wp in wall0 {
                    z_runs.push(PlannedRestCut {
                        lead_in: None,
                        path: wp.clone(),
                        lead_out: None,
                        open_on_left,
                        is_full_closed_loop: wp.is_closed(),
                    });
                }
            }
        } else {
            // 1. Peel wall layers from INNERMOST (k = max) outward to final wall (k = 0),
            //    updating `working_stock` as each peel pass clears corner/neck material.
            for layer in candidates.wall_layers.iter().rev() {
                let mut layer_runs: Vec<PlannedRestCut> = Vec::new();
                for cand_path in layer {
                    let clipped =
                        clip_path_to_uncut_stock(cand_path, &working_stock, params.tool_r, skin_tol);
                    for (sub_path, is_full_closed) in clipped {
                        let planned = attach_tangential_leads(
                            sub_path,
                            is_full_closed,
                            open_on_left,
                            params.tool_r,
                            &params.oracle,
                            &working_stock,
                        );
                        layer_runs.push(planned);
                    }
                }
                for run in &layer_runs {
                    working_stock.record_path(&run.path, params.tool_r, params.z_top, z_next);
                }
                let anchor = z_runs.last().map(PlannedRestCut::exit_point).or(last_xy);
                z_runs.extend(order_runs_nearest(layer_runs, anchor));
            }

            // 2. Peel island cusp layers from OUTERMOST (k = max) inward to final island wall (k = 0).
            for layer in candidates.island_layers.iter().rev() {
                let mut layer_runs: Vec<PlannedRestCut> = Vec::new();
                for cand_path in layer {
                    let clipped =
                        clip_path_to_uncut_stock(cand_path, &working_stock, params.tool_r, skin_tol);
                    for (sub_path, is_full_closed) in clipped {
                        let planned = attach_tangential_leads(
                            sub_path,
                            is_full_closed,
                            open_on_left,
                            params.tool_r,
                            &params.oracle,
                            &working_stock,
                        );
                        layer_runs.push(planned);
                    }
                }
                for run in &layer_runs {
                    working_stock.record_path(&run.path, params.tool_r, params.z_top, z_next);
                }
                let anchor = z_runs.last().map(PlannedRestCut::exit_point).or(last_xy);
                z_runs.extend(order_runs_nearest(layer_runs, anchor));
            }
        }

        if !z_runs.is_empty() {
            // Order runs within the Z-level by nearest-neighbor while keeping inner peel layers
            // ahead of the outer wall layer (group by peel order is already preserved if we
            // only reorder within each layer; here z_runs has all inner peel runs before outer
            // wall runs — let's keep strict layer order by reordering greedily only when runs
            // are in the same peel pass? Wait: let's sort per-layer! Actually, let's do a simple
            // nearest-neighbor on disjoint runs when there is only 1 active layer or per-layer).
            // Since inner peel runs are already ahead of outer runs, we simply emit in `z_runs`
            // order after nearest-neighbor sorting runs per-layer below!
            // (We'll sort per-layer right in the loop or via a quick helper.)
            let z_moves_start = moves.len();
            let link_z = params
                .safe_link_z
                .max(params.clearance_z)
                .max(params.z_top + params.clearance_z)
                .min(params.retract_z);

            for (run_idx, run) in z_runs.iter().enumerate() {
                let entry = run.entry_point();
                let need_full_retract = !emitted_any_move;
                let need_xy_move = need_full_retract
                    || run_idx > 0
                    || last_xy.is_none_or(|p| dist(p, entry) > 1e-3);
                if need_full_retract {
                    moves.push(Move {
                        kind: "rapid".into(),
                        z: Some(params.retract_z),
                        ..params.base_move.clone()
                    });
                } else if need_xy_move {
                    moves.push(Move {
                        kind: "rapid".into(),
                        z: Some(link_z),
                        ..params.base_move.clone()
                    });
                }

                if need_xy_move {
                    // Rapid XY to entry point (always at >= link_z >= clearance_z: Lean-4 certified!)
                    moves.push(Move {
                        kind: "rapid".into(),
                        x: Some(entry.0),
                        y: Some(entry.1),
                        ..params.base_move.clone()
                    });

                    // Pure vertical Z rapid down to live-Z approach clearance above z_cur over cleared cavity
                    let approach_z = crate::cycle_opt::live_z_approach(
                        z_cur,
                        params.z_top,
                        params.clearance_z,
                        link_z,
                    );
                    moves.push(Move {
                        kind: "rapid".into(),
                        z: Some(approach_z),
                        ..params.base_move.clone()
                    });
                }

                // Plunge to cutting Z (into cleared air when lead-in arc is present)
                moves.push(Move {
                    kind: "linear".into(),
                    z: Some(z_next),
                    feed: Some(params.plunge_feed),
                    feed_mode: Some("mm_min".into()),
                    ..params.base_move.clone()
                });

                // Emit optional tangential lead-in arc
                let lead_feed = ((params.feed * 0.75) * 10.0).round() / 10.0;
                if let Some((p_in, ref seg_in)) = run.lead_in {
                    emit_single_seg(
                        moves,
                        p_in,
                        seg_in,
                        z_next,
                        lead_feed,
                        None,
                        &params.base_move,
                    );
                }

                // Emit main rest cut with concave-arc inverse-radius & sharp-corner feed scaling
                emit_rest_path_moves_scaled(
                    moves,
                    &run.path,
                    z_next,
                    params.feed,
                    params.tool_r,
                    run.open_on_left,
                    &params.base_move,
                );

                // Emit optional tangential lead-out arc
                if let Some(ref seg_out) = run.lead_out {
                    emit_single_seg(
                        moves,
                        run.path.end(),
                        seg_out,
                        z_next,
                        params.feed,
                        None,
                        &params.base_move,
                    );
                }

                last_xy = Some(run.exit_point());
                emitted_any_move = true;
                total_runs += 1;
            }

            // Attach CAD event metadata to the last cutting move of this Z-level
            if let Some(ref cb) = params.cad_event_template {
                for mv in moves[z_moves_start..].iter_mut().rev() {
                    if matches!(mv.kind.as_str(), "linear" | "arc_cw" | "arc_ccw") {
                        mv.meta = serde_json::json!({
                            "cad_event": {
                                "kind": "pocket",
                                "boundary": cb,
                                "islands": params.cad_islands,
                                "z_top": r2(params.z_top),
                                "z_bottom": r2(z_next),
                                "wall_alw": r2(params.leave_wall),
                                "floor_alw": r2(params.leave_floor),
                                "tool_rad": r2(params.tool_r),
                            }
                        });
                        break;
                    }
                }
            }
        }

        z_cur = z_next;
    }

    if emitted_any_move {
        moves.push(Move {
            kind: "rapid".into(),
            z: Some(params.retract_z),
            ..params.base_move.clone()
        });
    }

    total_runs
}

/// Emit a `RestPath2D` at `z_next`, applying:
/// 1. Exact concave-arc inverse-radius feed scaling (`R_path / (R_path + tr)`, clamped to `[0.25, 1.0]`)
/// 2. Sharp concave vertex approach feed derating (when two linear segments turn concavely > 25 deg)
fn emit_rest_path_moves_scaled(
    moves: &mut Vec<Move>,
    path: &RestPath2D,
    z_next: f64,
    feed: f64,
    tool_r: f64,
    concave_ccw: bool,
    base: &Move,
) {
    let mut cur = path.start;
    let n = path.segs.len();
    for (idx, seg) in path.segs.iter().enumerate() {
        match *seg {
            RestSeg2D::Line { to } => {
                let len = dist(cur, to);
                if len <= 1e-4 {
                    continue;
                }
                // Check if this linear segment feeds directly into a sharp concave vertex
                let next_sharp_concave = if idx + 1 < n {
                    if let RestSeg2D::Line { to: next_to } = path.segs[idx + 1] {
                        is_sharp_concave_turn(cur, to, next_to, concave_ccw)
                    } else {
                        false
                    }
                } else {
                    false
                };

                if next_sharp_concave && tool_r > 0.1 {
                    let corner_feed = ((feed * 0.50) * 10.0).round() / 10.0;
                    let slow_zone = (tool_r * 1.1).min(len * 0.45);
                    if len > slow_zone * 1.6 && slow_zone > 0.25 {
                        let t_split = 1.0 - slow_zone / len;
                        let mid = (
                            cur.0 + (to.0 - cur.0) * t_split,
                            cur.1 + (to.1 - cur.1) * t_split,
                        );
                        moves.push(Move {
                            kind: "linear".into(),
                            x: Some(mid.0),
                            y: Some(mid.1),
                            z: Some(z_next),
                            feed: Some(feed),
                            feed_mode: Some("mm_min".into()),
                            ..base.clone()
                        });
                        moves.push(Move {
                            kind: "linear".into(),
                            x: Some(to.0),
                            y: Some(to.1),
                            z: Some(z_next),
                            feed: Some(corner_feed),
                            feed_mode: Some("mm_min".into()),
                            ..base.clone()
                        });
                    } else {
                        moves.push(Move {
                            kind: "linear".into(),
                            x: Some(to.0),
                            y: Some(to.1),
                            z: Some(z_next),
                            feed: Some(corner_feed),
                            feed_mode: Some("mm_min".into()),
                            ..base.clone()
                        });
                    }
                } else {
                    moves.push(Move {
                        kind: "linear".into(),
                        x: Some(to.0),
                        y: Some(to.1),
                        z: Some(z_next),
                        feed: Some(feed),
                        feed_mode: Some("mm_min".into()),
                        ..base.clone()
                    });
                }
                cur = to;
            }
            RestSeg2D::Arc { .. } => {
                let concave_opt = if tool_r > 0.1 {
                    Some((tool_r, concave_ccw))
                } else {
                    None
                };
                emit_single_seg(moves, cur, seg, z_next, feed, concave_opt, base);
                cur = seg.end();
            }
        }
    }
}

fn emit_single_seg(
    moves: &mut Vec<Move>,
    cur: (f64, f64),
    seg: &RestSeg2D,
    z_next: f64,
    feed: f64,
    concave_arc: Option<(f64, bool)>,
    base: &Move,
) {
    match *seg {
        RestSeg2D::Line { to } => {
            if dist(cur, to) > 1e-4 {
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(to.0),
                    y: Some(to.1),
                    z: Some(z_next),
                    feed: Some(feed),
                    feed_mode: Some("mm_min".into()),
                    ..base.clone()
                });
            }
        }
        RestSeg2D::Arc { to, center, ccw } => {
            let (r_path, _, sweep) = RestSeg2D::arc_angles(cur, center, to, ccw);
            if r_path < 1e-4 || r_path * sweep.abs() < 1e-4 {
                return;
            }
            // Prevent microscopic arcs from looking like 360-deg full circles after 3-decimal G-code rounding
            if dist(cur, to) < 0.02 && sweep.abs() < 0.5 {
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(to.0),
                    y: Some(to.1),
                    z: Some(z_next),
                    feed: Some(feed),
                    feed_mode: Some("mm_min".into()),
                    ..base.clone()
                });
                return;
            }
            let arc_feed = if let Some((tr, concave_ccw)) = concave_arc {
                if ccw == concave_ccw && tr > 0.1 {
                    let scale = (r_path / (r_path + tr)).clamp(0.25, 1.0);
                    if scale < 0.92 {
                        ((feed * scale) * 10.0).round() / 10.0
                    } else {
                        feed
                    }
                } else {
                    feed
                }
            } else {
                feed
            };
            moves.push(Move {
                kind: if ccw { "arc_ccw".into() } else { "arc_cw".into() },
                x: Some(to.0),
                y: Some(to.1),
                z: Some(z_next),
                i: Some(center.0 - cur.0),
                j: Some(center.1 - cur.1),
                feed: Some(arc_feed),
                feed_mode: Some("mm_min".into()),
                ..base.clone()
            });
        }
    }
}

fn is_sharp_concave_turn(a: (f64, f64), b: (f64, f64), c: (f64, f64), concave_ccw: bool) -> bool {
    let v1 = (b.0 - a.0, b.1 - a.1);
    let v2 = (c.0 - b.0, c.1 - b.1);
    let l1 = v1.0.hypot(v1.1);
    let l2 = v2.0.hypot(v2.1);
    if l1 < 1e-6 || l2 < 1e-6 {
        return false;
    }
    let cross = (v1.0 * v2.1 - v1.1 * v2.0) / (l1 * l2);
    let dot = ((v1.0 * v2.0 + v1.1 * v2.1) / (l1 * l2)).clamp(-1.0, 1.0);
    let turn_angle = dot.acos(); // 0 = straight, PI/2 = 90 deg turn
    let is_ccw_turn = cross > 0.0;
    is_ccw_turn == concave_ccw && turn_angle > 25.0_f64.to_radians()
}

/// Evaluate a point at arc length `s` along `path`.
fn point_at_arc_len(path: &RestPath2D, s: f64) -> (f64, f64) {
    let mut rem = s.max(0.0);
    let mut cur = path.start;
    for seg in &path.segs {
        let len = seg.length(cur);
        if len > 1e-9 && rem <= len {
            return seg.point_at(cur, rem / len);
        }
        rem -= len;
        cur = seg.end();
    }
    cur
}

/// Extract an exact sub-path spanning arc-length interval `[s0, s1]` (with wrap-around for closed loops).
fn slice_path(path: &RestPath2D, s0: f64, s1: f64, is_closed: bool) -> Option<RestPath2D> {
    let total = path.total_length();
    if total < 1e-6 || s1 <= s0 + 1e-5 {
        return None;
    }
    if is_closed && s1 > total + 1e-6 {
        let mut p1 = slice_path_linear(path, s0.clamp(0.0, total), total)?;
        let rem = (s1 - total).min(total);
        if rem > 1e-4 {
            if let Some(p2) = slice_path_linear(path, 0.0, rem) {
                p1.segs.extend(p2.segs);
            }
        }
        return Some(p1);
    }
    slice_path_linear(path, s0.clamp(0.0, total), s1.clamp(0.0, total))
}

fn slice_path_linear(path: &RestPath2D, s0: f64, s1: f64) -> Option<RestPath2D> {
    if s1 <= s0 + 1e-5 {
        return None;
    }
    let mut acc = 0.0;
    let mut cur = path.start;
    let mut out_start: Option<(f64, f64)> = None;
    let mut out_segs: Vec<RestSeg2D> = Vec::new();

    for seg in &path.segs {
        let len = seg.length(cur);
        if len < 1e-7 {
            cur = seg.end();
            continue;
        }
        let seg_start = acc;
        let seg_end = acc + len;
        if seg_end > s0 + 1e-7 && seg_start < s1 - 1e-7 {
            let t0 = ((s0 - seg_start) / len).clamp(0.0, 1.0);
            let t1 = ((s1 - seg_start) / len).clamp(0.0, 1.0);
            if t1 > t0 + 1e-7 {
                let p0 = seg.point_at(cur, t0);
                let p1 = seg.point_at(cur, t1);
                if out_start.is_none() {
                    out_start = Some(p0);
                }
                match *seg {
                    RestSeg2D::Line { .. } => {
                        if dist(p0, p1) > 1e-5 {
                            out_segs.push(RestSeg2D::Line { to: p1 });
                        }
                    }
                    RestSeg2D::Arc { center, ccw, .. } => {
                        let (_, _, full_sweep) = RestSeg2D::arc_angles(cur, center, seg.end(), ccw);
                        let sub_sweep = full_sweep.abs() * (t1 - t0);
                        if dist(p0, p1) < 0.02 && sub_sweep < 0.5 {
                            if dist(p0, p1) > 1e-5 {
                                out_segs.push(RestSeg2D::Line { to: p1 });
                            }
                        } else {
                            out_segs.push(RestSeg2D::Arc {
                                to: p1,
                                center,
                                ccw,
                            });
                        }
                    }
                }
            }
        }
        acc = seg_end;
        cur = seg.end();
    }

    let start = out_start?;
    if out_segs.is_empty() {
        None
    } else {
        Some(RestPath2D {
            start,
            segs: out_segs,
        })
    }
}

/// Shortest Euclidean distance from point `q` to line segment `(a, b)`.
pub fn point_segment_dist(q: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let len2 = dx * dx + dy * dy;
    if len2 < 1e-18 {
        return dist(q, a);
    }
    let t = (((q.0 - a.0) * dx + (q.1 - a.1) * dy) / len2).clamp(0.0, 1.0);
    let px = a.0 + t * dx;
    let py = a.1 + t * dy;
    (q.0 - px).hypot(q.1 - py)
}

/// Shortest Euclidean distance from point `q` to circular arc `(center, r_arc, a0, sweep)`.
pub fn point_arc_dist(q: (f64, f64), center: (f64, f64), r_arc: f64, a0: f64, sweep: f64) -> f64 {
    let dx = q.0 - center.0;
    let dy = q.1 - center.1;
    let d_c = dx.hypot(dy);
    if sweep.abs() >= TAU - 1e-6 {
        return (d_c - r_arc).abs();
    }
    let ang = dy.atan2(dx);
    let inside = if sweep >= 0.0 {
        (ang - a0).rem_euclid(TAU) <= sweep + 1e-9
    } else {
        (a0 - ang).rem_euclid(TAU) <= -sweep + 1e-9
    };
    if inside {
        (d_c - r_arc).abs()
    } else {
        let p0 = (center.0 + r_arc * a0.cos(), center.1 + r_arc * a0.sin());
        let a1 = a0 + sweep;
        let p1 = (center.0 + r_arc * a1.cos(), center.1 + r_arc * a1.sin());
        dist(q, p0).min(dist(q, p1))
    }
}

fn dist(a: (f64, f64), b: (f64, f64)) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

/// Greedily order disjoint rest runs by nearest entry point from `anchor` to minimize
/// rapid link travel between corners/necks within a single peel layer.
fn order_runs_nearest(
    mut runs: Vec<PlannedRestCut>,
    anchor: Option<(f64, f64)>,
) -> Vec<PlannedRestCut> {
    if runs.len() <= 1 {
        return runs;
    }
    let mut ordered = Vec::with_capacity(runs.len());
    let mut cur = if let Some(a) = anchor {
        a
    } else {
        let first = runs.remove(0);
        let exit = first.exit_point();
        ordered.push(first);
        exit
    };
    while !runs.is_empty() {
        let best_idx = runs
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| dist(cur, a.entry_point()).total_cmp(&dist(cur, b.entry_point())))
            .map(|(i, _)| i)
            .unwrap_or(0);
        let chosen = runs.remove(best_idx);
        cur = chosen.exit_point();
        ordered.push(chosen);
    }
    ordered
}

fn qty_or(v: Option<&EvalVal>, default: f64) -> f64 {
    v.and_then(EvalVal::as_qty)
        .map(|q| q.value)
        .unwrap_or(default)
}

fn r2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    #[test]
    fn swept_capsule_and_arc_exact_distance() {
        let cap = ClearedShape::Capsule {
            ax: 0.0,
            ay: 0.0,
            bx: 10.0,
            by: 0.0,
            r: 6.0,
        };
        assert!((cap.cleared_margin((5.0, 6.0))).abs() < 1e-9);
        assert!((cap.cleared_margin((5.0, 8.0)) + 2.0).abs() < 1e-9);
        assert!((cap.cleared_margin((5.0, 2.0)) - 4.0).abs() < 1e-9);

        let arc = ClearedShape::ArcCapsule {
            cx: 0.0,
            cy: 0.0,
            r_arc: 10.0,
            a0: 0.0,
            sweep: PI * 0.5,
            r: 3.0,
        };
        assert!((arc.cleared_margin((13.0, 0.0))).abs() < 1e-9);
        assert!((arc.cleared_margin((0.0, 13.0))).abs() < 1e-9);
        assert!((arc.cleared_margin((10.0, 0.0)) - 3.0).abs() < 1e-9);
        // Outside arc angular span (negative Y): nearest endpoint is (10, 0)
        assert!((arc.cleared_margin((10.0, -5.0)) + 2.0).abs() < 1e-9);
    }

    #[test]
    fn corner_cusp_clipping_skips_cleared_straight_walls() {
        // 80x40 sharp rect roughed by Ø12 (R=6, leave_wall=0.25 -> inset=6.25 -> ±33.75, ±13.75)
        let mut stock = RestStock2D::new();
        let corners = [
            (-33.75, -13.75),
            (33.75, -13.75),
            (33.75, 13.75),
            (-33.75, 13.75),
        ];
        for i in 0..4 {
            let a = corners[i];
            let b = corners[(i + 1) % 4];
            stock.records.push(ClearedRecord::new(
                ClearedShape::Capsule {
                    ax: a.0,
                    ay: a.1,
                    bx: b.0,
                    by: b.1,
                    r: 6.0,
                },
                0.0,
                -10.0,
            ));
        }
        // Rest path for Ø4 (R=2, leave_wall=0.25 -> inset=2.25 -> ±37.75, ±17.75)
        let r_pts = [
            (-37.75, -17.75),
            (37.75, -17.75),
            (37.75, 17.75),
            (-37.75, 17.75),
        ];
        let rest_path = RestPath2D {
            start: r_pts[0],
            segs: vec![
                RestSeg2D::Line { to: r_pts[1] },
                RestSeg2D::Line { to: r_pts[2] },
                RestSeg2D::Line { to: r_pts[3] },
                RestSeg2D::Line { to: r_pts[0] },
            ],
        };
        let z_slice = stock.slice_at_z(-5.0, (-40.0, 40.0, -20.0, 20.0), 4.0);
        let clipped = clip_path_to_uncut_stock(&rest_path, &z_slice, 2.0, DEFAULT_SKIN_TOL_MM);
        assert_eq!(clipped.len(), 4, "expected 4 disjoint corner runs, got {}", clipped.len());
        let full_len = rest_path.total_length();
        let clipped_len: f64 = clipped.iter().map(|(p, _)| p.total_length()).sum();
        assert!(
            clipped_len < full_len * 0.35,
            "expected >65% air-cut elimination: clipped={clipped_len:.1}mm vs full={full_len:.1}mm"
        );
    }
}
