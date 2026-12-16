//! Stock-Aware Op 2 Air-Cut Clipping Engine (3-Axis Milling & Lathe Turning).
//!
//! Automatically carries machined geometry from Setup `from_setup` (typically Op 1)
//! into subsequent setups (Op 2+) with zero syntax changes:
//!
//! 1. **3-Axis Milling (`clip_mill3_op2_stock`)**:
//!    - Tracks top facing removal (`removed_top_alw`, `faced_to_z`) and exact 2D
//!      swept-circle cleared cavities (`RestStock2D` records + outer profile sweeps)
//!      across setups, transformed into Op 2's coordinate frame for both 180° Z-flips
//!      and same-side reclamps.
//!    - Clamps Op 2 `face_mill` `from_z` cleanly to the true remaining carried stock
//!      top so pure-air facing passes above the carried billet are never emitted.
//!    - Identifies pure-air Z levels and concentric pocket rings whose entire swept
//!      cutter footprint (conservatively padded by `+0.25mm` radially) lies 100%
//!      inside Op 1's cleared volume, skipping air cuts while strictly never skipping
//!      any pass that touches real uncut metal.
//!
//! 2. **Lathe Turning & Boring (`clip_lathe_op2_stock`)**:
//!    - Tracks Op 1's machined OD silhouette and cleared ID bore profile in a
//!      conservative 1D Z-binned envelope transformed into Op 2's Z frame (flipped
//!      parted blank, same-way rechucked blank, or remaining bar stock).
//!    - On Op 2 `turn_rough`: skips pure-air OD passes (and trims pure-air tails of
//!      front-open passes) strictly outside the carried OD silhouette padded by
//!      `+0.5mm` radial (`+1.0mm` diameter) and `1.0mm` axial safety margins — while
//!      keeping every axial rapid strictly outside raw `stock_dia` so Lean 4
//!      `SafetyGate` invariants always hold.
//!    - On Op 2 `bore_rough`: starts boring from `max(stock.id, carried_bore_dia)`
//!      conservatively padded by `-0.5mm` diameter safety margin and skips pure-air
//!      passes inside already-drilled/bored Op 1 cavities.
//!
//! Single-setup programs (`setup.index == 1` with no `from_setup`) are 100% untouched.

use std::collections::HashMap;
use std::f64::consts::PI;

use crate::expander::{EvalVal, ExpandedProgram, ExpandedSetup};
use crate::motion::{
    is_opposite_axis, is_same_axis, normalize_flip_mode, transform_xy_for_flip, Mat3i, Move,
    ResolvedSetupOrientation,
};
use crate::rest_stock2d::{ClearedRecord, ClearedShape};
use crate::validator::{infer_lathe_flip_length_declared, LatheWorkpieceMode};

/// Conservative radial safety pad (mm) around an Op 2 mill cutter when testing
/// whether a pass is 100% inside Op 1's cleared volume.
pub const MILL_XY_SAFETY_MARGIN_MM: f64 = 0.25;

/// Z coverage tolerance (mm) for comparing Op 2 pocket Z slices against Op 1 cleared Z bounds.
pub const MILL_Z_COVER_TOL_MM: f64 = 0.02;

/// Conservative radial safety pad (mm) added to carried Op 1 OD silhouette
/// (`+0.5mm` radial = `+1.0mm` diametral) so Op 2 `turn_rough` never skips a pass
/// that could touch real metal or exceed programmed DOC.
pub const LATHE_OD_RADIAL_SAFETY_MM: f64 = 0.5;

/// Conservative axial safety pad (mm) on carried Op 1 OD/ID Z boundaries.
pub const LATHE_Z_SAFETY_MM: f64 = 1.0;

/// Conservative diametral safety pad (mm) subtracted from carried Op 1 ID bore
/// so Op 2 `bore_rough` never skips a pass that touches real bore stock.
pub const LATHE_ID_DIA_SAFETY_MM: f64 = 0.5;

const LATHE_BIN_SIZE_MM: f64 = 0.25;

// ============================================================================
// 1. 3-Axis Milling Op 2 Stock Carryover & Clipping
// ============================================================================

/// Machined stock state recorded at the completion of a 3-axis milling setup.
#[derive(Debug, Clone)]
pub struct Mill3SetupStockState {
    pub setup_index: usize,
    pub orientation: String,
    pub rot: Mat3i,
    /// Stock thickness along this setup's local Z axis (mm).
    pub local_stock_z: f64,
    /// Normalized `datum.z_zero` label (lowercase).
    pub z_zero_mode: String,
    /// Total top facing thickness removed by `face_mill` ops in this setup (mm).
    pub removed_top_alw: f64,
    /// Lowest `to_z` faced across the full top surface by `face_mill` (if any).
    pub faced_to_z: Option<f64>,
    /// Exact 2D swept-circle cleared primitives recorded from cutting moves in this setup.
    pub cleared_records: Vec<ClearedRecord>,
}

/// Transformed Op 1 (or `from_setup`) stock carryover in Op 2's local coordinate frame.
#[derive(Debug, Clone)]
pub struct Mill3Op2StockClip {
    pub from_setup: usize,
    /// True remaining top Z of the carried billet in Op 2's Z frame (when unambiguously known).
    pub carried_top_z: Option<f64>,
    /// Op 1 cleared primitives transformed into Op 2's XY and Z coordinates.
    pub cleared_records: Vec<ClearedRecord>,
    /// Optional 3D volumetric IPW snapshot from all prior setups (enables exact 6-sided
    /// air-cut trimming on 90° side-rotated setups `+X/-X/+Y/-Y` as well as `+Z/-Z`).
    pub vol_grid: Option<crate::volumetric_mill3::VolumetricGridQuery>,
}

/// Transform a `ClearedShape` by a canonical flip/rotation mode in XY.
pub fn transform_cleared_shape_xy(shape: &ClearedShape, flip_mode: &str) -> ClearedShape {
    match *shape {
        ClearedShape::Disk { cx, cy, r } => {
            let (nx, ny) = transform_xy_for_flip(cx, cy, flip_mode);
            ClearedShape::Disk { cx: nx, cy: ny, r }
        }
        ClearedShape::Capsule { ax, ay, bx, by, r } => {
            let (nax, nay) = transform_xy_for_flip(ax, ay, flip_mode);
            let (nbx, nby) = transform_xy_for_flip(bx, by, flip_mode);
            ClearedShape::Capsule {
                ax: nax,
                ay: nay,
                bx: nbx,
                by: nby,
                r,
            }
        }
        ClearedShape::ArcCapsule {
            cx,
            cy,
            r_arc,
            a0,
            sweep,
            r,
        } => {
            let (ncx, ncy) = transform_xy_for_flip(cx, cy, flip_mode);
            let norm = normalize_flip_mode(flip_mode).unwrap_or("flip_front_to_back");
            let (na0, nsweep) = match norm {
                // (x, y) -> (x, -y): reflection across X axis
                "flip_front_to_back" => (-a0, -sweep),
                // (x, y) -> (-x, y): reflection across Y axis
                "flip_left_to_right" => (PI - a0, -sweep),
                // (x, y) -> (y, -x): -90 deg proper rotation
                "turn_90_cw" => (a0 - PI * 0.5, sweep),
                // (x, y) -> (-y, x): +90 deg proper rotation
                "turn_90_ccw" => (a0 + PI * 0.5, sweep),
                // (x, y) -> (-x, -y): +180 deg proper rotation
                "turn_180" => (a0 + PI, sweep),
                _ => (a0, sweep),
            };
            ClearedShape::ArcCapsule {
                cx: ncx,
                cy: ncy,
                r_arc,
                a0: na0,
                sweep: nsweep,
                r,
            }
        }
    }
}

/// Extract swept-circle `ClearedRecord`s from emitted linear/arc cutting moves of an
/// outer-profile operation (`profile_outside`) so Op 2 knows the perimeter zone cleared by Op 1.
pub fn record_mill3_outer_profile_moves(
    tool_dia: f64,
    op_z_top: f64,
    op_moves: &[Move],
    initial_pos: (f64, f64, f64),
    out: &mut Vec<ClearedRecord>,
) {
    if tool_dia <= 1e-4 {
        return;
    }
    let r = tool_dia * 0.5;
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
                if (to.2 - cur.2).abs() < 1e-3 && to.2 < op_z_top + 0.05 {
                    if xy_len > 1e-4 {
                        out.push(ClearedRecord::new(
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
                        out.push(ClearedRecord::new(
                            ClearedShape::Disk {
                                cx: to.0,
                                cy: to.1,
                                r,
                            },
                            z_hi,
                            to.2,
                        ));
                    }
                } else if to.2 < op_z_top + 0.05 || cur.2 < op_z_top + 0.05 {
                    let ramp_z_bot = cur.2.max(to.2);
                    if ramp_z_bot < op_z_top + 0.05 && xy_len > 1e-4 {
                        out.push(ClearedRecord::new(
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
                }
            }
            "arc_cw" | "arc_ccw" => {
                let ccw = mv.kind == "arc_ccw";
                let cx = cur.0 + mv.i.unwrap_or(0.0);
                let cy = cur.1 + mv.j.unwrap_or(0.0);
                let (r_arc, a0, sweep) =
                    crate::rest_stock2d::RestSeg2D::arc_angles((cur.0, cur.1), (cx, cy), (to.0, to.1), ccw);
                if r_arc > 1e-5 {
                    let z_hi = op_z_top.max(cur.2).max(to.2);
                    let ramp_z_bot = cur.2.max(to.2);
                    if ramp_z_bot < op_z_top + 0.05 {
                        out.push(ClearedRecord::new(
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
                }
            }
            _ => {}
        }
        cur = to;
    }
}

/// Build the conservative Op 2 milling stock-clip context from prior setup state.
///
/// Returns `None` for Setup 1 (single-setup programs are 100% untouched) or whenever
/// the setup-to-setup Z datum relationship cannot be established unambiguously.
pub fn clip_mill3_op2_stock(
    prev_states: &HashMap<usize, Mill3SetupStockState>,
    setup: &ExpandedSetup,
    resolved_ori: Option<&ResolvedSetupOrientation>,
    cur_stock_z: f64,
) -> Option<Mill3Op2StockClip> {
    let explicit_from = setup
        .workholding
        .get("from_setup")
        .and_then(EvalVal::as_qty)
        .map(|q| q.value.round() as usize);
    if setup.index <= 1 && explicit_from.is_none() {
        return None;
    }
    let from_setup_idx = resolved_ori
        .and_then(|o| o.from_setup)
        .or(explicit_from)
        .or_else(|| if setup.index > 1 { Some(1) } else { None })?;

    let prev = prev_states.get(&from_setup_idx)?;
    let is_z_flip = is_opposite_axis(&prev.orientation, &setup.orientation);
    let is_same_side = is_same_axis(&prev.orientation, &setup.orientation);
    if !is_z_flip && !is_same_side {
        // 90° side-standing setup: 2D heightmap Z-axis does not align with prior Z axis.
        return None;
    }

    let flip_mode = resolved_ori
        .map(|o| o.flip_mode)
        .unwrap_or_else(|| {
            setup
                .workholding
                .get("flip")
                .and_then(EvalVal::as_str)
                .and_then(normalize_flip_mode)
                .unwrap_or(if is_same_side {
                    "none"
                } else {
                    "flip_front_to_back"
                })
        });

    let cur_z_zero = setup
        .datum
        .get("z_zero")
        .or_else(|| setup.datum.get("z0"))
        .and_then(EvalVal::as_str)
        .unwrap_or("")
        .trim()
        .to_ascii_lowercase();

    if is_z_flip {
        let part_h = q_opt(setup.datum.get("part_thickness")).or_else(|| {
            q_opt(setup.workholding.get("parallels_top_z"))
                .filter(|&z| z < 0.0)
                .map(f64::abs)
        })?;
        if part_h <= 0.5 {
            return None;
        }
        let stock_z = if prev.local_stock_z > 0.5 {
            prev.local_stock_z
        } else {
            cur_stock_z
        };
        let remaining_thickness = (stock_z - prev.removed_top_alw).max(0.0);
        // Only infer carried_top_z when Z0 is a finished-part face (not `stock_top`, where Z0 IS raw top).
        let carried_top_z = if cur_z_zero != "stock_top" {
            Some(remaining_thickness - part_h)
        } else {
            None
        };

        let op1_finished_top_z = prev.faced_to_z.unwrap_or(0.0);
        let z_sum = -part_h + op1_finished_top_z;
        let mut cleared_records = Vec::with_capacity(prev.cleared_records.len());
        for rec in &prev.cleared_records {
            let z2_lo = z_sum - rec.z_top;
            let z2_hi = z_sum - rec.z_bottom;
            // Keep records that can overlap Op 2's Z range (anything reaching above -part_h).
            if z2_hi > -part_h - 1.0 {
                let shape2 = transform_cleared_shape_xy(&rec.shape, flip_mode);
                cleared_records.push(ClearedRecord::new(shape2, z2_hi, z2_lo));
            }
        }

        Some(Mill3Op2StockClip {
            from_setup: from_setup_idx,
            carried_top_z,
            cleared_records,
            vol_grid: None,
        })
    } else {
        // Same-side reclamp (+Z -> +Z or -Z -> -Z): only clip when Z datums agree.
        let both_same_datum = prev.z_zero_mode == cur_z_zero
            || (is_finished_face_datum(&prev.z_zero_mode) && is_finished_face_datum(&cur_z_zero));
        if !both_same_datum {
            return None;
        }
        let carried_top_z = prev.faced_to_z;
        let cleared_records = prev
            .cleared_records
            .iter()
            .map(|rec| {
                ClearedRecord::new(
                    transform_cleared_shape_xy(&rec.shape, flip_mode),
                    rec.z_top,
                    rec.z_bottom,
                )
            })
            .collect();
        Some(Mill3Op2StockClip {
            from_setup: from_setup_idx,
            carried_top_z,
            cleared_records,
            vol_grid: None,
        })
    }
}

fn is_finished_face_datum(z_zero: &str) -> bool {
    matches!(
        z_zero,
        "" | "finished_top_face" | "finished_bottom_face" | "top_of_part" | "bottom_of_part"
    )
}

impl Mill3Op2StockClip {
    /// Clamp `face_mill` `from_z` cleanly to the actual remaining carried stock top
    /// so pure-air facing passes above the carried billet are never emitted.
    pub fn clip_face_mill_from_z(&self, from_z: f64, to_z: f64) -> f64 {
        let Some(top_z) = self.carried_top_z else {
            return from_z;
        };
        if from_z > top_z + 0.05 {
            top_z.max(to_z)
        } else {
            from_z
        }
    }

    /// True when the entire Z slice `[z_lo, z_hi]` sits strictly above the carried stock top.
    pub fn is_z_slice_above_stock(&self, z_lo: f64) -> bool {
        self.carried_top_z
            .is_some_and(|top_z| z_lo >= top_z + 0.05)
    }

    /// True if point `pt` is inside at least one Op 1 cleared primitive covering `[z_lo, z_hi]`.
    pub fn is_point_cleared(&self, pt: (f64, f64), z_lo: f64, z_hi: f64) -> bool {
        let (zl, zh) = (z_lo.min(z_hi), z_lo.max(z_hi));
        for rec in &self.cleared_records {
            if rec.z_bottom > zl + MILL_Z_COVER_TOL_MM || rec.z_top < zh - MILL_Z_COVER_TOL_MM {
                continue;
            }
            if pt.0 < rec.bbox.0 - 1e-4
                || pt.0 > rec.bbox.1 + 1e-4
                || pt.1 < rec.bbox.2 - 1e-4
                || pt.1 > rec.bbox.3 + 1e-4
            {
                continue;
            }
            if rec.shape.cleared_margin(pt) >= -1e-4 {
                return true;
            }
        }
        false
    }

    /// Create a 3D-volumetric-only clip wrapper for 90° side-rotated setups (Op 2/3/4)
    /// when 2D heightmap carryover does not align with the prior setup's Z axis.
    pub fn from_vol_grid(
        from_setup: usize,
        vol_grid: crate::volumetric_mill3::VolumetricGridQuery,
    ) -> Self {
        Self {
            from_setup,
            carried_top_z: None,
            cleared_records: Vec::new(),
            vol_grid: Some(vol_grid),
        }
    }

    #[inline]
    fn has_cleared_geom(&self) -> bool {
        !self.cleared_records.is_empty() || self.vol_grid.is_some()
    }

    /// Strictly conservative test: true ONLY when the entire cutter disk of radius
    /// `tool_r + MILL_XY_SAFETY_MARGIN_MM` centered at `center` is 100% inside prior setups'
    /// cleared union across `[z_lo, z_hi]`.
    pub fn is_cutter_disk_cleared(
        &self,
        center: (f64, f64),
        tool_r: f64,
        z_lo: f64,
        z_hi: f64,
    ) -> bool {
        if self.is_z_slice_above_stock(z_lo.min(z_hi)) {
            return true;
        }
        if let Some(ref vg) = self.vol_grid {
            if vg.is_cylinder_empty(center.0, center.1, tool_r + MILL_XY_SAFETY_MARGIN_MM, z_lo, z_hi)
            {
                return true;
            }
        }
        if self.cleared_records.is_empty() {
            return false;
        }
        if !self.is_point_cleared(center, z_lo, z_hi) {
            return false;
        }
        let r_check = tool_r + MILL_XY_SAFETY_MARGIN_MM;
        let r_mid = r_check * 0.5;
        // 4 interior mid-radius samples
        for k in 0..4 {
            let ang = (k as f64) * (PI * 0.5) + PI * 0.25;
            let q = (center.0 + r_mid * ang.cos(), center.1 + r_mid * ang.sin());
            if !self.is_point_cleared(q, z_lo, z_hi) {
                return false;
            }
        }
        // 12 perimeter samples around padded cutter disk
        for k in 0..12 {
            let ang = (k as f64) * (PI / 6.0);
            let q = (
                center.0 + r_check * ang.cos(),
                center.1 + r_check * ang.sin(),
            );
            if !self.is_point_cleared(q, z_lo, z_hi) {
                return false;
            }
        }
        true
    }

    /// Strictly conservative test: true ONLY when every sampled cutter disk along the
    /// entire polyline `pts` (spacing <= 1.0mm) is 100% cleared by Op 1 across `[z_lo, z_hi]`.
    pub fn is_polyline_cleared(
        &self,
        pts: &[(f64, f64)],
        tool_r: f64,
        z_lo: f64,
        z_hi: f64,
    ) -> bool {
        if self.is_z_slice_above_stock(z_lo.min(z_hi)) {
            return true;
        }
        if !self.has_cleared_geom() || pts.is_empty() {
            return false;
        }
        if !self.is_cutter_disk_cleared(pts[0], tool_r, z_lo, z_hi) {
            return false;
        }
        for w in pts.windows(2) {
            let (a, b) = (w[0], w[1]);
            let len = (b.0 - a.0).hypot(b.1 - a.1);
            let n = (len / 1.0).ceil().max(1.0) as usize;
            for i in 1..=n {
                let t = (i as f64) / (n as f64);
                let p = (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t);
                if !self.is_cutter_disk_cleared(p, tool_r, z_lo, z_hi) {
                    return false;
                }
            }
        }
        true
    }

    /// Strictly conservative test for an entire pocket Z level represented by sampled ring polylines.
    pub fn is_pocket_level_cleared(
        &self,
        ring_polylines: &[Vec<(f64, f64)>],
        tool_r: f64,
        z_lo: f64,
        z_hi: f64,
    ) -> bool {
        if self.is_z_slice_above_stock(z_lo.min(z_hi)) {
            return true;
        }
        if !self.has_cleared_geom() || ring_polylines.is_empty() {
            return false;
        }
        ring_polylines
            .iter()
            .all(|poly| self.is_polyline_cleared(poly, tool_r, z_lo, z_hi))
    }

    /// Strictly conservative test for an island pocket Z level (raster segments + wall/island loops).
    pub fn is_raster_and_loops_cleared(
        &self,
        raster_segs: &[((f64, f64), (f64, f64))],
        loop_polys: &[Vec<(f64, f64)>],
        tool_r: f64,
        z_lo: f64,
        z_hi: f64,
    ) -> bool {
        if self.is_z_slice_above_stock(z_lo.min(z_hi)) {
            return true;
        }
        if !self.has_cleared_geom() || (raster_segs.is_empty() && loop_polys.is_empty()) {
            return false;
        }
        for &(a, b) in raster_segs {
            if !self.is_polyline_cleared(&[a, b], tool_r, z_lo, z_hi) {
                return false;
            }
        }
        for poly in loop_polys {
            if !self.is_polyline_cleared(poly, tool_r, z_lo, z_hi) {
                return false;
            }
        }
        true
    }
}

// ============================================================================
// 2. Lathe Op 2 Stock Carryover & Clipping
// ============================================================================

/// Machined 1D Z-binned OD/ID stock envelope recorded at the completion of a lathe setup.
#[derive(Debug, Clone)]
pub struct LatheSetupStockState {
    pub setup_index: usize,
    pub stock_dia: f64,
    pub stock_bore: f64,
    pub front_z: f64,
    pub is_back_datum: bool,
    pub part_off: Option<(f64, f64, f64)>,
    pub carried_part_len: Option<f64>,
    pub drilled_bore_dia: f64,
    pub drilled_bore_depth: f64,
    pub z_min: f64,
    pub z_max: f64,
    pub bin_size: f64,
    /// Conservative upper bound on remaining OD diameter (mm) at each Z bin.
    pub od_dia: Vec<f64>,
    /// Conservative lower bound on cleared ID diameter (mm) at each Z bin.
    pub id_dia: Vec<f64>,
}

/// Carried Op 1 lathe stock envelope transformed into Op 2's Z coordinate frame.
#[derive(Debug, Clone)]
pub struct LatheOp2StockClip {
    pub from_setup: usize,
    pub raw_stock_dia: f64,
    pub stock_bore: f64,
    pub carried_part_len: Option<f64>,
    pub carried_bore_dia: f64,
    pub carried_bore_depth: f64,
    pub z_min: f64,
    pub z_max: f64,
    pub bin_size: f64,
    /// Conservative remaining OD diameter (mm) per Z bin in Op 2's Z frame.
    pub od_dia: Vec<f64>,
    /// Conservative cleared ID diameter (mm) per Z bin in Op 2's Z frame.
    pub id_dia: Vec<f64>,
}

impl LatheSetupStockState {
    /// Build a conservative machined OD/ID envelope from a setup's actually emitted moves.
    #[allow(clippy::too_many_arguments)]
    pub fn from_emitted_moves(
        setup_index: usize,
        stock_dia: f64,
        stock_bore: f64,
        front_z: f64,
        is_back_datum: bool,
        jaw_face_z: Option<f64>,
        part_off: Option<(f64, f64, f64)>,
        carried_part_len: Option<f64>,
        drilled_bore_dia: f64,
        drilled_bore_depth: f64,
        prior_clip: Option<&LatheOp2StockClip>,
        moves: &[Move],
    ) -> Self {
        let mut min_z = jaw_face_z
            .filter(|v| v.is_finite())
            .unwrap_or(-100.0)
            .min(front_z - 50.0);
        let mut max_z = front_z + 5.0;
        if let Some((po_z, bw, _)) = part_off {
            if po_z.is_finite() && bw.is_finite() {
                min_z = min_z.min(po_z - bw - 5.0);
            }
        }
        if let Some(cl) = carried_part_len {
            if cl.is_finite() {
                min_z = min_z.min(front_z - cl - 5.0);
            }
        }
        if let Some(pc) = prior_clip {
            if pc.z_min.is_finite() {
                min_z = min_z.min(pc.z_min);
            }
            if pc.z_max.is_finite() {
                max_z = max_z.max(pc.z_max);
            }
        }
        for mv in moves {
            if matches!(
                mv.kind.as_str(),
                "linear" | "arc_cw" | "arc_ccw" | "cycle_drill" | "cycle_peck"
            ) {
                if let Some(z) = mv.z {
                    if z.is_finite() {
                        min_z = min_z.min(z - 2.0);
                        max_z = max_z.max(z + 2.0);
                    }
                }
            }
        }
        if !min_z.is_finite() {
            min_z = -100.0;
        }
        if !max_z.is_finite() || max_z <= min_z + 1.0 {
            max_z = min_z + 20.0;
        }
        let span = (max_z - min_z).clamp(10.0, 20_000.0);
        let bin_size = if span / LATHE_BIN_SIZE_MM > 4000.0 {
            (span / 4000.0 * 100.0).ceil() / 100.0
        } else {
            LATHE_BIN_SIZE_MM
        };
        let n_bins = ((span / bin_size).ceil() as usize).clamp(16, 4096);

        let mut od_dia = vec![stock_dia; n_bins];
        let mut id_dia = vec![stock_bore; n_bins];
        if let Some(pc) = prior_clip {
            for i in 0..n_bins {
                let zc = min_z + (i as f64 + 0.5) * bin_size;
                od_dia[i] = pc.sample_od_at_z(zc).min(stock_dia);
                id_dia[i] = pc.sample_id_at_z(zc).max(stock_bore);
            }
        }

        // Apply full-diameter drilled/reamed bore depth from front_z downward.
        if drilled_bore_dia > 1e-3 && drilled_bore_depth > 1e-3 {
            let z_lo = if drilled_bore_depth.is_finite() {
                front_z - drilled_bore_depth
            } else {
                min_z
            };
            for i in 0..n_bins {
                let zc = min_z + (i as f64 + 0.5) * bin_size;
                if zc >= z_lo + 0.05 && zc <= front_z + 0.5 {
                    id_dia[i] = id_dia[i].max(drilled_bore_dia);
                }
            }
        }

        // Scan emitted OD/ID turning & boring cutting moves to update conservative envelopes.
        let mut cur_d = stock_dia + 20.0;
        let mut cur_z = max_z;
        for mv in moves {
            let nd = mv.dia.unwrap_or(cur_d);
            let nz = mv.z.unwrap_or(cur_z);
            let is_cut = matches!(mv.kind.as_str(), "linear" | "arc_cw" | "arc_ccw");
            if is_cut && (nz - cur_z).abs() > 1e-4 {
                let z_lo = cur_z.min(nz);
                let z_hi = cur_z.max(nz);
                let i_start = (((z_lo - min_z) / bin_size).floor() as isize)
                    .clamp(0, (n_bins - 1) as isize) as usize;
                let i_end = (((z_hi - min_z) / bin_size).ceil() as isize)
                    .clamp(0, (n_bins - 1) as isize) as usize;
                let is_arc = mv.kind != "linear";

                if matches!(mv.op_kind.as_str(), "turn_rough" | "turn_finish") {
                    for i in i_start..=i_end {
                        let zc = min_z + (i as f64 + 0.5) * bin_size;
                        if zc >= z_lo + 0.02 && zc <= z_hi - 0.02 {
                            let d_at = if is_arc {
                                // Strictly conservative on arcs/fillets: never underestimate OD.
                                cur_d.max(nd)
                            } else {
                                let t = ((zc - cur_z) / (nz - cur_z)).clamp(0.0, 1.0);
                                cur_d + t * (nd - cur_d)
                            };
                            if d_at > 0.05 {
                                od_dia[i] = od_dia[i].min(d_at);
                            }
                        }
                    }
                } else if matches!(mv.op_kind.as_str(), "bore_rough" | "bore_finish") {
                    // Only count forward boring cuts (-Z) or longitudinal passes, never radial retracts.
                    for i in i_start..=i_end {
                        let zc = min_z + (i as f64 + 0.5) * bin_size;
                        if zc >= z_lo + 0.02 && zc <= z_hi - 0.02 {
                            let d_at = if is_arc {
                                // Strictly conservative on ID arcs: never overestimate cleared bore.
                                cur_d.min(nd)
                            } else {
                                let t = ((zc - cur_z) / (nz - cur_z)).clamp(0.0, 1.0);
                                cur_d + t * (nd - cur_d)
                            };
                            if d_at > 0.05 {
                                id_dia[i] = id_dia[i].max(d_at);
                            }
                        }
                    }
                }
            }
            cur_d = nd;
            cur_z = nz;
        }

        Self {
            setup_index,
            stock_dia,
            stock_bore,
            front_z,
            is_back_datum,
            part_off,
            carried_part_len,
            drilled_bore_dia,
            drilled_bore_depth,
            z_min: min_z,
            z_max: max_z,
            bin_size,
            od_dia,
            id_dia,
        }
    }

    fn sample_at_z(&self, z: f64) -> Option<(f64, f64)> {
        if z < self.z_min - 1e-6 || z > self.z_max + 1e-6 || self.od_dia.is_empty() {
            return None;
        }
        let idx = (((z - self.z_min) / self.bin_size).floor() as isize)
            .clamp(0, (self.od_dia.len() - 1) as isize) as usize;
        Some((self.od_dia[idx], self.id_dia[idx]))
    }
}

/// Build the conservative Op 2 lathe stock-clip context from `from_setup`'s recorded state.
///
/// Returns `None` for Setup 1 (single-setup programs are 100% untouched), for
/// `workpiece: stock` setups, or when flip length cannot be established reliably.
#[allow(clippy::too_many_arguments)]
pub(crate) fn clip_lathe_op2_stock(
    prev_states: &HashMap<usize, LatheSetupStockState>,
    prog: &ExpandedProgram,
    prev_setup: Option<&ExpandedSetup>,
    cur_setup: &ExpandedSetup,
    from_setup_idx: Option<usize>,
    wp_mode: LatheWorkpieceMode,
    flipped: bool,
    cur_is_back_datum: bool,
    cur_front_z: f64,
    stock_dia: f64,
    stock_bore: f64,
    setup_face_alw: f64,
) -> Option<LatheOp2StockClip> {
    if cur_setup.index <= 1 || wp_mode == LatheWorkpieceMode::Stock {
        return None;
    }
    let from_idx = from_setup_idx?;
    let prev = prev_states.get(&from_idx)?;

    match wp_mode {
        LatheWorkpieceMode::Stock => None,
        LatheWorkpieceMode::RemainingStock => {
            // Remaining bar/tube stub behind the parting blade: OD is untouched raw stock;
            // only a deep drill extending past the parting kerf carries over as a larger ID bore,
            // while any tubular `stock_bore` continues through the entire remaining stub.
            let (at_z, blade_w, prev_fz) = prev.part_off?;
            let consumed_z = (prev_fz - at_z).abs() + blade_w;
            let rest_depth = prev.drilled_bore_depth - consumed_z;
            let (cb_dia, cb_depth) = if rest_depth > 0.05 && prev.drilled_bore_dia > 1e-3 {
                (prev.drilled_bore_dia.max(stock_bore), rest_depth)
            } else {
                (stock_bore, if stock_bore > 0.0 { f64::INFINITY } else { 0.0 })
            };
            // Never let non-finite `rest_depth` (e.g., `f64::INFINITY` from tubular through-bore)
            // enter `z_min` / `n_bins` allocation math!
            let finite_rest_depth = if rest_depth.is_finite() {
                rest_depth.max(0.0)
            } else {
                0.0
            };
            let mut span_back = finite_rest_depth.clamp(50.0, 2000.0);
            if let Some(so) = q_opt(prog.stock.get("stick_out"))
                .or_else(|| q_opt(prog.stock.get("length")))
                .or_else(|| q_opt(prog.stock.get("len")))
            {
                if so.is_finite() && so > 0.0 {
                    span_back = span_back.max(so.min(2000.0));
                }
            }
            if let Some(jfz) = q_opt(cur_setup.workholding.get("jaw_face_z")) {
                if jfz.is_finite() {
                    span_back = span_back.max((cur_front_z - jfz).abs().min(2000.0));
                }
            }
            for st in &cur_setup.steps {
                for op in &st.ops {
                    if let Some(pname) = op.fields.get("profile").and_then(EvalVal::as_str) {
                        if let Some(prof) = prog.profiles.get(pname) {
                            for seg in &prof.segments {
                                if seg.z_mm.is_finite() {
                                    span_back = span_back.max((cur_front_z - seg.z_mm).abs().min(2000.0));
                                }
                            }
                        }
                    }
                    for key in ["depth", "at_z", "z", "to_z", "from_z"] {
                        if let Some(v) = q_opt(op.fields.get(key)) {
                            if v.is_finite() {
                                let d = if key == "depth" {
                                    v.abs()
                                } else {
                                    (cur_front_z - v).abs()
                                };
                                span_back = span_back.max(d.min(2000.0));
                            }
                        }
                    }
                }
            }
            let safe_front_z = if cur_front_z.is_finite() { cur_front_z } else { 0.0 };
            let z_min = (safe_front_z - span_back - 5.0).min(-60.0);
            let z_max = safe_front_z + 5.0;
            let span = (z_max - z_min).clamp(10.0, 20_000.0);
            let bin_size = if span / LATHE_BIN_SIZE_MM > 4000.0 {
                (span / 4000.0 * 100.0).ceil() / 100.0
            } else {
                LATHE_BIN_SIZE_MM
            };
            let n_bins = ((span / bin_size).ceil() as usize).clamp(16, 4096);
            let mut id_dia = vec![stock_bore.max(0.0); n_bins];
            if cb_dia > 1e-3 && cb_depth > 0.05 {
                let z_lo = if cb_depth.is_finite() {
                    safe_front_z - cb_depth + 0.05
                } else {
                    z_min - 1.0
                };
                for (i, slot) in id_dia.iter_mut().enumerate() {
                    let zc = z_min + (i as f64 + 0.5) * bin_size;
                    if zc >= z_lo && zc <= safe_front_z + 0.5 {
                        *slot = slot.max(cb_dia);
                    }
                }
            }
            Some(LatheOp2StockClip {
                from_setup: from_idx,
                raw_stock_dia: stock_dia,
                stock_bore: stock_bore.max(0.0),
                carried_part_len: None,
                carried_bore_dia: cb_dia,
                carried_bore_depth: cb_depth,
                z_min,
                z_max,
                bin_size,
                od_dia: vec![stock_dia; n_bins],
                id_dia,
            })
        }
        LatheWorkpieceMode::Parted => {
            if flipped {
                let flip_len = prev_setup
                    .and_then(|ps| infer_lathe_flip_length_declared(prog, ps, cur_setup))
                    .or_else(|| {
                        prev.part_off
                            .map(|(pz, _, fz)| ((fz - pz).abs() - setup_face_alw).max(0.5))
                    })
                    .or_else(|| {
                        prev.carried_part_len
                            .map(|pl| (pl - setup_face_alw).max(0.5))
                    })?;

                let raw_part_len = prev
                    .part_off
                    .map(|(pz, _, fz)| (fz - pz).abs())
                    .unwrap_or(flip_len + setup_face_alw);

                let z_min = if cur_is_back_datum {
                    -5.0
                } else {
                    (-flip_len - 5.0).min(-10.0)
                };
                let z_max = if cur_is_back_datum {
                    (flip_len + setup_face_alw + 5.0).max(cur_front_z + 5.0)
                } else {
                    cur_front_z + setup_face_alw + 5.0
                };
                let span = (z_max - z_min).clamp(10.0, 20_000.0);
                let bin_size = if span / LATHE_BIN_SIZE_MM > 4000.0 {
                    (span / 4000.0 * 100.0).ceil() / 100.0
                } else {
                    LATHE_BIN_SIZE_MM
                };
                let n_bins = ((span / bin_size).ceil() as usize).clamp(16, 4096);
                let mut od_dia = vec![stock_dia; n_bins];
                let mut id_dia = vec![stock_bore; n_bins];

                for i in 0..n_bins {
                    let z_cur = z_min + (i as f64 + 0.5) * bin_size;
                    let z_prev = if cur_is_back_datum && !prev.is_back_datum {
                        -z_cur
                    } else {
                        -flip_len - z_cur
                    };
                    if let Some((p_od, p_id)) = prev.sample_at_z(z_prev) {
                        od_dia[i] = p_od.min(stock_dia);
                        id_dia[i] = p_id.max(stock_bore);
                    }
                }

                // Through-bore check for carried_bore_dia/depth (matching compiler_lathe.rs + non-part-off blanks)
                let (cb_dia, cb_depth) = if prev.drilled_bore_dia > 1e-3
                    && prev.drilled_bore_depth >= raw_part_len - 0.05
                {
                    (prev.drilled_bore_dia.max(stock_bore), flip_len)
                } else if stock_bore > 1e-3 {
                    (stock_bore, f64::INFINITY)
                } else {
                    (0.0, 0.0)
                };

                Some(LatheOp2StockClip {
                    from_setup: from_idx,
                    raw_stock_dia: stock_dia,
                    stock_bore,
                    carried_part_len: Some(flip_len),
                    carried_bore_dia: cb_dia,
                    carried_bore_depth: cb_depth,
                    z_min,
                    z_max,
                    bin_size,
                    od_dia,
                    id_dia,
                })
            } else {
                // Re-chucked same orientation without flipping: only map when datum mode matches.
                if cur_is_back_datum != prev.is_back_datum {
                    return None;
                }
                let cb_dia = prev.drilled_bore_dia.max(stock_bore);
                let cb_depth = if stock_bore > 1e-3 {
                    f64::INFINITY
                } else {
                    prev.drilled_bore_depth
                };
                Some(LatheOp2StockClip {
                    from_setup: from_idx,
                    raw_stock_dia: stock_dia,
                    stock_bore,
                    carried_part_len: prev
                        .part_off
                        .map(|(pz, _, fz)| (fz - pz).abs())
                        .or(prev.carried_part_len),
                    carried_bore_dia: cb_dia,
                    carried_bore_depth: cb_depth,
                    z_min: prev.z_min,
                    z_max: prev.z_max,
                    bin_size: prev.bin_size,
                    od_dia: prev.od_dia.clone(),
                    id_dia: prev.id_dia.clone(),
                })
            }
        }
    }
}

impl LatheOp2StockClip {
    pub fn sample_od_at_z(&self, z: f64) -> f64 {
        if z < self.z_min - 1e-6 || z > self.z_max + 1e-6 || self.od_dia.is_empty() {
            return self.raw_stock_dia;
        }
        let idx = (((z - self.z_min) / self.bin_size).floor() as isize)
            .clamp(0, (self.od_dia.len() - 1) as isize) as usize;
        self.od_dia[idx]
    }

    pub fn sample_id_at_z(&self, z: f64) -> f64 {
        if z < self.z_min - 1e-6 || z > self.z_max + 1e-6 || self.id_dia.is_empty() {
            return self.stock_bore;
        }
        let idx = (((z - self.z_min) / self.bin_size).floor() as isize)
            .clamp(0, (self.id_dia.len() - 1) as isize) as usize;
        self.id_dia[idx]
    }

    /// Conservative maximum carried OD diameter across `[z_left - Z_SAFETY, z_right + Z_SAFETY]`.
    pub fn max_carried_od_over(&self, z_left: f64, z_right: f64) -> f64 {
        let lo = z_left.min(z_right) - LATHE_Z_SAFETY_MM;
        let hi = z_left.max(z_right) + LATHE_Z_SAFETY_MM;
        if self.od_dia.is_empty() || lo < self.z_min - 1e-6 || hi > self.z_max + 1e-6 {
            return self.raw_stock_dia;
        }
        let i0 = (((lo - self.z_min) / self.bin_size).floor() as isize)
            .clamp(0, (self.od_dia.len() - 1) as isize) as usize;
        let i1 = (((hi - self.z_min) / self.bin_size).ceil() as isize)
            .clamp(0, (self.od_dia.len() - 1) as isize) as usize;
        let mut max_d = 0.0f64;
        for i in i0..=i1 {
            max_d = max_d.max(self.od_dia[i]);
        }
        max_d
    }

    /// Conservative minimum carried ID diameter across `[z_left - 0.5, z_right]`.
    /// Returns `stock_bore` (or `0.0`) if any point in the range is uncut solid metal.
    pub fn min_carried_id_over(&self, z_left: f64, z_right: f64) -> f64 {
        let lo = z_left.min(z_right) - 0.5;
        let hi = z_left.max(z_right);
        if self.id_dia.is_empty() || lo < self.z_min - 1e-6 || hi > self.z_max + 1e-6 {
            return self.stock_bore;
        }
        let i0 = (((lo - self.z_min) / self.bin_size).floor() as isize)
            .clamp(0, (self.id_dia.len() - 1) as isize) as usize;
        let i1 = (((hi - self.z_min) / self.bin_size).ceil() as isize)
            .clamp(0, (self.id_dia.len() - 1) as isize) as usize;
        let mut min_d = f64::INFINITY;
        for i in i0..=i1 {
            min_d = min_d.min(self.id_dia[i]);
        }
        if min_d.is_finite() {
            min_d.max(self.stock_bore)
        } else {
            self.stock_bore
        }
    }

    /// Clip an Op 2 `turn_rough` interval `(z_right, z_left)` at candidate pass diameter `next_d`.
    ///
    /// - Returns `None` if the ENTIRE interval lies strictly outside the carried OD silhouette
    ///   (padded conservatively by `+2 * LATHE_OD_RADIAL_SAFETY_MM` = `+1.0mm` diameter).
    /// - For `is_front_open` intervals, also trims pure-air back tails where Op 1 already turned
    ///   that Z section smaller than `next_d - 2 * LATHE_OD_RADIAL_SAFETY_MM` (with `LATHE_Z_SAFETY_MM`
    ///   overlap into the cleared zone).
    /// - Never alters `safe_od` or rapid clearance planes, preserving Lean 4 `SafetyGate` invariants.
    pub fn clip_od_rough_interval(
        &self,
        next_d: f64,
        z_right: f64,
        z_left: f64,
        is_front_open: bool,
    ) -> Option<(f64, f64)> {
        let dia_pad = 2.0 * LATHE_OD_RADIAL_SAFETY_MM;
        let max_od = self.max_carried_od_over(z_left, z_right);
        if max_od + dia_pad < next_d {
            return None;
        }
        if !is_front_open || self.od_dia.is_empty() {
            return Some((z_right, z_left));
        }

        // For front-open passes, find the leftmost Z bin in [z_left, z_right] that still has
        // carried OD + dia_pad >= next_d, and trim pure-air back tail beyond that by Z_SAFETY_MM.
        let i0 = (((z_left - self.z_min) / self.bin_size).floor() as isize)
            .clamp(0, (self.od_dia.len() - 1) as isize) as usize;
        let i1 = (((z_right - self.z_min) / self.bin_size).ceil() as isize)
            .clamp(0, (self.od_dia.len() - 1) as isize) as usize;
        let mut leftmost_uncut_z: Option<f64> = None;
        for i in i0..=i1 {
            if self.od_dia[i] + dia_pad >= next_d {
                leftmost_uncut_z = Some(self.z_min + (i as f64) * self.bin_size);
                break;
            }
        }
        let Some(z_uncut) = leftmost_uncut_z else {
            return None;
        };
        let trimmed_z_left = (z_uncut - LATHE_Z_SAFETY_MM).max(z_left);
        if z_right > trimmed_z_left + 0.05 {
            Some((z_right, trimmed_z_left))
        } else {
            None
        }
    }

    /// Compute the conservative starting diameter for Op 2 `bore_rough`:
    /// starts from `max(stock.id, carried_bore_dia) - 0.5mm` (or `op2_drilled_dia` if larger)
    /// when a carried through-bore exists across `[z_bore_min, front_z]`.
    pub fn effective_bore_start_dia(
        &self,
        prof_min_d: f64,
        max_d: f64,
        op2_drilled_dia: f64,
        z_bore_min: f64,
        front_z: f64,
    ) -> f64 {
        let carried_id = self
            .min_carried_id_over(z_bore_min, front_z)
            .max(self.stock_bore);
        if carried_id > 1e-3 {
            let safe_carried = (carried_id - LATHE_ID_DIA_SAFETY_MM).max(0.0);
            safe_carried.max(op2_drilled_dia).min(max_d)
        } else if op2_drilled_dia > 1e-3 {
            prof_min_d.min(op2_drilled_dia)
        } else {
            prof_min_d
        }
    }

    /// True if a specific Op 2 `bore_rough` pass at `next_d` reaching `z_end` lies 100% inside
    /// an already-cleared Op 1 bore (conservatively padded by `-LATHE_ID_DIA_SAFETY_MM`).
    pub fn should_skip_bore_pass(&self, next_d: f64, z_end: f64, front_z: f64) -> bool {
        let carried_id = self
            .min_carried_id_over(z_end, front_z)
            .max(self.stock_bore);
        carried_id > 1e-3 && next_d <= carried_id - LATHE_ID_DIA_SAFETY_MM
    }
}

fn q_opt(v: Option<&EvalVal>) -> Option<f64> {
    v.and_then(EvalVal::as_qty).map(|q| q.value)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion::CANONICAL_FLIP_MODES;

    #[test]
    fn arc_capsule_transform_matches_xy_flip_for_all_2d_modes() {
        let shape = ClearedShape::ArcCapsule {
            cx: 12.0,
            cy: -7.0,
            r_arc: 15.0,
            a0: 0.4,
            sweep: 1.2,
            r: 4.0,
        };
        let modes = [
            "none",
            "flip_front_to_back",
            "flip_left_to_right",
            "turn_90_cw",
            "turn_90_ccw",
            "turn_180",
        ];
        for &mode in &modes {
            let tf = transform_cleared_shape_xy(&shape, mode);
            for k in 0..=8 {
                let t = (k as f64) / 8.0;
                let a = 0.4 + 1.2 * t;
                let p_orig = (12.0 + 15.0 * a.cos(), -7.0 + 15.0 * a.sin());
                let p_flip = transform_xy_for_flip(p_orig.0, p_orig.1, mode);
                let margin = tf.cleared_margin(p_flip);
                assert!(
                    (margin - 4.0).abs() < 1e-6,
                    "mode {mode} sample {k}: expected margin 4.0 at transformed arc point, got {margin}"
                );
            }
        }
        // Keep CANONICAL_FLIP_MODES referenced cleanly
        assert!(!CANONICAL_FLIP_MODES.is_empty());
    }

    #[test]
    fn mill3_face_clamp_and_pocket_clearance_are_strictly_conservative() {
        let clip = Mill3Op2StockClip {
            from_setup: 1,
            carried_top_z: Some(3.0),
            cleared_records: vec![ClearedRecord::new(
                ClearedShape::Disk {
                    cx: 0.0,
                    cy: 0.0,
                    r: 16.0,
                },
                5.0,
                -20.0,
            )],
            vol_grid: None,
        };

        // Clamps oversized from_z (6.0mm) cleanly to 3.0mm; preserves exact/smaller from_z
        assert!((clip.clip_face_mill_from_z(6.0, 0.0) - 3.0).abs() < 1e-9);
        assert!((clip.clip_face_mill_from_z(2.5, 0.0) - 2.5).abs() < 1e-9);

        // Cutter disk r=6mm at (0,0): outer check radius 6.25mm <= 16mm -> 100% cleared
        assert!(clip.is_cutter_disk_cleared((0.0, 0.0), 6.0, -7.0, 0.0));
        // Cutter disk r=6mm at (12,0): extends to x=18.25mm > 16mm -> touches uncut metal!
        assert!(!clip.is_cutter_disk_cleared((12.0, 0.0), 6.0, -7.0, 0.0));
        // Cutter disk r=6mm at (9.8, 0): extends to 16.05mm > 16mm (within 0.25mm safety margin) -> NOT cleared!
        assert!(!clip.is_cutter_disk_cleared((9.8, 0.0), 6.0, -7.0, 0.0));
    }

    #[test]
    fn lathe_od_clip_skips_air_passes_and_trims_back_tail_with_safety_margin() {
        // Op 2 shaft: z in [-40, 0]. Front half [-15, 0] is raw Ø50; back half [-40, -15] turned to Ø30 in Op 1.
        let z_min: f64 = -45.0;
        let z_max: f64 = 5.0;
        let bin_size: f64 = 0.25;
        let n_bins = ((z_max - z_min) / bin_size).ceil() as usize;
        let mut od_dia = vec![50.0; n_bins];
        for (i, slot) in od_dia.iter_mut().enumerate() {
            let zc = z_min + (i as f64 + 0.5) * bin_size;
            if zc < -15.0 {
                *slot = 30.0;
            }
        }
        let clip = LatheOp2StockClip {
            from_setup: 1,
            raw_stock_dia: 50.0,
            stock_bore: 0.0,
            carried_part_len: Some(40.0),
            carried_bore_dia: 18.0,
            carried_bore_depth: 40.0,
            z_min,
            z_max,
            bin_size,
            od_dia,
            id_dia: vec![18.0; n_bins],
        };

        // Pure back section [-38, -20] at Ø46 -> 30 + 1.0 < 46 -> skipped completely!
        assert!(clip.clip_od_rough_interval(46.0, -20.0, -38.0, false).is_none());
        // Pure back section at Ø30 -> 30 + 1.0 >= 30 -> kept!
        assert!(clip.clip_od_rough_interval(30.0, -20.0, -38.0, false).is_some());

        // Front-open full span [0, -38] at Ø46 -> trimmed to ~[-16, 0] (stops 1mm past -15mm shoulder)
        let (zr, zl) = clip
            .clip_od_rough_interval(46.0, 0.0, -38.0, true)
            .expect("front raw half must still be cut");
        assert!((zr - 0.0).abs() < 1e-6);
        assert!(zl < -15.5 && zl > -17.0, "expected trimmed z_left near -16mm, got {zl}");

        // Carried Ø18mm bore -> safe start is 17.5mm (never cuts air from 10mm)
        let start = clip.effective_bore_start_dia(10.0, 29.7, 0.0, -25.0, 0.0);
        assert!((start - 17.5).abs() < 1e-6);
    }

    #[test]
    fn remaining_stock_handles_infinite_tubular_bore_depth_and_large_spans_without_panic() {
        let src = r#"clearnc v1
program "Tubular_Remnant_Unit" {
  flavor: lathe
  units: metric
  material: "6061-T6"
}
stock { form: tube, od: 50mm, id: 20mm, stick_out: 120mm }
tools {
  tool od_r   { type: od_turn, nose_rad: 0.8mm }
  tool cutoff { type: part_off, width: 3.0mm, max_dia: 55mm }
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -120mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 140mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2600 rpm }
  step "Part" { part_off { tool: cutoff, at_z: -30mm, to_dia: dia 18mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood } }
}
setup "Op 2" {
  workholding { chuck: hard_3jaw, from_setup: 1, workpiece: remaining_stock, grip_len: 25mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 140mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2600 rpm }
  step "Face" { face { tool: od_r, from_z: 0.5mm, to_z: 0mm, speed: 240 m/min, feed: 0.16 mm/rev, coolant: flood } }
}
"#;
        let parsed = crate::parse(src).expect("parse");
        let mut rep = crate::diagnostics::ValidationReport::default();
        let prog = crate::expander::expand_program(&parsed, &mut rep);

        // 1. Direct regression for f64::INFINITY drilled_bore_depth (previously panicked with usize::MAX)
        let mut prev_states = HashMap::new();
        prev_states.insert(
            1usize,
            LatheSetupStockState {
                setup_index: 1,
                stock_dia: 50.0,
                stock_bore: 20.0,
                front_z: 0.0,
                is_back_datum: false,
                part_off: Some((-30.0, 3.0, 0.0)),
                carried_part_len: Some(30.0),
                drilled_bore_dia: 20.0,
                drilled_bore_depth: f64::INFINITY,
                z_min: -125.0,
                z_max: 5.0,
                bin_size: LATHE_BIN_SIZE_MM,
                od_dia: vec![50.0; 520],
                id_dia: vec![20.0; 520],
            },
        );
        let clip_inf = clip_lathe_op2_stock(
            &prev_states,
            &prog,
            Some(&prog.setups[0]),
            &prog.setups[1],
            Some(1),
            LatheWorkpieceMode::RemainingStock,
            false,
            false,
            0.0,
            50.0,
            20.0,
            0.5,
        )
        .expect("RemainingStock clip must succeed with infinite tubular bore depth");
        assert!(clip_inf.z_min.is_finite() && clip_inf.z_max.is_finite());
        assert!(clip_inf.z_min <= -120.0, "must honor 120mm stick_out, got {}", clip_inf.z_min);
        assert!(clip_inf.id_dia.len() <= 4096 && clip_inf.id_dia.len() >= 16);
        assert!((clip_inf.carried_bore_dia - 20.0).abs() < 1e-6);
        assert!((clip_inf.min_carried_id_over(-80.0, 0.0) - 20.0).abs() < 1e-6);

        // 2. Tubular stock with deeper Ø28mm drill extending 17mm past the -33mm kerf
        prev_states.get_mut(&1).unwrap().drilled_bore_dia = 28.0;
        prev_states.get_mut(&1).unwrap().drilled_bore_depth = 50.0;
        let clip_deep = clip_lathe_op2_stock(
            &prev_states,
            &prog,
            Some(&prog.setups[0]),
            &prog.setups[1],
            Some(1),
            LatheWorkpieceMode::RemainingStock,
            false,
            false,
            0.0,
            50.0,
            20.0,
            0.5,
        )
        .expect("RemainingStock clip with deep drill past parting");
        assert!((clip_deep.carried_bore_dia - 28.0).abs() < 1e-6);
        assert!((clip_deep.carried_bore_depth - 17.0).abs() < 1e-6);
        assert!((clip_deep.sample_id_at_z(-10.0) - 28.0).abs() < 1e-6);
        assert!((clip_deep.sample_id_at_z(-30.0) - 20.0).abs() < 1e-6);

        // 3. Large stick_out (> 1000mm) dynamically scales bin_size and caps bins <= 4096
        let mut huge_prog = prog.clone();
        huge_prog.stock.insert(
            "stick_out".into(),
            EvalVal::Qty(crate::units::Quantity::mm(1800.0)),
        );
        let clip_huge = clip_lathe_op2_stock(
            &prev_states,
            &huge_prog,
            Some(&huge_prog.setups[0]),
            &huge_prog.setups[1],
            Some(1),
            LatheWorkpieceMode::RemainingStock,
            false,
            false,
            0.0,
            50.0,
            20.0,
            0.5,
        )
        .expect("RemainingStock clip with large stick_out");
        assert!(clip_huge.bin_size > LATHE_BIN_SIZE_MM);
        assert!(clip_huge.id_dia.len() <= 4096);
        assert!((clip_huge.sample_id_at_z(-10.0) - 28.0).abs() < 1e-6);
        assert!((clip_huge.sample_id_at_z(-500.0) - 20.0).abs() < 1e-6);
    }
}
