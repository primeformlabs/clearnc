//! Cumulative 6-Sided 3D Volumetric Material-Removal Engine for Multi-Axis 3-Axis Milling.
//!
//! When a `mill_3axis` program machines multiple faces of a block (`+Z`, `-X`, `+X`, `-Y`, `+Y`, `-Z`),
//! 2.5D heightfields alone cannot preserve features cut on perpendicular walls (e.g. Op 1 `+Z` holes &
//! slots visible on the `+X` / `-X` vertical walls in Op 2 & Op 3).
//!
//! This module maintains a single canonical Op-1-frame bit-packed 3D occupancy grid (`VolumetricBlock3D`)
//! across all setups:
//! - Proportional isotropic cells (Standard: max 96, High: max 120, Ultra: max 150)
//! - Exact signed-permutation axis mapping (`R_S`) so inner carving loops run directly on grid indices
//! - Per-removed-voxel 2-bit surface tags (`0=stock`, `1=machined`, `2=drilled bore`, `3=chamfer`)
//! - Fast greedy-merged watertight triangle mesh + staircase-filtered sharp 90° crease edges encoded
//!   in the exact compact binary `Mill5CadMesh` format already accelerated by WebGL in ClearNC Studio.

use serde::{Deserialize, Serialize};

use crate::cad_csg3d::{Mill5CadMesh, Mill5CadStepMesh, TAG_CHAMFER, TAG_HOLE, TAG_MACHINED, TAG_STOCK};
use crate::motion::{mat3i_transpose, Mat3i};
use crate::simulate::{SimResolution, ToolTipShape};
use crate::simulate_mill5::encode_voxels_bitpacked_b64;

/// Local-coordinate frame mapping a setup `(sx, sy, sz)` to canonical centered Op 1 part space `(px, py, pz)`:
/// `p = R_S * (s - [0, 0, sz_center])`
/// `s = R_S^T * p + [0, 0, sz_center]`
#[derive(Debug, Clone, Copy)]
pub struct SetupFrame3D {
    pub rot: Mat3i,
    pub rot_inv: Mat3i,
    /// For each setup-local axis `k ∈ {0:X, 1:Y, 2:Z}`, which canonical axis `0..3` it maps to.
    pub canon_axis: [usize; 3],
    /// For each setup-local axis `k ∈ {0:X, 1:Y, 2:Z}`, the sign (`+1` or `-1`) along `canon_axis[k]`.
    pub canon_sign: [i8; 3],
    /// Setup-local X/Y coordinates of the raw stock block center (0.0 for stock_center; non-zero for corner G54/G55 datums).
    pub sx_center: f64,
    pub sy_center: f64,
    /// Setup-local Z coordinate of the raw stock block center along setup-local Z (`raw_top_z - raw_sz / 2`).
    pub sz_center: f64,
    /// Raw stock extents `[sx, sy, sz]` along setup-local axes.
    pub local_raw_dims: [f64; 3],
}

impl SetupFrame3D {
    pub fn new(raw_dims: [f64; 3], rot: Mat3i, raw_top_z: f64) -> Self {
        Self::new_with_xy_center(raw_dims, rot, raw_top_z, 0.0, 0.0)
    }

    pub fn new_with_xy_center(
        raw_dims: [f64; 3],
        rot: Mat3i,
        raw_top_z: f64,
        sx_center: f64,
        sy_center: f64,
    ) -> Self {
        let mut canon_axis = [0usize; 3];
        let mut canon_sign = [1i8; 3];
        for k in 0..3 {
            for r in 0..3 {
                if rot[r][k] != 0 {
                    canon_axis[k] = r;
                    canon_sign[k] = rot[r][k];
                    break;
                }
            }
        }
        let local_raw_dims = [
            raw_dims[canon_axis[0]],
            raw_dims[canon_axis[1]],
            raw_dims[canon_axis[2]],
        ];
        let sz_center = raw_top_z - local_raw_dims[2] * 0.5;
        Self {
            rot,
            rot_inv: mat3i_transpose(rot),
            canon_axis,
            canon_sign,
            sx_center,
            sy_center,
            sz_center,
            local_raw_dims,
        }
    }

    /// Map a canonical centered point `p` into setup-local coordinates `s`.
    #[inline]
    pub fn canon_to_local(&self, p: [f64; 3]) -> [f64; 3] {
        [
            (self.canon_sign[0] as f64) * p[self.canon_axis[0]] + self.sx_center,
            (self.canon_sign[1] as f64) * p[self.canon_axis[1]] + self.sy_center,
            (self.canon_sign[2] as f64) * p[self.canon_axis[2]] + self.sz_center,
        ]
    }

    /// Map a setup-local point `s` into canonical centered coordinates `p`.
    #[inline]
    pub fn local_to_canon(&self, s: [f64; 3]) -> [f64; 3] {
        let d = [
            s[0] - self.sx_center,
            s[1] - self.sy_center,
            s[2] - self.sz_center,
        ];
        let mut p = [0.0; 3];
        p[self.canon_axis[0]] = (self.canon_sign[0] as f64) * d[0];
        p[self.canon_axis[1]] = (self.canon_sign[1] as f64) * d[1];
        p[self.canon_axis[2]] = (self.canon_sign[2] as f64) * d[2];
        p
    }

    /// Map a canonical direction vector `n` into setup-local direction `R_S^T * n`.
    #[inline]
    pub fn canon_dir_to_local(&self, n: [f64; 3]) -> [f64; 3] {
        [
            (self.canon_sign[0] as f64) * n[self.canon_axis[0]],
            (self.canon_sign[1] as f64) * n[self.canon_axis[1]],
            (self.canon_sign[2] as f64) * n[self.canon_axis[2]],
        ]
    }
}

/// Non-serialized exact 3D voxel snapshot kept in memory for direct Rust verification queries
/// without adding any payload bytes to JSON/WASM output.
#[derive(Debug, Clone)]
pub struct VolumetricGridQuery {
    pub raw_dims: [f64; 3],
    pub dims: [usize; 3],
    pub occ: Vec<u8>,
    pub frame: SetupFrame3D,
}

impl VolumetricGridQuery {
    /// True if the canonical voxel at setup-local coordinate `(sx, sy, sz)` still contains solid metal.
    pub fn is_solid_at(&self, sx: f64, sy: f64, sz: f64) -> bool {
        let p = self.frame.local_to_canon([sx, sy, sz]);
        let mut idx = [0usize; 3];
        for a in 0..3 {
            let half = self.raw_dims[a] * 0.5;
            if p[a] < -half || p[a] > half {
                return false;
            }
            let dv = self.raw_dims[a] / (self.dims[a] as f64);
            let i = ((p[a] + half) / dv).floor() as isize;
            if i < 0 || i >= self.dims[a] as isize {
                return false;
            }
            idx[a] = i as usize;
        }
        let flat = idx[2] * (self.dims[0] * self.dims[1]) + idx[1] * self.dims[0] + idx[0];
        ((self.occ[flat >> 3] >> (flat & 7)) & 1) != 0
    }

    /// Strictly conservative 3D IPW query: returns `true` ONLY when every voxel overlapping
    /// the vertical cylinder centered at `(sx, sy)` with radius `r_pad` spanning `[z_lo, z_hi]`
    /// (conservatively padded by voxel resolution radially and axially) is already void (air).
    pub fn is_cylinder_empty(
        &self,
        sx: f64,
        sy: f64,
        r_pad: f64,
        z_lo: f64,
        z_hi: f64,
    ) -> bool {
        let ax_u = self.frame.canon_axis[0];
        let ax_v = self.frame.canon_axis[1];
        let ax_w = self.frame.canon_axis[2];
        let dv_u = self.raw_dims[ax_u] / (self.dims[ax_u].max(1) as f64);
        let dv_v = self.raw_dims[ax_v] / (self.dims[ax_v].max(1) as f64);
        let dv_w = self.raw_dims[ax_w] / (self.dims[ax_w].max(1) as f64);

        let r_eff = r_pad.max(0.1) + 0.75 * dv_u.max(dv_v);
        let z_pad = 0.75 * dv_w + 0.25;
        let z0 = z_lo.min(z_hi) - z_pad;
        let z1 = z_lo.max(z_hi) + z_pad;

        let local_range = |local_axis: usize, lo: f64, hi: f64| -> Option<(usize, usize)> {
            let ca = self.frame.canon_axis[local_axis];
            let sg = self.frame.canon_sign[local_axis] as f64;
            let c_off = match local_axis {
                0 => self.frame.sx_center,
                1 => self.frame.sy_center,
                _ => self.frame.sz_center,
            };
            let p_a = sg * (lo - c_off);
            let p_b = sg * (hi - c_off);
            let p_lo = p_a.min(p_b);
            let p_hi = p_a.max(p_b);
            let half = self.raw_dims[ca] * 0.5;
            if p_hi < -half || p_lo > half {
                return None;
            }
            let dv = self.raw_dims[ca] / (self.dims[ca].max(1) as f64);
            let max_i = self.dims[ca].saturating_sub(1) as isize;
            let i0 = ((p_lo + half) / dv).floor().clamp(0.0, max_i as f64) as usize;
            let i1 = ((p_hi + half) / dv).floor().clamp(0.0, max_i as f64) as usize;
            Some((i0.min(i1), i0.max(i1)))
        };

        let Some((iu0, iu1)) = local_range(0, sx - r_eff, sx + r_eff) else {
            return true;
        };
        let Some((iv0, iv1)) = local_range(1, sy - r_eff, sy + r_eff) else {
            return true;
        };
        let Some((iw0, iw1)) = local_range(2, z0, z1) else {
            return true;
        };

        let half_u = self.raw_dims[ax_u] * 0.5;
        let half_v = self.raw_dims[ax_v] * 0.5;
        let sg_u = self.frame.canon_sign[0] as f64;
        let sg_v = self.frame.canon_sign[1] as f64;
        let r_check = r_eff + 0.5 * dv_u.hypot(dv_v);
        let r_check2 = r_check * r_check;
        let n0 = self.dims[0];
        let n01 = n0 * self.dims[1];
        let mut c = [0usize; 3];

        for iu in iu0..=iu1 {
            let pu = -half_u + (iu as f64 + 0.5) * dv_u;
            let lx = sg_u * pu + self.frame.sx_center;
            let dx = lx - sx;
            c[ax_u] = iu;
            for iv in iv0..=iv1 {
                let pv = -half_v + (iv as f64 + 0.5) * dv_v;
                let ly = sg_v * pv + self.frame.sy_center;
                let dy = ly - sy;
                if dx * dx + dy * dy > r_check2 {
                    continue;
                }
                c[ax_v] = iv;
                for iw in iw0..=iw1 {
                    c[ax_w] = iw;
                    let flat = c[2] * n01 + c[1] * n0 + c[0];
                    if ((self.occ[flat >> 3] >> (flat & 7)) & 1) != 0 {
                        return false;
                    }
                }
            }
        }
        true
    }
}

/// Cumulative 6-sided 3D volumetric solid meshes attached to `MillSimData` for multi-axis 3-axis programs.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MillVolumetricMesh {
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
    pub stock_min: [f64; 3],
    pub stock_max: [f64; 3],
    pub initial_mesh: Mill5CadMesh,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub step_meshes: Vec<Mill5CadStepMesh>,
    pub final_mesh: Mill5CadMesh,
    #[serde(skip)]
    pub initial_grid: Option<VolumetricGridQuery>,
    #[serde(skip)]
    pub final_grid: Option<VolumetricGridQuery>,
}

impl MillVolumetricMesh {
    /// Query whether setup-local point `(sx, sy, sz)` is solid metal at the END of this setup.
    pub fn is_solid_at(&self, sx: f64, sy: f64, sz: f64) -> bool {
        self.final_grid
            .as_ref()
            .is_some_and(|g| g.is_solid_at(sx, sy, sz))
    }

    /// Query whether setup-local point `(sx, sy, sz)` was solid metal at the START of this setup
    /// (carrying over all cuts from earlier setups).
    pub fn is_initial_solid_at(&self, sx: f64, sy: f64, sz: f64) -> bool {
        self.initial_grid
            .as_ref()
            .is_some_and(|g| g.is_solid_at(sx, sy, sz))
    }
}

/// Vise jaw clamping contact envelope in setup-local coordinates for mid-cut load-path auditing.
#[derive(Debug, Clone, Copy)]
pub struct ViseJawClampSpec {
    pub front_jaw_y: f64,
    pub rear_jaw_y: f64,
    pub z_bot: f64,
    pub z_top: f64,
    pub had_front_contact: bool,
    pub had_rear_contact: bool,
}

/// Summary of one 6-connected solid component in setup-local coordinates.
#[derive(Debug, Clone)]
pub struct VolumetricComponentSummary {
    pub voxel_count: usize,
    pub volume_cm3: f64,
    pub local_min: [f64; 3],
    pub local_max: [f64; 3],
    pub spans_mm: [f64; 3],
    pub centroid_local: [f64; 3],
    pub front_jaw_voxels: usize,
    pub rear_jaw_voxels: usize,
    pub touches_front_jaw: bool,
    pub touches_rear_jaw: bool,
    pub is_kept: bool,
}

/// Result of 3D connected-component workholding integrity & loose-scrap analysis.
#[derive(Debug, Clone, Default)]
pub struct WorkholdingSplitAudit {
    pub component_count: usize,
    /// True when clamping load path remains intact (single connected solid spans both clamped jaws).
    pub load_path_intact: bool,
    /// True when the front (-Y) jaw lost all meaningful solid contact across every solid body.
    pub front_jaw_lost_contact: bool,
    /// True when the rear (+Y) jaw lost all meaningful solid contact across every solid body.
    pub rear_jaw_lost_contact: bool,
    /// True when the front jaw pushes one solid component while the rear jaw pushes a different component.
    pub jaws_on_different_components: bool,
    /// Disconnected (non-kept) components of meaningful size still touching a vise jaw.
    pub severed_jaw_clamped_blocks: Vec<VolumetricComponentSummary>,
    /// Disconnected (non-kept) free-floating solid slugs (`>= 5.0 cm³` and `>= 12mm` span) not touching a jaw.
    pub chunky_loose_slugs: Vec<VolumetricComponentSummary>,
}

/// Bit-packed 3D volumetric block in canonical centered Op 1 coordinates:
/// `px ∈ [-raw_w/2, +raw_w/2]`, `py ∈ [-raw_y/2, +raw_y/2]`, `pz ∈ [-raw_h/2, +raw_h/2]`.
#[derive(Debug, Clone)]
pub struct VolumetricBlock3D {
    pub raw_dims: [f64; 3],
    pub dims: [usize; 3],
    pub cell_size: [f64; 3],
    occ: Vec<u8>,
    /// 2-bit-packed tag per voxel (`0..=3`), storing which cut type removed that voxel.
    void_tags: Vec<u8>,
}

impl VolumetricBlock3D {
    pub fn new(raw_w: f64, raw_y: f64, raw_h: f64, res: SimResolution) -> Self {
        let max_axis: usize = match res {
            SimResolution::Standard => 96,
            SimResolution::High => 120,
            SimResolution::Ultra => 150,
        };
        Self::new_with_max_axis(raw_w, raw_y, raw_h, max_axis)
    }

    pub fn new_with_max_axis(raw_w: f64, raw_y: f64, raw_h: f64, max_axis: usize) -> Self {
        let raw_dims = [raw_w.max(1.0), raw_y.max(1.0), raw_h.max(1.0)];
        let max_axis = max_axis.max(16);
        let longest = raw_dims[0].max(raw_dims[1]).max(raw_dims[2]);
        let target_step = longest / (max_axis as f64);
        let nx = ((raw_dims[0] / target_step).round() as usize).clamp(16, max_axis);
        let ny = ((raw_dims[1] / target_step).round() as usize).clamp(16, max_axis);
        let nz = ((raw_dims[2] / target_step).round() as usize).clamp(16, max_axis);
        let dims = [nx, ny, nz];
        let cell_size = [
            raw_dims[0] / (nx as f64),
            raw_dims[1] / (ny as f64),
            raw_dims[2] / (nz as f64),
        ];
        let total = nx * ny * nz;
        let mut occ = vec![0xFFu8; total.div_ceil(8)];
        // Clear any trailing unused bits in the final byte
        let rem = total & 7;
        if rem != 0 {
            if let Some(last) = occ.last_mut() {
                *last = (1u8 << rem) - 1;
            }
        }
        let void_tags = vec![0u8; total.div_ceil(4)];
        Self {
            raw_dims,
            dims,
            cell_size,
            occ,
            void_tags,
        }
    }

    /// Initialize a 3D volumetric billet from a 2D polygon contour in canonical Op 1 XY
    /// extruded along `[-raw_h/2, +raw_h/2]`. Voxels outside the polygon start empty with
    /// `TAG_STOCK` so raw billet side walls render as unmachined stock.
    pub fn new_polygon(poly: &[(f64, f64)], raw_h: f64, res: SimResolution) -> Option<Self> {
        if poly.len() < 3 {
            return None;
        }
        let mut x0 = f64::INFINITY;
        let mut x1 = f64::NEG_INFINITY;
        let mut y0 = f64::INFINITY;
        let mut y1 = f64::NEG_INFINITY;
        for &(px, py) in poly {
            x0 = x0.min(px);
            x1 = x1.max(px);
            y0 = y0.min(py);
            y1 = y1.max(py);
        }
        let raw_w = x1 - x0;
        let raw_y = y1 - y0;
        if !raw_w.is_finite() || !raw_y.is_finite() || raw_w <= 1e-6 || raw_y <= 1e-6 {
            return None;
        }
        let mut vb = Self::new(raw_w, raw_y, raw_h, res);
        let nx = vb.dims[0];
        let ny = vb.dims[1];
        let nz = vb.dims[2];
        let dv_x = vb.cell_size[0];
        let dv_y = vb.cell_size[1];
        for iy in 0..ny {
            let py = y0 + (iy as f64 + 0.5) * dv_y;
            for ix in 0..nx {
                let px = x0 + (ix as f64 + 0.5) * dv_x;
                if !point_in_poly_tuples(px, py, poly) {
                    for iz in 0..nz {
                        vb.clear_voxel(ix, iy, iz, TAG_STOCK);
                    }
                }
            }
        }
        Some(vb)
    }

    /// Initialize a 3D volumetric billet from a stepped revolved blank (`RevolvedBlankSpec`),
    /// supporting arbitrary outer diameter profiles (steps, shoulders, tapers, grooves, arcs)
    /// and optional inner bore profiles along canonical Op 1 axis `x`, `y`, or `z`.
    /// Voxels outside `od_r(u)` or inside `id_r(u)` start empty with `TAG_STOCK`.
    pub fn new_revolved(
        spec: &crate::turning_geom::RevolvedBlankSpec,
        res: SimResolution,
    ) -> Option<Self> {
        let (raw_w, raw_y, raw_h) = spec.bounding_box_dims();
        if !raw_w.is_finite()
            || !raw_y.is_finite()
            || !raw_h.is_finite()
            || raw_w <= 1e-3
            || raw_y <= 1e-3
            || raw_h <= 1e-3
        {
            return None;
        }
        let mut vb = Self::new(raw_w, raw_y, raw_h, res);
        let nx = vb.dims[0];
        let ny = vb.dims[1];
        let nz = vb.dims[2];
        let dv_x = vb.cell_size[0];
        let dv_y = vb.cell_size[1];
        let dv_z = vb.cell_size[2];
        let hx = raw_w * 0.5;
        let hy = raw_y * 0.5;
        let hz = raw_h * 0.5;

        match spec.axis {
            'y' => {
                for iy in 0..ny {
                    let u = (iy as f64 + 0.5) * dv_y;
                    let (od_r, id_r) = spec.radii_at_u(u);
                    let od2 = od_r * od_r;
                    let id2 = id_r * id_r;
                    let has_bore = id_r > 0.05;
                    for iz in 0..nz {
                        let pz = -hz + (iz as f64 + 0.5) * dv_z;
                        let pz2 = pz * pz;
                        for ix in 0..nx {
                            let px = -hx + (ix as f64 + 0.5) * dv_x;
                            let r2 = px * px + pz2;
                            if od_r <= 0.05 || r2 > od2 || (has_bore && r2 < id2) {
                                vb.clear_voxel(ix, iy, iz, TAG_STOCK);
                            }
                        }
                    }
                }
            }
            'z' => {
                for iz in 0..nz {
                    let u = (iz as f64 + 0.5) * dv_z;
                    let (od_r, id_r) = spec.radii_at_u(u);
                    let od2 = od_r * od_r;
                    let id2 = id_r * id_r;
                    let has_bore = id_r > 0.05;
                    for iy in 0..ny {
                        let py = -hy + (iy as f64 + 0.5) * dv_y;
                        let py2 = py * py;
                        for ix in 0..nx {
                            let px = -hx + (ix as f64 + 0.5) * dv_x;
                            let r2 = px * px + py2;
                            if od_r <= 0.05 || r2 > od2 || (has_bore && r2 < id2) {
                                vb.clear_voxel(ix, iy, iz, TAG_STOCK);
                            }
                        }
                    }
                }
            }
            _ => {
                // Default: axis == 'x' (spindle axis along X, standard VMC shaft / V-block setup)
                for ix in 0..nx {
                    let u = (ix as f64 + 0.5) * dv_x;
                    let (od_r, id_r) = spec.radii_at_u(u);
                    let od2 = od_r * od_r;
                    let id2 = id_r * id_r;
                    let has_bore = id_r > 0.05;
                    for iz in 0..nz {
                        let pz = -hz + (iz as f64 + 0.5) * dv_z;
                        let pz2 = pz * pz;
                        for iy in 0..ny {
                            let py = -hy + (iy as f64 + 0.5) * dv_y;
                            let r2 = py * py + pz2;
                            if od_r <= 0.05 || r2 > od2 || (has_bore && r2 < id2) {
                                vb.clear_voxel(ix, iy, iz, TAG_STOCK);
                            }
                        }
                    }
                }
            }
        }
        Some(vb)
    }

    /// Count of remaining solid voxels in this volumetric block.
    pub fn solid_voxel_count(&self) -> usize {
        self.occ.iter().map(|b| b.count_ones() as usize).sum()
    }

    /// Carve a completed setup's internal stock-center `Move` stream into this 3D IPW block
    /// so downstream 90° side-rotated setups can skip pure-air roughing rings & Z-levels.
    pub(crate) fn carve_setup_moves(
        &mut self,
        frame: &SetupFrame3D,
        moves: &[crate::motion::Move],
        tools: &std::collections::HashMap<String, std::collections::HashMap<String, crate::expander::EvalVal>>,
    ) {
        let mut cur_x = 0.0f64;
        let mut cur_y = 0.0f64;
        let mut cur_z = 50.0f64;
        let mut tool_r = 5.0f64;
        let mut tip_shape = ToolTipShape::Flat;
        let mut cut_height = 60.0f64;

        for mv in moves {
            if mv.kind == "tool_change" {
                if let Some(tn) = mv.tool_name.as_deref() {
                    if let Some(tf) = tools.get(tn) {
                        let dia = tf
                            .get("dia")
                            .and_then(crate::expander::EvalVal::as_qty)
                            .map(|q| q.value)
                            .unwrap_or(10.0);
                        tool_r = (dia * 0.5).max(0.5);
                        tip_shape = ToolTipShape::from_tool_fields(Some(tf), tool_r);
                        cut_height = tf
                            .get("reach")
                            .or_else(|| tf.get("flute_len"))
                            .or_else(|| tf.get("max_depth"))
                            .and_then(crate::expander::EvalVal::as_qty)
                            .map(|q| q.value.max(5.0))
                            .unwrap_or(60.0);
                    }
                }
                continue;
            }
            let nx = mv.x.unwrap_or(cur_x);
            let ny = mv.y.unwrap_or(cur_y);
            let nz = mv.z.unwrap_or(cur_z);
            match mv.kind.as_str() {
                "rapid" => {
                    cur_x = nx;
                    cur_y = ny;
                    cur_z = nz;
                }
                "linear" => {
                    let tag = if mv.op_kind == "edge_break" {
                        TAG_CHAMFER
                    } else {
                        TAG_MACHINED
                    };
                    self.carve_capsule(
                        frame, cur_x, cur_y, cur_z, nx, ny, nz, tool_r, tip_shape, cut_height, tag,
                    );
                    cur_x = nx;
                    cur_y = ny;
                    cur_z = nz;
                }
                "arc_cw" | "arc_ccw" => {
                    let cw = mv.kind == "arc_cw";
                    let tag = if mv.op_kind == "edge_break" {
                        TAG_CHAMFER
                    } else {
                        TAG_MACHINED
                    };
                    if let Some((cx, cy, a0, sweep)) =
                        arc_center_sweep(cur_x, cur_y, nx, ny, mv.i, mv.j, mv.r, cw)
                    {
                        let r_arc = (cur_x - cx).hypot(cur_y - cy);
                        let n_chords =
                            ((sweep.abs() * r_arc / 2.0).ceil().max((sweep.abs() / 0.25).ceil()) as usize)
                                .clamp(2, 24);
                        let mut px = cur_x;
                        let mut py = cur_y;
                        let mut pz = cur_z;
                        for k in 1..=n_chords {
                            let t = (k as f64) / (n_chords as f64);
                            let ang = a0 + sweep * t;
                            let qx = if k == n_chords { nx } else { cx + r_arc * ang.cos() };
                            let qy = if k == n_chords { ny } else { cy + r_arc * ang.sin() };
                            let qz = cur_z + (nz - cur_z) * t;
                            self.carve_capsule(
                                frame, px, py, pz, qx, qy, qz, tool_r, tip_shape, cut_height, tag,
                            );
                            px = qx;
                            py = qy;
                            pz = qz;
                        }
                    } else {
                        self.carve_capsule(
                            frame, cur_x, cur_y, cur_z, nx, ny, nz, tool_r, tip_shape, cut_height, tag,
                        );
                    }
                    cur_x = nx;
                    cur_y = ny;
                    cur_z = nz;
                }
                "cycle_drill" | "cycle_peck" | "cycle_tap" => {
                    let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(cur_z);
                    self.carve_capsule(
                        frame, nx, ny, r_plane, nx, ny, nz, tool_r, tip_shape, cut_height, TAG_HOLE,
                    );
                    cur_x = nx;
                    cur_y = ny;
                    cur_z = mv.meta["retract_z_mm"].as_f64().unwrap_or(r_plane);
                }
                _ => {}
            }
        }
        self.prune_disconnected_scrap(frame, &[]);
    }

    #[inline]
    fn flat_idx(&self, ix: usize, iy: usize, iz: usize) -> usize {
        iz * (self.dims[0] * self.dims[1]) + iy * self.dims[0] + ix
    }

    #[inline]
    pub fn get_occ(&self, ix: usize, iy: usize, iz: usize) -> bool {
        let flat = self.flat_idx(ix, iy, iz);
        ((self.occ[flat >> 3] >> (flat & 7)) & 1) != 0
    }

    #[inline]
    fn get_occ_checked(&self, ix: isize, iy: isize, iz: isize) -> bool {
        if ix < 0
            || iy < 0
            || iz < 0
            || ix >= self.dims[0] as isize
            || iy >= self.dims[1] as isize
            || iz >= self.dims[2] as isize
        {
            return false;
        }
        self.get_occ(ix as usize, iy as usize, iz as usize)
    }

    #[inline]
    fn get_void_tag(&self, ix: usize, iy: usize, iz: usize) -> u8 {
        let flat = self.flat_idx(ix, iy, iz);
        (self.void_tags[flat >> 2] >> ((flat & 3) * 2)) & 0x03
    }

    #[inline]
    fn clear_voxel(&mut self, ix: usize, iy: usize, iz: usize, tag: u8) {
        let flat = self.flat_idx(ix, iy, iz);
        let byte_idx = flat >> 3;
        let mask = 1u8 << (flat & 7);
        if (self.occ[byte_idx] & mask) != 0 {
            self.occ[byte_idx] &= !mask;
            let t_byte = flat >> 2;
            let shift = (flat & 3) * 2;
            self.void_tags[t_byte] =
                (self.void_tags[t_byte] & !(0x03 << shift)) | ((tag & 0x03) << shift);
        }
    }

    /// Snapshot the current grid state for a setup frame (used for Rust verification queries).
    pub fn snapshot_query(&self, frame: SetupFrame3D) -> VolumetricGridQuery {
        VolumetricGridQuery {
            raw_dims: self.raw_dims,
            dims: self.dims,
            occ: self.occ.clone(),
            frame,
        }
    }

    /// Convert a setup-local coordinate interval `[lo, hi]` along setup axis `k` into
    /// canonical grid index range `Some((i0, i1))` along `frame.canon_axis[k]`.
    #[inline]
    fn local_range_to_canon_indices(
        &self,
        frame: &SetupFrame3D,
        k: usize,
        lo: f64,
        hi: f64,
    ) -> Option<(usize, usize)> {
        let ax = frame.canon_axis[k];
        let sign = frame.canon_sign[k];
        let s_off = match k {
            0 => frame.sx_center,
            1 => frame.sy_center,
            _ => frame.sz_center,
        };
        let (p_lo, p_hi) = if sign > 0 {
            (lo - s_off, hi - s_off)
        } else {
            (-(hi - s_off), -(lo - s_off))
        };
        let half = self.raw_dims[ax] * 0.5;
        if p_hi < -half || p_lo > half {
            return None;
        }
        let dv = self.cell_size[ax];
        let n = self.dims[ax] as isize;
        let i0 = ((p_lo + half) / dv).floor() as isize;
        let i1 = ((p_hi + half) / dv).floor() as isize;
        let c0 = i0.clamp(0, n - 1);
        let c1 = i1.clamp(0, n - 1);
        if c1 < c0 {
            None
        } else {
            Some((c0 as usize, c1 as usize))
        }
    }

    /// Compute the setup-local coordinate of voxel center `idx` along setup axis `k`.
    #[inline]
    fn canon_idx_to_local_center(&self, frame: &SetupFrame3D, k: usize, idx: usize) -> f64 {
        let ax = frame.canon_axis[k];
        let half = self.raw_dims[ax] * 0.5;
        let p_c = -half + (idx as f64 + 0.5) * self.cell_size[ax];
        let s_off = match k {
            0 => frame.sx_center,
            1 => frame.sy_center,
            _ => frame.sz_center,
        };
        (frame.canon_sign[k] as f64) * p_c + s_off
    }

    /// Carve a single vertical drilling / boring cycle at setup-local `(cx, cy)` from `z_top` down to `z_bot`.
    pub(crate) fn carve_disk(
        &mut self,
        frame: &SetupFrame3D,
        cx: f64,
        cy: f64,
        tool_r: f64,
        tip_shape: ToolTipShape,
        z_bot: f64,
        z_top: f64,
        cut_tag: u8,
    ) {
        let Some((iu0, iu1)) =
            self.local_range_to_canon_indices(frame, 0, cx - tool_r, cx + tool_r)
        else {
            return;
        };
        let Some((iv0, iv1)) =
            self.local_range_to_canon_indices(frame, 1, cy - tool_r, cy + tool_r)
        else {
            return;
        };
        let ax_u = frame.canon_axis[0];
        let ax_v = frame.canon_axis[1];
        let ax_w = frame.canon_axis[2];
        let r2 = (tool_r + 1e-6) * (tool_r + 1e-6);

        let mut c = [0usize; 3];
        for iu in iu0..=iu1 {
            let sx = self.canon_idx_to_local_center(frame, 0, iu);
            let dx = sx - cx;
            let dx2 = dx * dx;
            if dx2 > r2 {
                continue;
            }
            c[ax_u] = iu;
            for iv in iv0..=iv1 {
                let sy = self.canon_idx_to_local_center(frame, 1, iv);
                let dy = sy - cy;
                let d2 = dx2 + dy * dy;
                if d2 > r2 {
                    continue;
                }
                let dist = d2.sqrt();
                let z_lo = tip_shape.z_at_radius(z_bot, dist);
                let z_hi = z_top.max(z_lo);
                let Some((iw0, iw1)) = self.local_range_to_canon_indices(frame, 2, z_lo, z_hi)
                else {
                    continue;
                };
                c[ax_v] = iv;
                for iw in iw0..=iw1 {
                    c[ax_w] = iw;
                    self.clear_voxel(c[0], c[1], c[2], cut_tag);
                }
            }
        }
    }

    /// Carve a swept linear cutting segment `(x0, y0, z0) -> (x1, y1, z1)` in setup-local coordinates.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn carve_capsule(
        &mut self,
        frame: &SetupFrame3D,
        x0: f64,
        y0: f64,
        z0: f64,
        x1: f64,
        y1: f64,
        z1: f64,
        tool_r: f64,
        tip_shape: ToolTipShape,
        cut_height: f64,
        cut_tag: u8,
    ) {
        let sx_lo = x0.min(x1) - tool_r;
        let sx_hi = x0.max(x1) + tool_r;
        let sy_lo = y0.min(y1) - tool_r;
        let sy_hi = y0.max(y1) + tool_r;
        let Some((iu0, iu1)) = self.local_range_to_canon_indices(frame, 0, sx_lo, sx_hi) else {
            return;
        };
        let Some((iv0, iv1)) = self.local_range_to_canon_indices(frame, 1, sy_lo, sy_hi) else {
            return;
        };
        let seg_dx = x1 - x0;
        let seg_dy = y1 - y0;
        let seg_dz = z1 - z0;
        let seg_len2 = seg_dx * seg_dx + seg_dy * seg_dy;
        let seg_len = seg_len2.sqrt();
        let r_lim = tool_r + 1e-6;
        let r2 = r_lim * r_lim;
        let is_ramping = seg_dz.abs() > 1e-5 && seg_len > 1e-6;
        let z_top_ceil = z0.max(z1) + cut_height;

        let ax_u = frame.canon_axis[0];
        let ax_v = frame.canon_axis[1];
        let ax_w = frame.canon_axis[2];

        let mut c = [0usize; 3];
        for iu in iu0..=iu1 {
            let sx = self.canon_idx_to_local_center(frame, 0, iu);
            c[ax_u] = iu;
            for iv in iv0..=iv1 {
                let sy = self.canon_idx_to_local_center(frame, 1, iv);
                let (t_c, dist2) = if seg_len2 > 1e-12 {
                    let t = (((sx - x0) * seg_dx + (sy - y0) * seg_dy) / seg_len2).clamp(0.0, 1.0);
                    let px = x0 + t * seg_dx;
                    let py = y0 + t * seg_dy;
                    let ddx = sx - px;
                    let ddy = sy - py;
                    (t, ddx * ddx + ddy * ddy)
                } else {
                    let ddx = sx - x1;
                    let ddy = sy - y1;
                    (1.0, ddx * ddx + ddy * ddy)
                };
                if dist2 > r2 {
                    continue;
                }
                let dist = dist2.sqrt();
                let z_lo = if !is_ramping {
                    tip_shape.z_at_radius(z0.min(z1), dist)
                } else {
                    let z_at_tc = z0 + t_c * seg_dz;
                    let mut best = tip_shape.z_at_radius(z_at_tc, dist);
                    let half_chord = (tool_r * tool_r - dist2).max(0.0).sqrt();
                    let dt = half_chord / seg_len;
                    let t_low = if seg_dz < 0.0 {
                        (t_c + dt).min(1.0)
                    } else {
                        (t_c - dt).max(0.0)
                    };
                    let px_l = x0 + t_low * seg_dx;
                    let py_l = y0 + t_low * seg_dy;
                    let dist_l = ((sx - px_l).powi(2) + (sy - py_l).powi(2)).sqrt();
                    let z_l = z0 + t_low * seg_dz;
                    best = best.min(tip_shape.z_at_radius(z_l, dist_l));
                    best
                };
                let Some((iw0, iw1)) =
                    self.local_range_to_canon_indices(frame, 2, z_lo, z_top_ceil)
                else {
                    continue;
                };
                c[ax_v] = iv;
                for iw in iw0..=iw1 {
                    c[ax_w] = iw;
                    self.clear_voxel(c[0], c[1], c[2], cut_tag);
                }
            }
        }
    }

    /// Remove exterior billet scrap outside an `outer_profile` contour (inflated by `wall_alw`)
    /// across setup-local Z interval `[z_bottom, z_top]`. Returns the number of voxels cleared.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn clip_outer_profile(
        &mut self,
        frame: &SetupFrame3D,
        contour: &crate::simulate::CadContour2D,
        wall_alw: f64,
        z_bottom: f64,
        z_top: f64,
        cut_tag: u8,
    ) -> usize {
        let z_lo = z_bottom.min(z_top);
        let z_hi = z_bottom.max(z_top);
        let Some((iw0, iw1)) = self.local_range_to_canon_indices(frame, 2, z_lo, z_hi) else {
            return 0;
        };
        let ax_u = frame.canon_axis[0];
        let ax_v = frame.canon_axis[1];
        let ax_w = frame.canon_axis[2];
        let nu = self.dims[ax_u];
        let nv = self.dims[ax_v];

        // Pre-filter Z slice indices whose voxel centers fall inside [z_lo, z_hi]
        let mut z_slices: Vec<usize> = Vec::with_capacity(iw1 - iw0 + 1);
        for iw in iw0..=iw1 {
            let sz = self.canon_idx_to_local_center(frame, 2, iw);
            if sz >= z_lo - 1e-6 && sz <= z_hi + 1e-6 {
                z_slices.push(iw);
            }
        }
        if z_slices.is_empty() {
            return 0;
        }

        let alw = wall_alw.max(0.0);
        let mut cleared = 0usize;
        let mut c = [0usize; 3];
        for iu in 0..nu {
            let sx = self.canon_idx_to_local_center(frame, 0, iu);
            c[ax_u] = iu;
            for iv in 0..nv {
                let sy = self.canon_idx_to_local_center(frame, 1, iv);
                if point_in_cad_contour_inflated(sx, sy, contour, alw) {
                    continue;
                }
                c[ax_v] = iv;
                for &iw in &z_slices {
                    c[ax_w] = iw;
                    if self.get_occ(c[0], c[1], c[2]) {
                        self.clear_voxel(c[0], c[1], c[2], cut_tag);
                        cleared += 1;
                    }
                }
            }
        }
        cleared
    }

    /// Prune disconnected floating scrap islands using 3D 6-connected-component flood-fill.
    /// Keeps every component containing a solid anchor point (when any anchor lies in solid metal),
    /// otherwise keeps the single largest connected component (the main part body).
    /// Fast path: exits in a single pass when the entire solid is already 1 connected component.
    pub(crate) fn prune_disconnected_scrap(
        &mut self,
        frame: &SetupFrame3D,
        anchor_local_pts: &[[f64; 3]],
    ) -> usize {
        self.audit_and_prune_disconnected_scrap(frame, anchor_local_pts, None, true)
            .0
    }

    /// Analyze 3D 6-connected solid components for vise clamping load-path integrity (`CNC-SIM07`)
    /// and chunky parted-off loose scrap slugs (`CNC-SIM08`), then optionally prune non-kept
    /// disconnected scrap islands.
    pub(crate) fn audit_and_prune_disconnected_scrap(
        &mut self,
        frame: &SetupFrame3D,
        anchor_local_pts: &[[f64; 3]],
        jaw_spec: Option<&ViseJawClampSpec>,
        prune: bool,
    ) -> (usize, WorkholdingSplitAudit) {
        let mut audit = WorkholdingSplitAudit {
            load_path_intact: true,
            ..Default::default()
        };
        let nx = self.dims[0];
        let ny = self.dims[1];
        let nz = self.dims[2];
        let nxy = nx * ny;
        let total = nxy * nz;
        if total == 0 {
            return (0, audit);
        }
        let total_solid = self.solid_voxel_count();
        if total_solid <= 1 {
            if let Some(spec) = jaw_spec {
                audit.front_jaw_lost_contact = spec.had_front_contact;
                audit.rear_jaw_lost_contact = spec.had_rear_contact;
                audit.load_path_intact = !spec.had_front_contact && !spec.had_rear_contact;
            }
            return (0, audit);
        }

        // Precompute canonical index slabs for front/rear vise jaw contact zones (sign-invariant).
        let ax_x = frame.canon_axis[0];
        let ax_y = frame.canon_axis[1];
        let ax_z = frame.canon_axis[2];
        let collect_axis_range = |local_axis: usize, lo: f64, hi: f64| -> Option<(usize, usize)> {
            let ca = frame.canon_axis[local_axis];
            let n = self.dims[ca];
            let mut min_i = usize::MAX;
            let mut max_i = 0usize;
            for i in 0..n {
                let c = self.canon_idx_to_local_center(frame, local_axis, i);
                if c >= lo && c <= hi {
                    min_i = min_i.min(i);
                    max_i = max_i.max(i);
                }
            }
            if min_i <= max_i {
                Some((min_i, max_i))
            } else {
                None
            }
        };

        let jaw_slabs = jaw_spec.map(|spec| {
            let dv_y = self.cell_size[ax_y];
            let dv_z = self.cell_size[ax_z];
            let mid_y = 0.5 * (spec.front_jaw_y + spec.rear_jaw_y);
            let f_hi = (spec.front_jaw_y + 1.85 * dv_y).min(mid_y - 0.1 * dv_y);
            let r_lo = (spec.rear_jaw_y - 1.85 * dv_y).max(mid_y + 0.1 * dv_y);
            let front_y_rng = collect_axis_range(1, spec.front_jaw_y - 0.35 * dv_y, f_hi);
            let rear_y_rng = collect_axis_range(1, r_lo, spec.rear_jaw_y + 0.35 * dv_y);
            let jaw_z_rng =
                collect_axis_range(2, spec.z_bot - 0.35 * dv_z, spec.z_top + 0.35 * dv_z);
            (*spec, front_y_rng, rear_y_rng, jaw_z_rng)
        });

        const MIN_JAW_CONTACT_VOXELS: usize = 3;

        let mut visited = vec![0u8; self.occ.len()];
        let mut queue: Vec<u32> = Vec::with_capacity(total_solid.min(65536));

        // Find the first solid voxel via fast byte scan
        let first_solid = self.occ.iter().enumerate().find_map(|(bi, &b)| {
            if b != 0 {
                let idx = (bi << 3) + (b.trailing_zeros() as usize);
                if idx < total {
                    Some(idx as u32)
                } else {
                    None
                }
            } else {
                None
            }
        });
        let Some(start0) = first_solid else {
            return (0, audit);
        };

        let bfs = |start: u32, occ: &[u8], visited: &mut [u8], buf: &mut Vec<u32>| {
            buf.clear();
            let s = start as usize;
            visited[s >> 3] |= 1u8 << (s & 7);
            buf.push(start);
            let mut head = 0usize;
            while head < buf.len() {
                let cur = buf[head] as usize;
                head += 1;
                let iz = cur / nxy;
                let rem = cur - iz * nxy;
                let iy = rem / nx;
                let ix = rem - iy * nx;

                let mut try_push = |nb: usize| {
                    let bi = nb >> 3;
                    let bm = 1u8 << (nb & 7);
                    if (occ[bi] & bm) != 0 && (visited[bi] & bm) == 0 {
                        visited[bi] |= bm;
                        buf.push(nb as u32);
                    }
                };
                if ix > 0 {
                    try_push(cur - 1);
                }
                if ix + 1 < nx {
                    try_push(cur + 1);
                }
                if iy > 0 {
                    try_push(cur - nx);
                }
                if iy + 1 < ny {
                    try_push(cur + nx);
                }
                if iz > 0 {
                    try_push(cur - nxy);
                }
                if iz + 1 < nz {
                    try_push(cur + nxy);
                }
            }
        };

        bfs(start0, &self.occ, &mut visited, &mut queue);
        if queue.len() == total_solid {
            // Fast path: already a single connected component — zero floating scrap.
            // Still verify that the single solid component retains contact with clamped vise jaws!
            audit.component_count = 1;
            if let Some((spec, front_y_rng, rear_y_rng, jaw_z_rng)) = jaw_slabs {
                let nu = self.dims[ax_x];
                let mut front_voxels = 0usize;
                let mut rear_voxels = 0usize;
                if let Some((zw0, zw1)) = jaw_z_rng {
                    let mut c = [0usize; 3];
                    if let Some((fv0, fv1)) = front_y_rng {
                        'front_scan: for iw in zw0..=zw1 {
                            c[ax_z] = iw;
                            for iv in fv0..=fv1 {
                                c[ax_y] = iv;
                                for iu in 0..nu {
                                    c[ax_x] = iu;
                                    if self.get_occ(c[0], c[1], c[2]) {
                                        front_voxels += 1;
                                        if front_voxels >= MIN_JAW_CONTACT_VOXELS {
                                            break 'front_scan;
                                        }
                                    }
                                }
                            }
                        }
                    }
                    if let Some((rv0, rv1)) = rear_y_rng {
                        'rear_scan: for iw in zw0..=zw1 {
                            c[ax_z] = iw;
                            for iv in rv0..=rv1 {
                                c[ax_y] = iv;
                                for iu in 0..nu {
                                    c[ax_x] = iu;
                                    if self.get_occ(c[0], c[1], c[2]) {
                                        rear_voxels += 1;
                                        if rear_voxels >= MIN_JAW_CONTACT_VOXELS {
                                            break 'rear_scan;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                let touches_front = front_voxels >= MIN_JAW_CONTACT_VOXELS;
                let touches_rear = rear_voxels >= MIN_JAW_CONTACT_VOXELS;
                audit.front_jaw_lost_contact = spec.had_front_contact && !touches_front;
                audit.rear_jaw_lost_contact = spec.had_rear_contact && !touches_rear;
                audit.load_path_intact =
                    !audit.front_jaw_lost_contact && !audit.rear_jaw_lost_contact;
            }
            return (0, audit);
        }

        // Multiple components exist: collect all of them
        let mut components: Vec<Vec<u32>> = Vec::with_capacity(4);
        components.push(std::mem::take(&mut queue));
        let mut found_solid = components[0].len();

        for bi in 0..self.occ.len() {
            if found_solid >= total_solid {
                break;
            }
            let mut rem_bits = self.occ[bi] & !visited[bi];
            while rem_bits != 0 {
                let bit = rem_bits.trailing_zeros() as usize;
                let idx = (bi << 3) + bit;
                if idx >= total {
                    break;
                }
                let mut comp = Vec::new();
                bfs(idx as u32, &self.occ, &mut visited, &mut comp);
                found_solid += comp.len();
                components.push(comp);
                rem_bits = self.occ[bi] & !visited[bi];
            }
        }

        audit.component_count = components.len();
        if components.len() <= 1 {
            return (0, audit);
        }

        // Map anchor points (e.g. outer_profile interior points) to solid voxel indices
        let anchor_flats: Vec<u32> = anchor_local_pts
            .iter()
            .filter_map(|&pt| self.local_point_to_flat_idx(frame, pt))
            .filter(|&flat| ((self.occ[flat >> 3] >> (flat & 7)) & 1) != 0)
            .map(|f| f as u32)
            .collect();

        let mut keep = vec![false; components.len()];
        let mut any_anchor_hit = false;
        if !anchor_flats.is_empty() {
            for (ci, comp) in components.iter().enumerate() {
                if comp.iter().any(|f| anchor_flats.contains(f)) {
                    keep[ci] = true;
                    any_anchor_hit = true;
                }
            }
        }
        if !any_anchor_hit {
            if let Some((best_i, _)) = components
                .iter()
                .enumerate()
                .max_by_key(|(_, c)| c.len())
            {
                keep[best_i] = true;
            }
        }

        // Measure every component's volume, setup-local bounding box, centroid, and jaw contact
        let voxel_vol_cm3 = (self.cell_size[0] * self.cell_size[1] * self.cell_size[2]) / 1000.0;
        let mut summaries: Vec<VolumetricComponentSummary> = Vec::with_capacity(components.len());
        for (ci, comp) in components.iter().enumerate() {
            let mut min_c = [usize::MAX; 3];
            let mut max_c = [0usize; 3];
            let mut sum_c = [0u64; 3];
            let mut front_voxels = 0usize;
            let mut rear_voxels = 0usize;

            for &flat_u32 in comp {
                let flat = flat_u32 as usize;
                let iz = flat / nxy;
                let rem = flat - iz * nxy;
                let iy = rem / nx;
                let ix = rem - iy * nx;
                let c = [ix, iy, iz];
                for a in 0..3 {
                    if c[a] < min_c[a] {
                        min_c[a] = c[a];
                    }
                    if c[a] > max_c[a] {
                        max_c[a] = c[a];
                    }
                    sum_c[a] += c[a] as u64;
                }
                if let Some((_, front_y_rng, rear_y_rng, jaw_z_rng)) = jaw_slabs {
                    if let Some((zw0, zw1)) = jaw_z_rng {
                        let iw = c[ax_z];
                        if iw >= zw0 && iw <= zw1 {
                            let iv = c[ax_y];
                            if let Some((fv0, fv1)) = front_y_rng {
                                if iv >= fv0 && iv <= fv1 {
                                    front_voxels += 1;
                                }
                            }
                            if let Some((rv0, rv1)) = rear_y_rng {
                                if iv >= rv0 && iv <= rv1 {
                                    rear_voxels += 1;
                                }
                            }
                        }
                    }
                }
            }

            let voxel_count = comp.len();
            let mut local_min = [0.0f64; 3];
            let mut local_max = [0.0f64; 3];
            let mut spans_mm = [0.0f64; 3];
            let mut centroid_local = [0.0f64; 3];
            if voxel_count > 0 {
                for k in 0..3 {
                    let ca = frame.canon_axis[k];
                    let c0 = self.canon_idx_to_local_center(frame, k, min_c[ca]);
                    let c1 = self.canon_idx_to_local_center(frame, k, max_c[ca]);
                    let half_dv = 0.5 * self.cell_size[ca];
                    local_min[k] = c0.min(c1) - half_dv;
                    local_max[k] = c0.max(c1) + half_dv;
                    spans_mm[k] = (local_max[k] - local_min[k]).max(0.0);

                    let mean_idx = (sum_c[ca] as f64) / (voxel_count as f64);
                    let p_c = -0.5 * self.raw_dims[ca] + (mean_idx + 0.5) * self.cell_size[ca];
                    let s_off = match k {
                        0 => frame.sx_center,
                        1 => frame.sy_center,
                        _ => frame.sz_center,
                    };
                    centroid_local[k] = (frame.canon_sign[k] as f64) * p_c + s_off;
                }
            }

            summaries.push(VolumetricComponentSummary {
                voxel_count,
                volume_cm3: (voxel_count as f64) * voxel_vol_cm3,
                local_min,
                local_max,
                spans_mm,
                centroid_local,
                front_jaw_voxels: front_voxels,
                rear_jaw_voxels: rear_voxels,
                touches_front_jaw: front_voxels >= MIN_JAW_CONTACT_VOXELS,
                touches_rear_jaw: rear_voxels >= MIN_JAW_CONTACT_VOXELS,
                is_kept: keep[ci],
            });
        }

        if let Some((spec, _, _, _)) = jaw_slabs {
            let any_comp_spans_both = summaries
                .iter()
                .any(|s| s.touches_front_jaw && s.touches_rear_jaw);
            let any_front = summaries.iter().any(|s| s.touches_front_jaw);
            let any_rear = summaries.iter().any(|s| s.touches_rear_jaw);
            audit.front_jaw_lost_contact = spec.had_front_contact && !any_front;
            audit.rear_jaw_lost_contact = spec.had_rear_contact && !any_rear;
            audit.jaws_on_different_components = spec.had_front_contact
                && spec.had_rear_contact
                && any_front
                && any_rear
                && !any_comp_spans_both;
            audit.load_path_intact = if spec.had_front_contact && spec.had_rear_contact {
                any_comp_spans_both
            } else {
                !audit.front_jaw_lost_contact && !audit.rear_jaw_lost_contact
            };
        }

        for s in &summaries {
            if s.is_kept {
                continue;
            }
            let max_span = s.spans_mm[0].max(s.spans_mm[1]).max(s.spans_mm[2]);
            let is_jaw_clamped =
                jaw_spec.is_some() && (s.touches_front_jaw || s.touches_rear_jaw);
            if is_jaw_clamped && (s.volume_cm3 >= 1.5 || max_span >= 10.0) {
                audit.severed_jaw_clamped_blocks.push(s.clone());
            } else if !is_jaw_clamped
                && s.voxel_count >= 16
                && s.volume_cm3 >= 5.0
                && max_span >= 12.0
            {
                audit.chunky_loose_slugs.push(s.clone());
            }
        }

        let mut pruned = 0usize;
        if prune {
            for (ci, comp) in components.iter().enumerate() {
                if keep[ci] {
                    continue;
                }
                for &flat_u32 in comp {
                    let flat = flat_u32 as usize;
                    let iz = flat / nxy;
                    let rem = flat - iz * nxy;
                    let iy = rem / nx;
                    let ix = rem - iy * nx;
                    self.clear_voxel(ix, iy, iz, TAG_MACHINED);
                    pruned += 1;
                }
            }
        }
        (pruned, audit)
    }

    fn local_point_to_flat_idx(&self, frame: &SetupFrame3D, local: [f64; 3]) -> Option<usize> {
        let p = frame.local_to_canon(local);
        let mut idx = [0usize; 3];
        for a in 0..3 {
            let half = self.raw_dims[a] * 0.5;
            if p[a] < -half || p[a] > half {
                return None;
            }
            let i = ((p[a] + half) / self.cell_size[a]).floor() as isize;
            if i < 0 || i >= self.dims[a] as isize {
                return None;
            }
            idx[a] = i as usize;
        }
        Some(self.flat_idx(idx[0], idx[1], idx[2]))
    }

    /// Project the current 3D occupancy grid onto a setup's 2.5D `(heights, bottom_z)` heightfield
    /// so existing 3-axis collision checks (`CNC-SIM01`, `CNC-SIM03`) see the exact cumulative material envelope.
    pub fn project_to_heightfield(
        &self,
        frame: &SetupFrame3D,
        stock_min: [f64; 3],
        stock_max: [f64; 3],
        nx: usize,
        ny: usize,
        heights: &mut [f64],
        bottom_z: &mut [f64],
    ) {
        let sx = (stock_max[0] - stock_min[0]).max(1e-6);
        let sy = (stock_max[1] - stock_min[1]).max(1e-6);
        let dx = sx / (nx as f64);
        let dy = sy / (ny as f64);

        let ax_u = frame.canon_axis[0];
        let ax_v = frame.canon_axis[1];
        let ax_w = frame.canon_axis[2];
        let nw = self.dims[ax_w];
        let sign_w = frame.canon_sign[2];
        let half_w = self.raw_dims[ax_w] * 0.5;
        let dv_w = self.cell_size[ax_w];

        for iy in 0..ny {
            let cy = stock_min[1] + (iy as f64 + 0.5) * dy;
            let iv_opt = self.local_range_to_canon_indices(frame, 1, cy, cy).map(|(a, _)| a);
            let row = iy * nx;
            for ix in 0..nx {
                let cx = stock_min[0] + (ix as f64 + 0.5) * dx;
                let idx = row + ix;
                let (Some(iu), Some(iv)) = (
                    self.local_range_to_canon_indices(frame, 0, cx, cx).map(|(a, _)| a),
                    iv_opt,
                ) else {
                    heights[idx] = stock_min[2];
                    bottom_z[idx] = stock_min[2];
                    continue;
                };
                let mut c = [0usize; 3];
                c[ax_u] = iu;
                c[ax_v] = iv;
                let mut z_hi = f64::NEG_INFINITY;
                let mut z_lo = f64::INFINITY;
                for iw in 0..nw {
                    c[ax_w] = iw;
                    if self.get_occ(c[0], c[1], c[2]) {
                        let p0 = -half_w + (iw as f64) * dv_w;
                        let p1 = p0 + dv_w;
                        let (sz0, sz1) = if sign_w > 0 {
                            (p0 + frame.sz_center, p1 + frame.sz_center)
                        } else {
                            (-p1 + frame.sz_center, -p0 + frame.sz_center)
                        };
                        if sz1 > z_hi {
                            z_hi = sz1;
                        }
                        if sz0 < z_lo {
                            z_lo = sz0;
                        }
                    }
                }
                if z_hi.is_finite() && z_lo.is_finite() && z_hi > z_lo + 0.02 {
                    heights[idx] = z_hi.clamp(stock_min[2], stock_max[2]);
                    bottom_z[idx] = z_lo.clamp(stock_min[2], stock_max[2]);
                } else {
                    heights[idx] = stock_min[2];
                    bottom_z[idx] = stock_min[2];
                }
            }
        }
    }

    /// Extract a crisp, greedy-merged watertight triangle mesh + staircase-filtered sharp 90° crease
    /// edges transformed directly into Setup `S`'s local coordinates (`Mill5CadMesh` binary format).
    pub fn extract_greedy_mesh(&self, frame: &SetupFrame3D) -> Mill5CadMesh {
        let mut pos_bytes: Vec<u8> = Vec::with_capacity(64 * 1024);
        let mut norm_bytes: Vec<u8> = Vec::with_capacity(64 * 1024);
        let mut tag_bytes: Vec<u8> = Vec::with_capacity(8 * 1024);
        let mut tri_count: usize = 0;

        let half = [
            self.raw_dims[0] * 0.5,
            self.raw_dims[1] * 0.5,
            self.raw_dims[2] * 0.5,
        ];

        // 6 canonical face directions: (normal_axis, dir, u_axis, v_axis)
        let faces: [(usize, isize, usize, usize); 6] = [
            (0, 1, 1, 2),  // +X
            (0, -1, 1, 2), // -X
            (1, 1, 0, 2),  // +Y
            (1, -1, 0, 2), // -Y
            (2, 1, 0, 1),  // +Z
            (2, -1, 0, 1), // -Z
        ];

        let mut push_tri = |a: [f64; 3], b: [f64; 3], c: [f64; 3], n: [f64; 3], tag: u8| {
            let nf = [n[0] as f32, n[1] as f32, n[2] as f32];
            for v in [a, b, c] {
                pos_bytes.extend_from_slice(&(v[0] as f32).to_le_bytes());
                pos_bytes.extend_from_slice(&(v[1] as f32).to_le_bytes());
                pos_bytes.extend_from_slice(&(v[2] as f32).to_le_bytes());
                norm_bytes.extend_from_slice(&nf[0].to_le_bytes());
                norm_bytes.extend_from_slice(&nf[1].to_le_bytes());
                norm_bytes.extend_from_slice(&nf[2].to_le_bytes());
            }
            tag_bytes.push(tag);
            tri_count += 1;
        };

        for &(ax_d, dir, ax_u, ax_v) in &faces {
            let nd = self.dims[ax_d];
            let nu = self.dims[ax_u];
            let nv = self.dims[ax_v];
            let mut n_canon = [0.0f64; 3];
            n_canon[ax_d] = dir as f64;
            let n_local = frame.canon_dir_to_local(n_canon);

            let mut mask = vec![0u8; nu * nv];

            for d in 0..nd {
                // Fill exposed face mask for slice `d`: 0 = hidden, 1..=4 = (tag + 1)
                let nb_d = d as isize + dir;
                let out_of_bounds = nb_d < 0 || nb_d >= nd as isize;
                let mut any_exposed = false;
                let mut c = [0usize; 3];
                c[ax_d] = d;
                for iv in 0..nv {
                    c[ax_v] = iv;
                    let row = iv * nu;
                    for iu in 0..nu {
                        c[ax_u] = iu;
                        if !self.get_occ(c[0], c[1], c[2]) {
                            mask[row + iu] = 0;
                            continue;
                        }
                        if out_of_bounds {
                            mask[row + iu] = TAG_STOCK + 1;
                            any_exposed = true;
                        } else {
                            let mut nb = c;
                            nb[ax_d] = nb_d as usize;
                            if !self.get_occ(nb[0], nb[1], nb[2]) {
                                let t = self.get_void_tag(nb[0], nb[1], nb[2]);
                                mask[row + iu] = t + 1;
                                any_exposed = true;
                            } else {
                                mask[row + iu] = 0;
                            }
                        }
                    }
                }
                if !any_exposed {
                    continue;
                }

                let plane_p =
                    -half[ax_d] + ((if dir > 0 { d + 1 } else { d }) as f64) * self.cell_size[ax_d];

                // 2D greedy rectangle merging on `mask`
                for iv in 0..nv {
                    let mut iu = 0;
                    while iu < nu {
                        let val = mask[iv * nu + iu];
                        if val == 0 {
                            iu += 1;
                            continue;
                        }
                        let mut w = 1usize;
                        while iu + w < nu && mask[iv * nu + iu + w] == val {
                            w += 1;
                        }
                        let mut h = 1usize;
                        'grow_h: while iv + h < nv {
                            let r_off = (iv + h) * nu + iu;
                            for k in 0..w {
                                if mask[r_off + k] != val {
                                    break 'grow_h;
                                }
                            }
                            h += 1;
                        }
                        for dv_i in 0..h {
                            let r_off = (iv + dv_i) * nu + iu;
                            for k in 0..w {
                                mask[r_off + k] = 0;
                            }
                        }

                        let u0 = -half[ax_u] + (iu as f64) * self.cell_size[ax_u];
                        let u1 = -half[ax_u] + ((iu + w) as f64) * self.cell_size[ax_u];
                        let v0 = -half[ax_v] + (iv as f64) * self.cell_size[ax_v];
                        let v1 = -half[ax_v] + ((iv + h) as f64) * self.cell_size[ax_v];

                        let make_pt = |u: f64, v: f64| -> [f64; 3] {
                            let mut p = [0.0; 3];
                            p[ax_d] = plane_p;
                            p[ax_u] = u;
                            p[ax_v] = v;
                            frame.canon_to_local(p)
                        };

                        let p00 = make_pt(u0, v0);
                        let p10 = make_pt(u1, v0);
                        let p11 = make_pt(u1, v1);
                        let p01 = make_pt(u0, v1);

                        // Verified CCW outward winding for each canonical face (preserved by det=+1 R_S^T):
                        // +X, -Y, +Z => (p00, p10, p11, p01)
                        // -X, +Y, -Z => (p00, p01, p11, p10)
                        let flip_winding = matches!((ax_d, dir), (0, -1) | (1, 1) | (2, -1));
                        let tag = val - 1;
                        if flip_winding {
                            push_tri(p00, p01, p11, n_local, tag);
                            push_tri(p00, p11, p10, n_local, tag);
                        } else {
                            push_tri(p00, p10, p11, n_local, tag);
                            push_tri(p00, p11, p01, n_local, tag);
                        }

                        iu += w;
                    }
                }
            }
        }

        // Extract staircase-filtered sharp 90° crease edges along all 3 canonical axes
        let (edge_bytes, edge_count) = self.extract_crease_edges(frame);

        Mill5CadMesh {
            tri_count,
            edge_count,
            pos_f32_b64: encode_voxels_bitpacked_b64(&pos_bytes),
            norm_f32_b64: encode_voxels_bitpacked_b64(&norm_bytes),
            tag_u8_b64: encode_voxels_bitpacked_b64(&tag_bytes),
            edges_f32_b64: encode_voxels_bitpacked_b64(&edge_bytes),
        }
    }

    fn extract_crease_edges(&self, frame: &SetupFrame3D) -> (Vec<u8>, usize) {
        let mut edge_bytes: Vec<u8> = Vec::with_capacity(16 * 1024);
        let mut edge_count: usize = 0;
        let half = [
            self.raw_dims[0] * 0.5,
            self.raw_dims[1] * 0.5,
            self.raw_dims[2] * 0.5,
        ];

        // Edge class around grid line (ip, iq) at slice k:
        // 0 = none/flat, 1 = convex (1 of 4 solid), 2 = concave (3 of 4 solid), 3 = diagonal (2 opp)
        let edge_class = |ax_e: usize, ax_p: usize, ax_q: usize, k: usize, ip: isize, iq: isize| -> u8 {
            let sample = |dp: isize, dq: isize| -> u8 {
                let mut c = [0isize; 3];
                c[ax_e] = k as isize;
                c[ax_p] = ip + dp;
                c[ax_q] = iq + dq;
                if self.get_occ_checked(c[0], c[1], c[2]) {
                    1
                } else {
                    0
                }
            };
            let v00 = sample(-1, -1);
            let v10 = sample(0, -1);
            let v01 = sample(-1, 0);
            let v11 = sample(0, 0);
            let sum = v00 + v10 + v01 + v11;
            match sum {
                1 => 1,
                3 => 2,
                2 if v00 == v11 => 3,
                _ => 0,
            }
        };

        let axes: [(usize, usize, usize); 3] = [(0, 1, 2), (1, 0, 2), (2, 0, 1)];
        for &(ax_e, ax_p, ax_q) in &axes {
            let ne = self.dims[ax_e];
            let np = self.dims[ax_p] + 1;
            let nq = self.dims[ax_q] + 1;
            // Precompute edge_class per slice k for fast staircase-neighbor check
            let mut slice_cls = vec![0u8; np * nq];
            let mut active = vec![false; np * nq];
            let mut run_start = vec![0usize; np * nq];

            let mut flush_seg = |ip: usize, iq: usize, k0: usize, k1: usize| {
                if k1 <= k0 {
                    return;
                }
                let mut p0 = [0.0; 3];
                p0[ax_p] = -half[ax_p] + (ip as f64) * self.cell_size[ax_p];
                p0[ax_q] = -half[ax_q] + (iq as f64) * self.cell_size[ax_q];
                let mut p1 = p0;
                p0[ax_e] = -half[ax_e] + (k0 as f64) * self.cell_size[ax_e];
                p1[ax_e] = -half[ax_e] + (k1 as f64) * self.cell_size[ax_e];
                let l0 = frame.canon_to_local(p0);
                let l1 = frame.canon_to_local(p1);
                for v in [l0, l1] {
                    edge_bytes.extend_from_slice(&(v[0] as f32).to_le_bytes());
                    edge_bytes.extend_from_slice(&(v[1] as f32).to_le_bytes());
                    edge_bytes.extend_from_slice(&(v[2] as f32).to_le_bytes());
                }
                edge_count += 1;
            };

            for k in 0..ne {
                for iq in 0..nq {
                    let row = iq * np;
                    for ip in 0..np {
                        slice_cls[row + ip] =
                            edge_class(ax_e, ax_p, ax_q, k, ip as isize, iq as isize);
                    }
                }
                for iq in 0..nq {
                    let row = iq * np;
                    for ip in 0..np {
                        let idx = row + ip;
                        let cls = slice_cls[idx];
                        let mut keep = cls != 0;
                        if keep && (cls == 1 || cls == 2) {
                            // Filter 1-voxel staircase rungs on curved holes & diagonal slopes:
                            // if an immediate perpendicular neighbor has the opposite crease polarity, skip.
                            let opp = if cls == 1 { 2 } else { 1 };
                            let adj_opp = (ip > 0 && slice_cls[idx - 1] == opp)
                                || (ip + 1 < np && slice_cls[idx + 1] == opp)
                                || (iq > 0 && slice_cls[idx - np] == opp)
                                || (iq + 1 < nq && slice_cls[idx + np] == opp);
                            if adj_opp {
                                keep = false;
                            }
                        }
                        if keep {
                            if !active[idx] {
                                active[idx] = true;
                                run_start[idx] = k;
                            }
                        } else if active[idx] {
                            flush_seg(ip, iq, run_start[idx], k);
                            active[idx] = false;
                        }
                    }
                }
            }
            for iq in 0..nq {
                let row = iq * np;
                for ip in 0..np {
                    let idx = row + ip;
                    if active[idx] {
                        flush_seg(ip, iq, run_start[idx], ne);
                    }
                }
            }
        }

        (edge_bytes, edge_count)
    }
}

fn point_in_poly_tuples(x: f64, y: f64, pts: &[(f64, f64)]) -> bool {
    if pts.len() < 3 {
        return false;
    }
    let mut inside = false;
    let n = pts.len();
    let mut j = n - 1;
    for i in 0..n {
        let (xi, yi) = pts[i];
        let (xj, yj) = pts[j];
        let denom = yj - yi;
        if ((yi > y) != (yj > y)) && denom.abs() > 1e-12 {
            let x_int = (xj - xi) * (y - yi) / denom + xi;
            if x < x_int {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

fn point_in_poly_arrays(x: f64, y: f64, pts: &[[f64; 2]]) -> bool {
    if pts.len() < 3 {
        return false;
    }
    let mut inside = false;
    let n = pts.len();
    let mut j = n - 1;
    for i in 0..n {
        let (xi, yi) = (pts[i][0], pts[i][1]);
        let (xj, yj) = (pts[j][0], pts[j][1]);
        let denom = yj - yi;
        if ((yi > y) != (yj > y)) && denom.abs() > 1e-12 {
            let x_int = (xj - xi) * (y - yi) / denom + xi;
            if x < x_int {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

fn dist_sq_point_to_seg(px: f64, py: f64, ax: f64, ay: f64, bx: f64, by: f64) -> f64 {
    let dx = bx - ax;
    let dy = by - ay;
    let len2 = dx * dx + dy * dy;
    let t = if len2 > 1e-12 {
        (((px - ax) * dx + (py - ay) * dy) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let qx = ax + t * dx;
    let qy = ay + t * dy;
    let ex = px - qx;
    let ey = py - qy;
    ex * ex + ey * ey
}

fn point_in_cad_contour_inflated(
    x: f64,
    y: f64,
    contour: &crate::simulate::CadContour2D,
    wall_alw: f64,
) -> bool {
    match contour {
        crate::simulate::CadContour2D::Rect {
            cx,
            cy,
            w,
            h,
            corner_rad,
        } => {
            let hw = (w * 0.5 + wall_alw).max(0.0);
            let hh = (h * 0.5 + wall_alw).max(0.0);
            let dx = (x - cx).abs();
            let dy = (y - cy).abs();
            if dx > hw + 1e-6 || dy > hh + 1e-6 {
                return false;
            }
            let cr = if *corner_rad > 1e-6 {
                (*corner_rad + wall_alw).min(hw).min(hh)
            } else {
                0.0
            };
            if cr > 1e-6 && dx > hw - cr && dy > hh - cr {
                let cx_c = dx - (hw - cr);
                let cy_c = dy - (hh - cr);
                return cx_c * cx_c + cy_c * cy_c <= (cr + 1e-6) * (cr + 1e-6);
            }
            true
        }
        crate::simulate::CadContour2D::Circle { cx, cy, dia } => {
            let r = (dia * 0.5 + wall_alw).max(0.0) + 1e-6;
            let dx = x - cx;
            let dy = y - cy;
            dx * dx + dy * dy <= r * r
        }
        crate::simulate::CadContour2D::Polygon { pts } => {
            if point_in_poly_arrays(x, y, pts) {
                return true;
            }
            if wall_alw > 1e-6 && pts.len() >= 2 {
                let r2 = (wall_alw + 1e-6) * (wall_alw + 1e-6);
                let n = pts.len();
                for i in 0..n {
                    let a = pts[i];
                    let b = pts[(i + 1) % n];
                    if dist_sq_point_to_seg(x, y, a[0], a[1], b[0], b[1]) <= r2 {
                        return true;
                    }
                }
            }
            false
        }
    }
}

/// Determine the 2-bit surface material tag (`TAG_MACHINED`, `TAG_HOLE`, `TAG_CHAMFER`) for a cutting move.
pub fn move_cut_tag(move_kind: &str, op_kind: &str, tool_type: &str) -> u8 {
    if matches!(tool_type, "chamfer_mill" | "countersink" | "engraver")
        || matches!(op_kind, "chamfer" | "engrave")
    {
        TAG_CHAMFER
    } else if matches!(move_kind, "cycle_drill" | "cycle_peck" | "cycle_tap")
        || matches!(
            tool_type,
            "twist_drill" | "spot_drill" | "center_drill" | "tap" | "thread_mill" | "reamer" | "boring_bar"
        )
    {
        TAG_HOLE
    } else {
        TAG_MACHINED
    }
}

fn arc_center_sweep(
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    i_opt: Option<f64>,
    j_opt: Option<f64>,
    r_opt: Option<f64>,
    cw: bool,
) -> Option<(f64, f64, f64, f64)> {
    let (cx, cy) = if i_opt.is_some() || j_opt.is_some() {
        (x0 + i_opt.unwrap_or(0.0), y0 + j_opt.unwrap_or(0.0))
    } else if let Some(r_raw) = r_opt {
        let dx = x1 - x0;
        let dy = y1 - y0;
        let chord = dx.hypot(dy);
        if chord < 1e-5 {
            return None;
        }
        let r_abs = r_raw.abs().max(chord * 0.5);
        let h = (r_abs * r_abs - 0.25 * chord * chord).max(0.0).sqrt();
        let left_c = (!cw && r_raw > 0.0) || (cw && r_raw < 0.0);
        let sign = if left_c { 1.0 } else { -1.0 };
        (
            0.5 * (x0 + x1) - sign * (dy / chord) * h,
            0.5 * (y0 + y1) + sign * (dx / chord) * h,
        )
    } else {
        return None;
    };
    let a0 = (y0 - cy).atan2(x0 - cx);
    let a1 = (y1 - cy).atan2(x1 - cx);
    let mut d = a1 - a0;
    if (x1 - x0).hypot(y1 - y0) < 1e-4 {
        d = if cw { -std::f64::consts::TAU } else { std::f64::consts::TAU };
    } else if cw {
        while d >= -1e-6 {
            d -= std::f64::consts::TAU;
        }
    } else {
        while d <= 1e-6 {
            d += std::f64::consts::TAU;
        }
    }
    Some((cx, cy, a0, d))
}
