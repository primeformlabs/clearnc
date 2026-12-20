//! Pure-Rust Unified 3D Volumetric + 3D Boolean CAD Solid Mill-Turn Simulator
//! for Mazak INTEGREX i-200ST (`flavor: mill_turn`, `kinematics: "integrex_mill_turn_bc"`).
//!
//! - Horizontal-Z spindle coordinate convention:
//!   - `Z = 0` at finished front face (`-Z` toward Main 3-Jaw Chuck, `+Z` toward Sub-Spindle)
//!   - `+X` radial UP toward upper B-axis swivel milling/turning head; `+Y` right-handed cross axis
//!   - `B = 0°` axial toward Main Chuck (`w = [0, 0, +1]`), `B = 90°` radial onto OD (`w = [+1, 0, 0]`),
//!     `B = 45°` angled port (`w = [+0.707, 0, +0.707]`), `B = 180°` axial toward Sub-Spindle (`w = [0, 0, -1]`)
//! - Unified 3D bit-packed voxel grid carved by BOTH axisymmetric turning ops (OD, face, chamfer,
//!   fillet, groove, thread, bore, drill, part-off, sub-spindle Op 2 back-working) AND 3+2 B/C
//!   milling ops (flats, pockets, slots, cross-holes, 45° angled ports, front bolt circles).
//! - True 3D Boolean CAD Solid (`Mill5CadModel`): revolves the exact simplified OD/ID turning
//!   profile into a watertight 3D solid of revolution, then boolean-subtracts every B/C milled
//!   feature via `cad_csg3d` with crisp dark CAD crease edges.
//! - Full collision detection surfaced into `ValidationReport`:
//!   - `CNC-SIM01`: Rapid (`G00`) collision into uncut bar stock / 3D workpiece
//!   - `CNC-SIM02`: Tool / stepped holder collision with Main Chuck jaws or Sub-Spindle Chuck jaws
//!   - `CNC-SIM03`: Boring bar min_bore/max_reach, groove depth, or milling shank/holder vs stock
//!   - `CNC-SIM04`: Illegal axial plunge into uncut 3D stock by a non-center-cutting live-milling tool
//!   - `CNC-SIM05`: Unplanned cutting engagement spike (`actual_ae * actual_ap > 1.6x` planned, live milling)

use std::collections::{BTreeMap, HashMap, HashSet};
use std::f64::consts::TAU;

use crate::cad_csg3d::{
    apply_cad5_event, decode_cad5_event, Cad5Event, CsgPoly, CsgSolid, Mill5CadModel,
    Mill5CadStepMesh, TAG_HOLE, TAG_MACHINED, TAG_STOCK,
};
use crate::expander::{EvalVal, ExpandedProgram, ExpandedSetup};
use crate::motion::{MotionPlan, Move, SetupMotion};
use crate::simulate::{
    SetupSimulation, SimCollision, SimModalTracker, SimResolution, SimSegment, SimToolInfo, SimulationResult,
};
use crate::simulate_mill5::{
    build_planned_engagement_maps, encode_voxels_bitpacked_b64, evaluate_sim04_illegal_plunge,
    evaluate_sim05_engagement_spike, CarveStats3D, Mill5FixtureInfo, Mill5SimData,
    Mill5StepSnapshot, Mill5WorkPlaneInfo,
};
use crate::units::Dimension;

// ============================================================================
// 3D MATH & HELPERS
// ============================================================================

#[inline]
fn r2(v: f64) -> f64 {
    let x = (v * 100.0).round() / 100.0;
    if x == 0.0 { 0.0 } else { x }
}

#[inline]
fn r4(v: f64) -> f64 {
    let x = (v * 10_000.0).round() / 10_000.0;
    if x == 0.0 { 0.0 } else { x }
}

#[inline]
fn v_add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
fn v_sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
fn v_scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

#[inline]
fn v_dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn v_cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
fn v_len(a: [f64; 3]) -> f64 {
    v_dot(a, a).sqrt()
}

#[inline]
fn v_norm(a: [f64; 3]) -> [f64; 3] {
    let l = v_len(a);
    if l > 1e-12 {
        [a[0] / l, a[1] / l, a[2] / l]
    } else {
        [1.0, 0.0, 0.0]
    }
}

#[inline]
fn v_lerp(a: [f64; 3], b: [f64; 3], t: f64) -> [f64; 3] {
    [
        a[0] + (b[0] - a[0]) * t,
        a[1] + (b[1] - a[1]) * t,
        a[2] + (b[2] - a[2]) * t,
    ]
}

#[inline]
fn ortho_basis(n: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let ref_v = if n[2].abs() < 0.9 {
        [0.0, 0.0, 1.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    let u = v_norm(v_cross(ref_v, n));
    let v = v_cross(n, u);
    (u, v)
}

fn q_val(v: Option<&EvalVal>, dims: &[Dimension]) -> Option<f64> {
    let q = v?.as_qty()?;
    if dims.is_empty() || dims.contains(&q.dimension) {
        Some(q.value)
    } else {
        None
    }
}

fn meta_vec3(meta: &serde_json::Value, key: &str) -> Option<[f64; 3]> {
    let arr = meta.get(key)?.as_array()?;
    if arr.len() != 3 {
        return None;
    }
    Some([arr[0].as_f64()?, arr[1].as_f64()?, arr[2].as_f64()?])
}

/// Evaluate exact circular arc radius `r(z)` for a lathe `arc_cw`/`arc_ccw` fillet/blend between `(r0, z0)` and `(r1, z1)`.
fn eval_lathe_arc_radius_at_z(
    z: f64,
    r0: f64,
    z0: f64,
    r1: f64,
    z1: f64,
    arc_rad: f64,
    is_cw: bool,
) -> f64 {
    let dz = z1 - z0;
    let dr = r1 - r0;
    let chord = dz.hypot(dr);
    if chord < 1e-6 || arc_rad < chord * 0.5 - 1e-4 {
        let t = if dz.abs() > 1e-6 {
            ((z - z0) / dz).clamp(0.0, 1.0)
        } else {
            0.5
        };
        return r0 + dr * t;
    }
    let rad = arc_rad.max(chord * 0.5);
    let mx = 0.5 * (z0 + z1);
    let my = 0.5 * (r0 + r1);
    let h = (rad * rad - (0.5 * chord).powi(2)).max(0.0).sqrt();
    // Perpendicular unit vector in (Z, R) plane
    let nx = -dr / chord;
    let ny = dz / chord;
    let sign = if is_cw { -1.0 } else { 1.0 };
    let cz = mx + sign * h * nx;
    let cr = my + sign * h * ny;
    let d = (z - cz).abs();
    if d >= rad {
        let t = ((z - z0) / dz.max(1e-6)).clamp(0.0, 1.0);
        return r0 + dr * t;
    }
    let root = (rad * rad - d * d).max(0.0).sqrt();
    let cand1 = cr + root;
    let cand2 = cr - root;
    let mid_r = 0.5 * (r0 + r1);
    if (cand1 - mid_r).abs() <= (cand2 - mid_r).abs() {
        cand1.max(0.0)
    } else {
        cand2.max(0.0)
    }
}

// ============================================================================
// TOOL ASSEMBLY & TIP SHAPE FOR B/C MILLING
// ============================================================================

#[derive(Debug, Clone, Copy)]
enum TipShapeMt {
    Flat,
    Cone { half_tan: f64, tip_rad: f64 },
    CenterDrill { pilot_r: f64, pilot_len: f64, cs_half_tan: f64 },
    Ball { radius: f64 },
}

impl TipShapeMt {
    fn from_tool(tf: Option<&HashMap<String, EvalVal>>, info: Option<&SimToolInfo>, tool_r: f64) -> Self {
        let ttype = tf
            .and_then(|m| m.get("type"))
            .and_then(EvalVal::as_str)
            .or_else(|| info.map(|i| i.tool_type.as_str()))
            .unwrap_or("");
        match ttype {
            "twist_drill" => {
                let angle_deg = tf
                    .and_then(|m| q_val(m.get("angle"), &[Dimension::Angle]))
                    .unwrap_or(118.0)
                    .clamp(10.0, 179.0);
                Self::Cone {
                    half_tan: (angle_deg * 0.5).to_radians().tan(),
                    tip_rad: 0.0,
                }
            }
            "spot_drill" | "countersink" | "chamfer_mill" => {
                let tip_rad = tf
                    .and_then(|m| q_val(m.get("tip_rad"), &[Dimension::Length]))
                    .unwrap_or(0.0);
                let angle_deg = tf
                    .and_then(|m| q_val(m.get("angle"), &[Dimension::Angle]))
                    .unwrap_or(90.0)
                    .clamp(10.0, 179.0);
                Self::Cone {
                    half_tan: (angle_deg * 0.5).to_radians().tan(),
                    tip_rad,
                }
            }
            "center_drill" => {
                let pilot_dia = tf
                    .and_then(|m| q_val(m.get("dia"), &[Dimension::Length, Dimension::Diameter]))
                    .unwrap_or(3.15);
                let pilot_r = (pilot_dia * 0.5).max(0.25);
                let pilot_len = tf
                    .and_then(|m| q_val(m.get("pilot_len"), &[Dimension::Length]))
                    .unwrap_or(pilot_dia)
                    .max(pilot_r / 1.664_279_482);
                let angle_deg = tf
                    .and_then(|m| q_val(m.get("angle"), &[Dimension::Angle]))
                    .unwrap_or(60.0)
                    .clamp(10.0, 179.0);
                Self::CenterDrill {
                    pilot_r,
                    pilot_len,
                    cs_half_tan: (angle_deg * 0.5).to_radians().tan(),
                }
            }
            "ball_end_mill" => Self::Ball { radius: tool_r },
            _ => Self::Flat,
        }
    }

    #[inline]
    fn h_at_radius(self, r: f64) -> f64 {
        match self {
            Self::Flat => 0.0,
            Self::Cone { half_tan, tip_rad } => (r - tip_rad).max(0.0) / half_tan.max(1e-4),
            Self::CenterDrill { pilot_r, pilot_len, cs_half_tan } => {
                if r <= pilot_r {
                    r / 1.664_279_482
                } else {
                    pilot_len + (r - pilot_r) / cs_half_tan.max(1e-4)
                }
            }
            Self::Ball { radius } => {
                let rad = radius.max(0.1);
                let d = r.min(rad);
                rad - (rad * rad - d * d).max(0.0).sqrt()
            }
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct ToolAssemblyMt {
    radius: f64,
    shank_radius: f64,
    flute_len: f64,
    reach: f64,
    holder_radius: f64,
    holder_len: f64,
    tip_shape: TipShapeMt,
}

impl ToolAssemblyMt {
    fn from_program(prog: &ExpandedProgram, tools: &BTreeMap<String, SimToolInfo>, tool_name: Option<&str>) -> Self {
        let tf = tool_name.and_then(|n| prog.tools.get(n));
        let info = tool_name.and_then(|n| tools.get(n));

        let dia = tf
            .and_then(|m| {
                q_val(m.get("dia"), &[Dimension::Length, Dimension::Diameter])
                    .or_else(|| q_val(m.get("stylus_dia"), &[Dimension::Length, Dimension::Diameter]))
                    .or_else(|| q_val(m.get("tip_dia"), &[Dimension::Length, Dimension::Diameter]))
            })
            .or_else(|| info.and_then(|i| i.dia_mm))
            .unwrap_or(10.0)
            .max(1.0);
        let radius = dia / 2.0;

        let shank_dia = tf
            .and_then(|m| q_val(m.get("shank_dia"), &[Dimension::Length, Dimension::Diameter]))
            .or_else(|| info.and_then(|i| i.shank_dia_mm))
            .unwrap_or(dia)
            .max(1.0);
        let shank_radius = shank_dia / 2.0;

        let flute_len = tf
            .and_then(|m| q_val(m.get("flute_len"), &[Dimension::Length]))
            .or_else(|| info.and_then(|i| i.flute_len_mm))
            .unwrap_or_else(|| (dia * 2.5).clamp(14.0, 45.0))
            .max(2.0);

        let holder_len = tf
            .and_then(|m| q_val(m.get("holder_len"), &[Dimension::Length]))
            .or_else(|| info.and_then(|i| i.holder_len_mm))
            .unwrap_or(45.0)
            .max(10.0);

        let gauge_len = tf
            .and_then(|m| q_val(m.get("gauge_len"), &[Dimension::Length]))
            .or_else(|| info.and_then(|i| i.gauge_len_mm));

        let reach = tf
            .and_then(|m| {
                q_val(m.get("reach"), &[Dimension::Length])
                    .or_else(|| q_val(m.get("max_depth"), &[Dimension::Length]))
                    .or_else(|| q_val(m.get("max_reach"), &[Dimension::Length]))
            })
            .or_else(|| info.and_then(|i| i.reach_mm))
            .or_else(|| gauge_len.map(|g| (g - holder_len).max(flute_len + 4.0)))
            .unwrap_or_else(|| (flute_len + 14.0).max(28.0))
            .max(flute_len);

        let holder_dia = tf
            .and_then(|m| q_val(m.get("holder_dia"), &[Dimension::Length, Dimension::Diameter]))
            .or_else(|| info.and_then(|i| i.holder_dia_mm))
            .unwrap_or_else(|| (dia * 2.8).clamp(32.0, 52.0))
            .max(shank_dia);
        let holder_radius = holder_dia / 2.0;

        Self {
            radius,
            shank_radius,
            flute_len,
            reach,
            holder_radius,
            holder_len,
            tip_shape: TipShapeMt::from_tool(tf, info, radius),
        }
    }
}

// ============================================================================
// UNIFIED 3D HORIZONTAL-Z VOXEL GRID
// ============================================================================

struct MtVoxelGrid {
    stock_min: [f64; 3],
    stock_max: [f64; 3],
    nx: usize,
    ny: usize,
    nz: usize,
    dx: f64,
    dy: f64,
    dz: f64,
    inv_dx: f64,
    inv_dy: f64,
    inv_dz: f64,
    cell_max: f64,
    bits: Vec<u8>,
}

impl MtVoxelGrid {
    fn new(stock_min: [f64; 3], stock_max: [f64; 3], res: SimResolution) -> Self {
        let max_n = match res {
            SimResolution::Standard => 48,
            SimResolution::High => 64,
            SimResolution::Ultra => 80,
        };
        let sx = (stock_max[0] - stock_min[0]).max(1.0);
        let sy = (stock_max[1] - stock_min[1]).max(1.0);
        let sz = (stock_max[2] - stock_min[2]).max(1.0);
        let max_span = sx.max(sy).max(sz);
        let target_cell = max_span / (max_n as f64);

        let nx = ((sx / target_cell).round() as usize).clamp(16, max_n);
        let ny = ((sy / target_cell).round() as usize).clamp(16, max_n);
        let nz = ((sz / target_cell).round() as usize).clamp(16, max_n);

        let dx = sx / (nx as f64);
        let dy = sy / (ny as f64);
        let dz = sz / (nz as f64);
        let total = nx * ny * nz;

        Self {
            stock_min,
            stock_max,
            nx,
            ny,
            nz,
            dx,
            dy,
            dz,
            inv_dx: 1.0 / dx,
            inv_dy: 1.0 / dy,
            inv_dz: 1.0 / dz,
            cell_max: dx.max(dy).max(dz),
            bits: vec![0u8; total.div_ceil(8)],
        }
    }

    #[inline]
    fn idx(&self, ix: usize, iy: usize, iz: usize) -> usize {
        (iz * self.ny + iy) * self.nx + ix
    }

    #[inline]
    fn get_idx(&self, idx: usize) -> bool {
        (self.bits[idx >> 3] & (1u8 << (idx & 7))) != 0
    }

    #[inline]
    fn set_idx(&mut self, idx: usize) {
        self.bits[idx >> 3] |= 1u8 << (idx & 7);
    }

    #[inline]
    fn clear_idx(&mut self, idx: usize) {
        self.bits[idx >> 3] &= !(1u8 << (idx & 7));
    }

    fn fill_horizontal_bar(&mut self, r_out: f64, r_in: f64, hex_flat_r: Option<f64>) {
        let ro2 = r_out * r_out + 1e-6;
        let ri2 = if r_in > 0.05 {
            (r_in * r_in - 1e-6).max(0.0)
        } else {
            0.0
        };
        for iz in 0..self.nz {
            let z_off = iz * self.ny * self.nx;
            for iy in 0..self.ny {
                let cy = self.stock_min[1] + (iy as f64 + 0.5) * self.dy;
                let yz_off = z_off + iy * self.nx;
                for ix in 0..self.nx {
                    let cx = self.stock_min[0] + (ix as f64 + 0.5) * self.dx;
                    let r2 = cx * cx + cy * cy;
                    let inside_outer = if let Some(rf) = hex_flat_r {
                        let r = r2.sqrt();
                        let rh = crate::turning_geom::hex_radius_at_angle(cy.atan2(cx), rf);
                        r <= r_out.min(rh) + 1e-4
                    } else {
                        r2 <= ro2
                    };
                    if inside_outer && (r_in <= 0.05 || r2 >= ri2) {
                        self.set_idx(yz_off + ix);
                    }
                }
            }
        }
    }

    fn encode_b64(&self) -> String {
        encode_voxels_bitpacked_b64(&self.bits)
    }

    #[inline]
    fn is_point_occupied(&self, p: [f64; 3]) -> bool {
        if p[0] < self.stock_min[0]
            || p[0] >= self.stock_max[0]
            || p[1] < self.stock_min[1]
            || p[1] >= self.stock_max[1]
            || p[2] < self.stock_min[2]
            || p[2] >= self.stock_max[2]
        {
            return false;
        }
        let ix = ((p[0] - self.stock_min[0]) * self.inv_dx).floor() as isize;
        let iy = ((p[1] - self.stock_min[1]) * self.inv_dy).floor() as isize;
        let iz = ((p[2] - self.stock_min[2]) * self.inv_dz).floor() as isize;
        if ix < 0
            || iy < 0
            || iz < 0
            || ix >= self.nx as isize
            || iy >= self.ny as isize
            || iz >= self.nz as isize
        {
            return false;
        }
        self.get_idx(self.idx(ix as usize, iy as usize, iz as usize))
    }

    /// Axisymmetric OD turning carve over `z in [za..zb]` clearing voxels outside radius `r_fn(z)`.
    fn carve_turn_od<F: Fn(f64) -> f64>(&mut self, za: f64, zb: f64, r_fn: F) {
        let iz0 = (((za - 0.05 - self.stock_min[2]) * self.inv_dz).floor() as isize).max(0) as usize;
        let iz1 = (((zb + 0.05 - self.stock_min[2]) * self.inv_dz).ceil() as isize)
            .min((self.nz - 1) as isize);
        if iz1 < iz0 as isize {
            return;
        }
        for iz in iz0..=(iz1 as usize) {
            let cz = self.stock_min[2] + (iz as f64 + 0.5) * self.dz;
            if cz < za - 0.05 || cz > zb + 0.05 {
                continue;
            }
            let r_lim = (r_fn(cz) - 0.02).max(0.0);
            let r_lim2 = r_lim * r_lim;
            let z_off = iz * self.ny * self.nx;
            for iy in 0..self.ny {
                let cy = self.stock_min[1] + (iy as f64 + 0.5) * self.dy;
                let yz_off = z_off + iy * self.nx;
                for ix in 0..self.nx {
                    let idx = yz_off + ix;
                    if !self.get_idx(idx) {
                        continue;
                    }
                    let cx = self.stock_min[0] + (ix as f64 + 0.5) * self.dx;
                    if cx * cx + cy * cy > r_lim2 {
                        self.clear_idx(idx);
                    }
                }
            }
        }
    }

    /// Axisymmetric ID bore/drill carve over `z in [za..zb]` clearing voxels inside radius `r_fn(z)`.
    fn carve_turn_id<F: Fn(f64) -> f64>(&mut self, za: f64, zb: f64, r_fn: F) {
        let iz0 = (((za - 0.05 - self.stock_min[2]) * self.inv_dz).floor() as isize).max(0) as usize;
        let iz1 = (((zb + 0.05 - self.stock_min[2]) * self.inv_dz).ceil() as isize)
            .min((self.nz - 1) as isize);
        if iz1 < iz0 as isize {
            return;
        }
        for iz in iz0..=(iz1 as usize) {
            let cz = self.stock_min[2] + (iz as f64 + 0.5) * self.dz;
            if cz < za - 0.05 || cz > zb + 0.05 {
                continue;
            }
            let r_lim = (r_fn(cz) + 0.05).max(0.0);
            let r_lim2 = r_lim * r_lim;
            let z_off = iz * self.ny * self.nx;
            for iy in 0..self.ny {
                let cy = self.stock_min[1] + (iy as f64 + 0.5) * self.dy;
                let yz_off = z_off + iy * self.nx;
                for ix in 0..self.nx {
                    let idx = yz_off + ix;
                    if !self.get_idx(idx) {
                        continue;
                    }
                    let cx = self.stock_min[0] + (ix as f64 + 0.5) * self.dx;
                    if cx * cx + cy * cy <= r_lim2 {
                        self.clear_idx(idx);
                    }
                }
            }
        }
    }

    /// Clear all voxels beyond a facing / parting Z plane (`clear_above == true` clears `z > z_cut`).
    fn clear_beyond_z(&mut self, z_cut: f64, clear_above: bool) {
        for iz in 0..self.nz {
            let cz = self.stock_min[2] + (iz as f64 + 0.5) * self.dz;
            let hit = if clear_above {
                cz > z_cut + 0.05
            } else {
                cz < z_cut - 0.05
            };
            if !hit {
                continue;
            }
            let z_off = iz * self.ny * self.nx;
            for iy in 0..self.ny {
                let yz_off = z_off + iy * self.nx;
                for ix in 0..self.nx {
                    self.clear_idx(yz_off + ix);
                }
            }
        }
    }

    #[inline]
    fn clamp_aabb(&self, bmin: [f64; 3], bmax: [f64; 3]) -> Option<([usize; 3], [usize; 3])> {
        if bmax[0] < self.stock_min[0]
            || bmin[0] > self.stock_max[0]
            || bmax[1] < self.stock_min[1]
            || bmin[1] > self.stock_max[1]
            || bmax[2] < self.stock_min[2]
            || bmin[2] > self.stock_max[2]
        {
            return None;
        }
        let ix0 = (((bmin[0] - self.stock_min[0]) * self.inv_dx).floor() as isize).max(0) as usize;
        let ix1 = (((bmax[0] - self.stock_min[0]) * self.inv_dx).ceil() as isize)
            .min((self.nx - 1) as isize);
        let iy0 = (((bmin[1] - self.stock_min[1]) * self.inv_dy).floor() as isize).max(0) as usize;
        let iy1 = (((bmax[1] - self.stock_min[1]) * self.inv_dy).ceil() as isize)
            .min((self.ny - 1) as isize);
        let iz0 = (((bmin[2] - self.stock_min[2]) * self.inv_dz).floor() as isize).max(0) as usize;
        let iz1 = (((bmax[2] - self.stock_min[2]) * self.inv_dz).ceil() as isize)
            .min((self.nz - 1) as isize);
        if ix1 < ix0 as isize || iy1 < iy0 as isize || iz1 < iz0 as isize {
            return None;
        }
        Some(([ix0, iy0, iz0], [ix1 as usize, iy1 as usize, iz1 as usize]))
    }

    fn carve_fixed_axis_segment(
        &mut self,
        p0: [f64; 3],
        p1: [f64; 3],
        u: [f64; 3],
        tool_r: f64,
        flute_len: f64,
        tip_shape: TipShapeMt,
    ) -> CarveStats3D {
        let mut stats = CarveStats3D::default();
        let eff_r = tool_r + 0.06;
        let eff_r2 = eff_r * eff_r;
        let top0 = v_add(p0, v_scale(u, flute_len));
        let top1 = v_add(p1, v_scale(u, flute_len));
        let bmin = [
            p0[0].min(p1[0]).min(top0[0]).min(top1[0]) - eff_r,
            p0[1].min(p1[1]).min(top0[1]).min(top1[1]) - eff_r,
            p0[2].min(p1[2]).min(top0[2]).min(top1[2]) - eff_r,
        ];
        let bmax = [
            p0[0].max(p1[0]).max(top0[0]).max(top1[0]) + eff_r,
            p0[1].max(p1[1]).max(top0[1]).max(top1[1]) + eff_r,
            p0[2].max(p1[2]).max(top0[2]).max(top1[2]) + eff_r,
        ];
        let Some(([ix0, iy0, iz0], [ix1, iy1, iz1])) = self.clamp_aabb(bmin, bmax) else {
            return stats;
        };

        let mv_vec = v_sub(p1, p0);
        let v_ax = v_dot(mv_vec, u);
        let v_perp = v_sub(mv_vec, v_scale(u, v_ax));
        let v_perp_len2 = v_dot(v_perp, v_perp);
        let h_eps = 0.06;
        let pure_axial = v_perp_len2 < 1e-8;
        let p_lo = if v_ax < 0.0 { p1 } else { p0 };
        let extra_h = v_ax.abs();
        let inv_v_perp_len2 = if pure_axial { 0.0 } else { 1.0 / v_perp_len2 };
        let is_axial_plunge = v_ax < -0.15 && v_perp_len2 < 0.05 * 0.05;
        let cell_u = u[0].abs() * self.dx + u[1].abs() * self.dy + u[2].abs() * self.dz;
        let voxel_vol = self.dx * self.dy * self.dz;
        let core_r2 = (0.35 * tool_r).max(0.65 * self.cell_max).powi(2);

        if is_axial_plunge {
            let ray_step = (self.cell_max * 0.4).clamp(0.2, 0.7);
            let n_ray = ((extra_h / ray_step).ceil() as usize).clamp(1, 32);
            for k in 0..=n_ray {
                let h_t = extra_h * (k as f64) / (n_ray as f64);
                if self.is_point_occupied(v_add(p1, v_scale(u, h_t))) {
                    stats.center_cell_solid = true;
                    break;
                }
            }
        }

        let lat = if pure_axial {
            [0.0, 0.0, 0.0]
        } else {
            let fwd = v_scale(v_perp, inv_v_perp_len2.sqrt());
            v_cross(u, fwd)
        };

        for iz in iz0..=iz1 {
            let cz = self.stock_min[2] + (iz as f64 + 0.5) * self.dz;
            let z_off = iz * self.ny * self.nx;
            for iy in iy0..=iy1 {
                let cy = self.stock_min[1] + (iy as f64 + 0.5) * self.dy;
                let yz_off = z_off + iy * self.nx;
                for ix in ix0..=ix1 {
                    let idx = yz_off + ix;
                    if !self.get_idx(idx) {
                        continue;
                    }
                    let cx = self.stock_min[0] + (ix as f64 + 0.5) * self.dx;
                    let q = [cx, cy, cz];
                    if pure_axial {
                        let d = v_sub(q, p_lo);
                        let h = v_dot(d, u);
                        if h > flute_len + extra_h + h_eps || h < -h_eps {
                            continue;
                        }
                        let r2 = (v_dot(d, d) - h * h).max(0.0);
                        if r2 <= eff_r2 {
                            let r = r2.sqrt().min(tool_r);
                            if h >= tip_shape.h_at_radius(r) - h_eps {
                                self.clear_idx(idx);
                                stats.cells_cut += 1;
                                stats.removed_vol_mm3 += voxel_vol;
                                if is_axial_plunge && h >= -h_eps && h <= extra_h + 0.5 * cell_u {
                                    let overcut = (h + 0.5 * cell_u).min(extra_h);
                                    if overcut > 0.10 {
                                        stats.plunge_solid_cells += 1;
                                        if overcut > stats.max_plunge_overcut_mm {
                                            stats.max_plunge_overcut_mm = overcut;
                                        }
                                        if r2 <= core_r2 {
                                            stats.plunge_core_solid_cells += 1;
                                        }
                                    }
                                }
                            }
                        }
                    } else {
                        let w = v_sub(q, p0);
                        let w_u = v_dot(w, u);
                        let w_perp = v_sub(w, v_scale(u, w_u));
                        let t_star = (v_dot(w_perp, v_perp) * inv_v_perp_len2).clamp(0.0, 1.0);
                        let d_perp = v_sub(w_perp, v_scale(v_perp, t_star));
                        let r_min2 = v_dot(d_perp, d_perp);
                        if r_min2 > eff_r2 {
                            continue;
                        }
                        let (h_lo, h_hi) = if v_ax.abs() < 1e-6 {
                            (w_u, w_u)
                        } else {
                            let half_dt = ((eff_r2 - r_min2).max(0.0) * inv_v_perp_len2).sqrt();
                            let ta = (t_star - half_dt).clamp(0.0, 1.0);
                            let tb = (t_star + half_dt).clamp(0.0, 1.0);
                            let ha = w_u - ta * v_ax;
                            let hb = w_u - tb * v_ax;
                            (ha.min(hb), ha.max(hb))
                        };
                        if h_lo > flute_len + h_eps {
                            continue;
                        }
                        let r_min = r_min2.sqrt().min(tool_r);
                        if h_hi >= tip_shape.h_at_radius(r_min) - h_eps {
                            self.clear_idx(idx);
                            stats.cells_cut += 1;
                            stats.removed_vol_mm3 += voxel_vol;
                            let cell_ap = (w_u - t_star * v_ax).max(0.0);
                            if cell_ap > stats.max_ap_mm {
                                stats.max_ap_mm = cell_ap;
                            }
                            if cell_ap > 0.15 {
                                let perp = v_dot(d_perp, lat);
                                if !stats.has_perp {
                                    stats.min_perp_mm = perp;
                                    stats.max_perp_mm = perp;
                                    stats.has_perp = true;
                                } else {
                                    if perp < stats.min_perp_mm {
                                        stats.min_perp_mm = perp;
                                    }
                                    if perp > stats.max_perp_mm {
                                        stats.max_perp_mm = perp;
                                    }
                                }
                            }
                            if is_axial_plunge {
                                let h_end = v_dot(v_sub(q, p1), u);
                                if h_end >= -h_eps && h_end <= extra_h + 0.5 * cell_u {
                                    let overcut = (h_end + 0.5 * cell_u).min(extra_h);
                                    if overcut > 0.10 {
                                        stats.plunge_solid_cells += 1;
                                        if overcut > stats.max_plunge_overcut_mm {
                                            stats.max_plunge_overcut_mm = overcut;
                                        }
                                        if r_min2 <= core_r2 {
                                            stats.plunge_core_solid_cells += 1;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        stats
    }

    fn carve_5axis_segment(
        &mut self,
        p0: [f64; 3],
        u0: [f64; 3],
        p1: [f64; 3],
        u1: [f64; 3],
        tool: ToolAssemblyMt,
    ) -> CarveStats3D {
        let dot_u = v_dot(u0, u1).clamp(-1.0, 1.0);
        if dot_u > 0.9999 {
            return self.carve_fixed_axis_segment(p0, p1, u1, tool.radius, tool.flute_len, tool.tip_shape);
        }
        let dist = v_len(v_sub(p1, p0));
        let angle_deg = dot_u.acos().to_degrees();
        let n_dist = (dist / (self.cell_max * 0.75).max(0.5)).ceil() as usize;
        let n_ang = (angle_deg / 3.0).ceil() as usize;
        let subs = n_dist.max(n_ang).clamp(2, 32);
        let mut total = CarveStats3D::default();
        let mut prev_p = p0;
        for k in 1..=subs {
            let t = (k as f64) / (subs as f64);
            let t_mid = (k as f64 - 0.5) / (subs as f64);
            let next_p = v_lerp(p0, p1, t);
            let u_mid = v_norm(v_lerp(u0, u1, t_mid));
            let sub = self.carve_fixed_axis_segment(
                prev_p,
                next_p,
                u_mid,
                tool.radius,
                tool.flute_len,
                tool.tip_shape,
            );
            total.merge(&sub);
            prev_p = next_p;
        }
        total
    }

    fn disk_hits_stock(&self, c: [f64; 3], u: [f64; 3], rad: f64) -> Option<[f64; 3]> {
        if c[0] + rad < self.stock_min[0]
            || c[0] - rad > self.stock_max[0]
            || c[1] + rad < self.stock_min[1]
            || c[1] - rad > self.stock_max[1]
            || c[2] + rad < self.stock_min[2]
            || c[2] - rad > self.stock_max[2]
        {
            return None;
        }
        if self.is_point_occupied(c) {
            return Some(c);
        }
        if rad <= 0.15 {
            return None;
        }
        let (bx, by) = ortho_basis(u);
        const RING_8: [(f64, f64); 8] = [
            (1.0, 0.0),
            (0.70710678, 0.70710678),
            (0.0, 1.0),
            (-0.70710678, 0.70710678),
            (-1.0, 0.0),
            (-0.70710678, -0.70710678),
            (0.0, -1.0),
            (0.70710678, -0.70710678),
        ];
        for &(ca, sa) in &RING_8 {
            let off = v_add(v_scale(bx, ca * rad), v_scale(by, sa * rad));
            let pt = v_add(c, off);
            if self.is_point_occupied(pt) {
                return Some(pt);
            }
        }
        None
    }

    fn cylinder_hits_stock(
        &self,
        tip: [f64; 3],
        u: [f64; 3],
        h_start: f64,
        h_end: f64,
        rad: f64,
    ) -> Option<[f64; 3]> {
        if h_end < h_start {
            return None;
        }
        let p_a = v_add(tip, v_scale(u, h_start));
        let p_b = v_add(tip, v_scale(u, h_end));
        if p_a[0].max(p_b[0]) + rad < self.stock_min[0]
            || p_a[0].min(p_b[0]) - rad > self.stock_max[0]
            || p_a[1].max(p_b[1]) + rad < self.stock_min[1]
            || p_a[1].min(p_b[1]) - rad > self.stock_max[1]
            || p_a[2].max(p_b[2]) + rad < self.stock_min[2]
            || p_a[2].min(p_b[2]) - rad > self.stock_max[2]
        {
            return None;
        }
        let span = h_end - h_start;
        let step = (self.cell_max * 0.9).clamp(0.8, 3.0);
        let n = ((span / step).ceil() as usize).clamp(1, 32);
        for i in 0..=n {
            let h = h_start + span * (i as f64) / (n as f64);
            let c = v_add(tip, v_scale(u, h));
            if let Some(hit) = self.disk_hits_stock(c, u, rad) {
                return Some(hit);
            }
        }
        None
    }
}

// ============================================================================
// 3D REVOLVED SOLID BUILDER FROM AXISYMMETRIC TURNING PROFILE
// ============================================================================

/// Simplify a sampled 1D profile `r[i]` over `z_bins[i]` into piecewise-linear `(z, r, tag)` vertices,
/// preserving exact vertical shoulders (`|dr| > 0.08`) and smooth tapers/fillets (`tol = 0.04mm`).
fn simplify_radial_profile(
    z_bins: &[f64],
    radii: &[f64],
    machined: &[bool],
    bin_size: f64,
    i0: usize,
    i1: usize,
    machined_tag: u8,
) -> Vec<(f64, f64, u8)> {
    if i0 > i1 || i1 >= z_bins.len() {
        return Vec::new();
    }
    let z_left = z_bins[i0] - 0.5 * bin_size;
    let z_right = z_bins[i1] + 0.5 * bin_size;

    // 1. Split into continuous runs separated by sharp vertical steps (|dr| > 0.12mm)
    let mut raw: Vec<(f64, f64, u8)> = Vec::new();
    let tag_at = |i: usize| if machined[i] { machined_tag } else { TAG_STOCK };

    raw.push((z_left, radii[i0], tag_at(i0)));
    let mut seg_start = i0;

    for i in (i0 + 1)..=i1 {
        let prev_r = radii[i - 1];
        let cur_r = radii[i];
        let step_jump = (cur_r - prev_r).abs() > 0.14;
        let tag_change = machined[i] != machined[i - 1];
        if step_jump || tag_change {
            let z_mid = 0.5 * (z_bins[i - 1] + z_bins[i]);
            // Simplify sub-run [seg_start..=i-1] via Douglas-Peucker
            emit_simplified_run(&mut raw, z_bins, radii, seg_start, i - 1, tag_at(seg_start));
            raw.push((z_mid, prev_r, tag_at(i - 1)));
            raw.push((z_mid, cur_r, if step_jump { machined_tag } else { tag_at(i) }));
            seg_start = i;
        }
    }
    emit_simplified_run(&mut raw, z_bins, radii, seg_start, i1, tag_at(seg_start));
    raw.push((z_right, radii[i1], tag_at(i1)));

    // Clean duplicate near-identical consecutive points
    let mut clean: Vec<(f64, f64, u8)> = Vec::with_capacity(raw.len());
    for pt in raw {
        if let Some(&last) = clean.last() {
            if (pt.0 - last.0).abs() < 1e-4 && (pt.1 - last.1).abs() < 1e-4 {
                continue;
            }
        }
        clean.push(pt);
    }
    clean
}

fn emit_simplified_run(
    out: &mut Vec<(f64, f64, u8)>,
    z_bins: &[f64],
    radii: &[f64],
    a: usize,
    b: usize,
    tag: u8,
) {
    if b <= a + 1 {
        return;
    }
    let za = z_bins[a];
    let ra = radii[a];
    let zb = z_bins[b];
    let rb = radii[b];
    let dz = (zb - za).max(1e-6);

    let mut max_err = 0.0;
    let mut best_k = a;
    for k in (a + 1)..b {
        let t = (z_bins[k] - za) / dz;
        let interp = ra + (rb - ra) * t;
        let err = (radii[k] - interp).abs();
        if err > max_err {
            max_err = err;
            best_k = k;
        }
    }
    if max_err > 0.04 {
        emit_simplified_run(out, z_bins, radii, a, best_k, tag);
        out.push((z_bins[best_k], radii[best_k], tag));
        emit_simplified_run(out, z_bins, radii, best_k, b, tag);
    }
}

/// Revolve the current axisymmetric turning profile `(od_r, id_r)` into a watertight 3D `CsgSolid`
/// aligned along the horizontal Z spindle axis (`segs = 32` angular divisions).
pub fn revolve_profile_solid(
    z_bins: &[f64],
    od_r: &[f64],
    id_r: &[f64],
    od_machined: &[bool],
    id_machined: &[bool],
    bin_size: f64,
    segs: usize,
) -> CsgSolid {
    revolve_profile_solid_with_hex(z_bins, od_r, id_r, od_machined, id_machined, bin_size, segs, None)
}

/// Revolve the current turning profile `(od_r, id_r)` into a watertight 3D `CsgSolid`,
/// optionally clamping outer vertices by a regular-hexagon bar boundary `hex_flat_r = AF / 2`.
pub fn revolve_profile_solid_with_hex(
    z_bins: &[f64],
    od_r: &[f64],
    id_r: &[f64],
    od_machined: &[bool],
    id_machined: &[bool],
    bin_size: f64,
    segs: usize,
    hex_flat_r: Option<f64>,
) -> CsgSolid {
    let n = z_bins.len();
    let Some(i0) = (0..n).find(|&i| od_r[i] > id_r[i] + 0.05) else {
        return CsgSolid::from_polys(Vec::new());
    };
    let Some(i1) = (0..n).rev().find(|&i| od_r[i] > id_r[i] + 0.05) else {
        return CsgSolid::from_polys(Vec::new());
    };
    if i0 > i1 {
        return CsgSolid::from_polys(Vec::new());
    }

    let segs = if hex_flat_r.is_some() {
        // Multiple of 6 so all 6 hex corners land on exact angular vertices
        segs.max(36).div_ceil(6) * 6
    } else {
        segs.max(16)
    };
    let mut cos_tab = Vec::with_capacity(segs);
    let mut sin_tab = Vec::with_capacity(segs);
    let mut hex_r_tab = Vec::with_capacity(segs);
    for k in 0..segs {
        let ang = TAU * (k as f64) / (segs as f64);
        cos_tab.push(ang.cos());
        sin_tab.push(ang.sin());
        hex_r_tab.push(hex_flat_r.map_or(f64::INFINITY, |rf| {
            crate::turning_geom::hex_radius_at_angle(ang, rf)
        }));
    }

    let od_pts = simplify_radial_profile(z_bins, od_r, od_machined, bin_size, i0, i1, TAG_MACHINED);
    let id_pts = simplify_radial_profile(z_bins, id_r, id_machined, bin_size, i0, i1, TAG_HOLE);
    if od_pts.len() < 2 {
        return CsgSolid::from_polys(Vec::new());
    }

    let mut polys = Vec::with_capacity((od_pts.len() + id_pts.len() + 2) * segs);

    // 1. Outer revolved profile (outward normal: [a0, a1, b1, b0])
    for w in od_pts.windows(2) {
        let (za, ra, ta) = w[0];
        let (zb, rb, tb) = w[1];
        if (zb - za).abs() < 1e-5 && (rb - ra).abs() < 1e-5 {
            continue;
        }
        let seg_tag = if (zb - za).abs() < 1e-4 {
            TAG_MACHINED
        } else if ta == TAG_MACHINED || tb == TAG_MACHINED {
            TAG_MACHINED
        } else {
            TAG_STOCK
        };
        for k in 0..segs {
            let kn = (k + 1) % segs;
            let ra0 = ra.min(hex_r_tab[k]);
            let ra1 = ra.min(hex_r_tab[kn]);
            let rb0 = rb.min(hex_r_tab[k]);
            let rb1 = rb.min(hex_r_tab[kn]);
            let pa0 = [ra0 * cos_tab[k], ra0 * sin_tab[k], za];
            let pa1 = [ra1 * cos_tab[kn], ra1 * sin_tab[kn], za];
            let pb0 = [rb0 * cos_tab[k], rb0 * sin_tab[k], zb];
            let pb1 = [rb1 * cos_tab[kn], rb1 * sin_tab[kn], zb];
            let verts = if ra < 1e-4 {
                vec![[0.0, 0.0, za], pb1, pb0]
            } else if rb < 1e-4 {
                vec![pa0, pa1, [0.0, 0.0, zb]]
            } else {
                vec![pa0, pa1, pb1, pb0]
            };
            if let Some(p) = CsgPoly::new(verts, seg_tag) {
                polys.push(p);
            }
        }
    }

    // 2. Inner revolved bore profile (inward-into-bore = outward from solid: [a1, a0, b0, b1])
    for w in id_pts.windows(2) {
        let (za, ra, ta) = w[0];
        let (zb, rb, tb) = w[1];
        if ra < 1e-4 && rb < 1e-4 {
            continue;
        }
        if (zb - za).abs() < 1e-5 && (rb - ra).abs() < 1e-5 {
            continue;
        }
        let seg_tag = if ta == TAG_HOLE || tb == TAG_HOLE {
            TAG_HOLE
        } else {
            TAG_STOCK
        };
        for k in 0..segs {
            let kn = (k + 1) % segs;
            let pa0 = [ra * cos_tab[k], ra * sin_tab[k], za];
            let pa1 = [ra * cos_tab[kn], ra * sin_tab[kn], za];
            let pb0 = [rb * cos_tab[k], rb * sin_tab[k], zb];
            let pb1 = [rb * cos_tab[kn], rb * sin_tab[kn], zb];
            let verts = if ra < 1e-4 {
                vec![[0.0, 0.0, za], pb0, pb1]
            } else if rb < 1e-4 {
                vec![pa1, pa0, [0.0, 0.0, zb]]
            } else {
                vec![pa1, pa0, pb0, pb1]
            };
            if let Some(p) = CsgPoly::new(verts, seg_tag) {
                polys.push(p);
            }
        }
    }

    // 3. Front (+Z) end cap
    let (z_right, r_out_r, tag_r) = *od_pts.last().unwrap();
    let r_in_r = id_pts.last().map(|p| p.1).unwrap_or(0.0);
    let front_tag = if tag_r == TAG_MACHINED || i1 + 1 < n {
        TAG_MACHINED
    } else {
        TAG_STOCK
    };
    if r_in_r <= 0.05 {
        let verts: Vec<[f64; 3]> = (0..segs)
            .map(|k| {
                let rk = r_out_r.min(hex_r_tab[k]);
                [rk * cos_tab[k], rk * sin_tab[k], z_right]
            })
            .collect();
        if let Some(p) = CsgPoly::new(verts, front_tag) {
            polys.push(p);
        }
    } else {
        for k in 0..segs {
            let kn = (k + 1) % segs;
            let r0 = r_out_r.min(hex_r_tab[k]);
            let r1 = r_out_r.min(hex_r_tab[kn]);
            let verts = vec![
                [r_in_r * cos_tab[k], r_in_r * sin_tab[k], z_right],
                [r0 * cos_tab[k], r0 * sin_tab[k], z_right],
                [r1 * cos_tab[kn], r1 * sin_tab[kn], z_right],
                [r_in_r * cos_tab[kn], r_in_r * sin_tab[kn], z_right],
            ];
            if let Some(p) = CsgPoly::new(verts, front_tag) {
                polys.push(p);
            }
        }
    }

    // 4. Back (-Z) end cap
    let (z_left, r_out_l, _) = od_pts[0];
    let r_in_l = id_pts.first().map(|p| p.1).unwrap_or(0.0);
    let back_tag = if i0 > 0 { TAG_MACHINED } else { TAG_STOCK };
    if r_in_l <= 0.05 {
        let verts: Vec<[f64; 3]> = (0..segs)
            .rev()
            .map(|k| {
                let rk = r_out_l.min(hex_r_tab[k]);
                [rk * cos_tab[k], rk * sin_tab[k], z_left]
            })
            .collect();
        if let Some(p) = CsgPoly::new(verts, back_tag) {
            polys.push(p);
        }
    } else {
        for k in 0..segs {
            let kn = (k + 1) % segs;
            let r0 = r_out_l.min(hex_r_tab[k]);
            let r1 = r_out_l.min(hex_r_tab[kn]);
            let verts = vec![
                [r0 * cos_tab[k], r0 * sin_tab[k], z_left],
                [r_in_l * cos_tab[k], r_in_l * sin_tab[k], z_left],
                [r_in_l * cos_tab[kn], r_in_l * sin_tab[kn], z_left],
                [r1 * cos_tab[kn], r1 * sin_tab[kn], z_left],
            ];
            if let Some(p) = CsgPoly::new(verts, back_tag) {
                polys.push(p);
            }
        }
    }

    CsgSolid::from_polys(polys)
}

// ============================================================================
// 3D ARC EXPANSION & CHUCK COLLISION CHECKS
// ============================================================================

fn expand_arc_3d(mv: &Move, p0: [f64; 3], p1: [f64; 3], u: [f64; 3], cell_max: f64) -> Vec<[f64; 3]> {
    let center_opt = meta_vec3(&mv.meta, "arc_center").or_else(|| {
        if mv.i.is_none() && mv.j.is_none() {
            return None;
        }
        let ii = mv.i.unwrap_or(0.0);
        let jj = mv.j.unwrap_or(0.0);
        if let (Some(pu), Some(pv)) = (meta_vec3(&mv.meta, "plane_u"), meta_vec3(&mv.meta, "plane_v")) {
            Some(v_add(p0, v_add(v_scale(pu, ii), v_scale(pv, jj))))
        } else {
            Some([p0[0] + ii, p0[1] + jj, p0[2]])
        }
    });

    let Some(center) = center_opt else {
        return vec![p1];
    };

    let r0_raw = v_sub(p0, center);
    let r0_perp = v_sub(r0_raw, v_scale(u, v_dot(r0_raw, u)));
    let rad = v_len(r0_perp);
    if rad < 1e-4 {
        return vec![p1];
    }

    let ax_u = v_scale(r0_perp, 1.0 / rad);
    let ax_v = v_cross(u, ax_u);
    let r1_raw = v_sub(p1, center);
    let r1_perp = v_sub(r1_raw, v_scale(u, v_dot(r1_raw, u)));
    let mut sweep = v_dot(r1_perp, ax_v).atan2(v_dot(r1_perp, ax_u));
    if mv.kind == "arc_ccw" {
        if sweep <= 1e-4 {
            sweep += TAU;
        }
    } else if sweep >= -1e-4 {
        sweep -= TAU;
    }

    let z_delta = v_dot(v_sub(p1, p0), u);
    let arc_len = sweep.abs() * rad;
    let segs = ((arc_len / (cell_max * 1.5).max(1.0)).ceil() as usize).clamp(8, 24);
    let base_c = v_sub(p0, r0_perp);

    let mut pts = Vec::with_capacity(segs);
    for k in 1..=segs {
        let frac = (k as f64) / (segs as f64);
        if k == segs {
            pts.push(p1);
        } else {
            let ang = sweep * frac;
            let radial = v_add(v_scale(ax_u, rad * ang.cos()), v_scale(ax_v, rad * ang.sin()));
            let axial = v_scale(u, z_delta * frac);
            pts.push(v_add(base_c, v_add(radial, axial)));
        }
    }
    pts
}

fn check_mill_assembly_chuck_hit(
    tip: [f64; 3],
    u: [f64; 3],
    tool: ToolAssemblyMt,
    jaw_face_z: f64,
    sub_jaw_face_z: f64,
    has_sub_spindle: bool,
    on_sub_spindle: bool,
    chuck_r: f64,
    jaw_margin: f64,
) -> Option<(&'static str, &'static str, [f64; 3])> {
    let check_pt = |c: [f64; 3], rad: f64| -> Option<&'static str> {
        let xy_r = c[0].hypot(c[1]);
        if xy_r <= chuck_r + rad - 0.1 {
            if !on_sub_spindle && c[2] - rad < jaw_face_z + jaw_margin - 0.15 {
                return Some("main spindle 3-jaw chuck");
            }
            if has_sub_spindle && c[2] + rad > sub_jaw_face_z - jaw_margin + 0.15 {
                return Some("sub-spindle chuck");
            }
        }
        None
    };

    let n_flute = ((tool.flute_len / 5.0).ceil() as usize).clamp(1, 8);
    for i in 0..=n_flute {
        let h = tool.flute_len * (i as f64) / (n_flute as f64);
        let c = v_add(tip, v_scale(u, h));
        if let Some(part) = check_pt(c, tool.radius) {
            return Some(("cutter", part, c));
        }
    }
    let n_hold = ((tool.holder_len / 6.0).ceil() as usize).clamp(2, 10);
    for i in 0..=n_hold {
        let h = tool.reach + tool.holder_len * (i as f64) / (n_hold as f64);
        let c = v_add(tip, v_scale(u, h));
        if let Some(part) = check_pt(c, tool.holder_radius) {
            return Some(("tool holder", part, c));
        }
    }
    None
}

#[allow(clippy::too_many_arguments)]
fn record_work_plane(
    work_planes: &mut Vec<Mill5WorkPlaneInfo>,
    seen_planes: &mut HashSet<String>,
    name: String,
    a: f64,
    b: f64,
    c: f64,
    origin: [f64; 3],
    axis: [f64; 3],
) {
    let key = format!("{}|{:.1}|{:.1}|{:.1}", name, a, b, c);
    if seen_planes.insert(key) {
        work_planes.push(Mill5WorkPlaneInfo {
            index: work_planes.len(),
            name,
            tilt_a_deg: r2(a),
            tilt_b_deg: r2(b),
            rotate_c_deg: r2(c),
            origin: [r2(origin[0]), r2(origin[1]), r2(origin[2])],
            axis: [r4(axis[0]), r4(axis[1]), r4(axis[2])],
        });
    }
}

// ============================================================================
// PUBLIC MILL-TURN SIMULATOR ENTRY POINTS
// ============================================================================

fn build_tool_info_mt(prog: &ExpandedProgram) -> BTreeMap<String, SimToolInfo> {
    crate::simulate::build_tool_info(prog)
}

pub fn simulate_millturn(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    resolution: SimResolution,
) -> SimulationResult {
    let tools = build_tool_info_mt(prog);
    let mut all_collisions = Vec::new();
    let mut setups = Vec::new();
    for (idx, sm) in plan.setups.iter().enumerate() {
        let Some(exp_setup) = prog.setups.get(idx) else {
            continue;
        };
        setups.push(simulate_millturn_setup(
            prog,
            exp_setup,
            sm,
            &tools,
            resolution,
            &mut all_collisions,
        ));
    }
    SimulationResult {
        ok: all_collisions.is_empty(),
        flavor: prog.flavor.clone(),
        collision_count: all_collisions.len(),
        collisions: all_collisions,
        setups,
        under_supports: Vec::new(),
    }
}

pub fn simulate_millturn_setup(
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
    sm: &SetupMotion,
    tools: &BTreeMap<String, SimToolInfo>,
    res: SimResolution,
    all_collisions: &mut Vec<SimCollision>,
) -> SetupSimulation {
    let stock_spec = crate::turning_geom::resolve_turning_stock(&prog.stock, 60.0);
    let stock_dia = stock_spec.envelope_dia_mm.max(4.0);
    let stock_r = stock_dia * 0.5;
    let hex_flat_r = if stock_spec.is_hex_bar {
        Some(stock_spec.across_flats_mm * 0.5)
    } else {
        None
    };
    let pre_bore = q_val(prog.stock.get("pre_bore"), &[Dimension::Length, Dimension::Diameter])
        .or_else(|| q_val(prog.stock.get("id"), &[Dimension::Length, Dimension::Diameter]))
        .unwrap_or(0.0)
        .clamp(0.0, (stock_spec.across_flats_mm - 2.0).max(0.0));
    let pre_bore_r = pre_bore * 0.5;

    let raw_form = prog
        .stock
        .get("form")
        .and_then(EvalVal::as_str)
        .unwrap_or("bar");
    let stock_form = if stock_spec.is_hex_bar {
        "mill_turn_hex_bar".to_string()
    } else if raw_form == "tube" || pre_bore > 0.1 {
        "mill_turn_tube".to_string()
    } else {
        "mill_turn_bar".to_string()
    };

    let stick_out = q_val(prog.stock.get("stick_out"), &[Dimension::Length])
        .or_else(|| q_val(prog.stock.get("length"), &[Dimension::Length]))
        .or_else(|| q_val(prog.stock.get("thickness"), &[Dimension::Length]))
        .unwrap_or(95.0)
        .max(5.0);

    let jaw_face_z = q_val(exp_setup.workholding.get("jaw_face_z"), &[Dimension::Length])
        .unwrap_or(-stick_out);
    let grip_len = q_val(exp_setup.workholding.get("grip_len"), &[Dimension::Length])
        .unwrap_or(25.0)
        .max(5.0);
    let jaw_margin = q_val(exp_setup.safety.get("jaw_margin"), &[Dimension::Length]).unwrap_or(2.0);

    let mut z_max = q_val(prog.stock.get("allowance_face"), &[Dimension::Length])
        .unwrap_or(0.0)
        .max(0.0);
    for st in &exp_setup.steps {
        for op in &st.ops {
            if op.kind == "face" {
                if let Some(fz) = q_val(op.fields.get("from_z"), &[Dimension::Length]) {
                    if fz > z_max && fz <= 25.0 {
                        z_max = fz;
                    }
                }
            }
        }
    }
    let z_min = (jaw_face_z - grip_len).min(-20.0);

    let has_sub_spindle = exp_setup
        .workholding
        .get("sub_spindle")
        .and_then(EvalVal::as_bool)
        .or_else(|| prog.machine.get("has_sub_spindle").and_then(EvalVal::as_bool))
        .unwrap_or_else(|| {
            exp_setup.workholding.contains_key("sub_jaw_face_z")
                || sm.moves.iter().any(|m| m.kind == "part_transfer")
        });
    let sub_jaw_face_z = q_val(exp_setup.workholding.get("sub_jaw_face_z"), &[Dimension::Length])
        .unwrap_or(z_max + 95.0);

    let chuck_dia = q_val(
        exp_setup.workholding.get("chuck_dia"),
        &[Dimension::Length, Dimension::Diameter],
    )
    .or_else(|| {
        q_val(
            prog.machine.get("chuck_dia"),
            &[Dimension::Length, Dimension::Diameter],
        )
    })
    .unwrap_or_else(|| (stock_dia * 2.4).clamp(140.0, 220.0));
    let chuck_r = chuck_dia * 0.5;

    let clearance_sphere_rad = q_val(
        prog.machine.get("clearance_sphere_rad"),
        &[Dimension::Length, Dimension::Radius],
    )
    .or_else(|| {
        q_val(
            exp_setup.safety.get("clearance_sphere_rad"),
            &[Dimension::Length, Dimension::Radius],
        )
    })
    .unwrap_or(150.0);

    let stock_min = [-stock_r, -stock_r, z_min];
    let stock_max = [stock_r, stock_r, z_max];

    // 1. Initialize 1D axisymmetric turning profile
    let span_z = (z_max - z_min).max(10.0);
    let bin_size = if span_z / 0.25 > 800.0 {
        (span_z / 800.0 * 100.0).ceil() / 100.0
    } else {
        0.25
    };
    let n_bins = ((span_z / bin_size).ceil() as usize).max(16);
    let z_bins: Vec<f64> = (0..n_bins)
        .map(|i| z_min + (i as f64 + 0.5) * bin_size)
        .collect();
    let mut od_r = vec![stock_r; n_bins];
    let mut id_r = vec![pre_bore_r; n_bins];
    let mut od_machined = vec![false; n_bins];
    let mut id_machined = vec![false; n_bins];

    let z_to_bin = |z: f64| -> Option<usize> {
        if z < z_min - 1e-4 || z > z_max + 1e-4 {
            return None;
        }
        let idx = ((z - z_min) / bin_size).floor() as isize;
        if idx >= 0 && (idx as usize) < n_bins {
            Some(idx as usize)
        } else {
            None
        }
    };

    // 2. Initialize unified 3D horizontal-Z voxel grid
    let mut grid = MtVoxelGrid::new(stock_min, stock_max, res);
    grid.fill_horizontal_bar(stock_r, pre_bore_r, hex_flat_r);
    let initial_voxels_b64 = grid.encode_b64();

    // 3. Initialize 3D Boolean CAD Solid (revolved bar/tube/hex_bar)
    let mut cad_solid = revolve_profile_solid_with_hex(
        &z_bins,
        &od_r,
        &id_r,
        &od_machined,
        &id_machined,
        bin_size,
        if hex_flat_r.is_some() { 36 } else { 32 },
        hex_flat_r,
    );
    let initial_cad_mesh = cad_solid.to_cad_mesh();
    let mut last_cad_mesh = initial_cad_mesh.clone();
    let mut cad_step_meshes: Vec<Mill5CadStepMesh> = Vec::new();
    let mut applied_mill_events: Vec<Cad5Event> = Vec::new();
    let mut turn_dirty_for_cad = false;
    let mut mill_dirty_for_cad = false;

    // 4. Simulation state
    let (si_dia, si_z) = match exp_setup.safety.get("safe_index") {
        Some(EvalVal::Tuple(t)) if t.len() == 2 => (
            t[0].as_qty().map(|q| q.value).unwrap_or(stock_dia + 80.0),
            t[1].as_qty().map(|q| q.value).unwrap_or(40.0),
        ),
        _ => (stock_dia + 80.0, 40.0),
    };

    let mut cur_mode = "turn".to_string(); // "turn" | "mill"
    let mut cur_spindle = "main".to_string(); // "main" | "sub"
    let mut part_front_z = z_max;
    let mut part_rear_z = z_min;
    let mut cur_dia = si_dia;
    let mut cur_pos = [si_dia * 0.5, 0.0, si_z];
    let mut cur_axis = [1.0, 0.0, 0.0];
    let mut cur_rotary = [0.0, 90.0, 0.0];
    let mut cur_work_plane: Option<String> = None;
    let mut cur_tool: Option<String> = None;
    let mut pending_plane_index = false;
    let mut in_rtcp = false;
    let (planned_eng_by_line, planned_eng_by_step_op) =
        build_planned_engagement_maps(prog, exp_setup);

    let mut work_planes: Vec<Mill5WorkPlaneInfo> = Vec::new();
    let mut seen_planes: HashSet<String> = HashSet::new();
    let mut segments: Vec<SimSegment> = Vec::new();
    let mut step_snapshots: Vec<Mill5StepSnapshot> = Vec::new();
    let mut seen_collisions: HashSet<(usize, usize, String)> = HashSet::new();
    let mut last_step: Option<(usize, String)> = None;
    let mut modals = SimModalTracker::new(&sm.work_offset);

    let point_outside_stock_margin = |p: [f64; 3], margin: f64| -> bool {
        p[0] < stock_min[0] - margin
            || p[0] > stock_max[0] + margin
            || p[1] < stock_min[1] - margin
            || p[1] > stock_max[1] + margin
            || p[2] < stock_min[2] - margin
            || p[2] > stock_max[2] + margin
    };

    let flush_cad_solid = |cad_solid: &mut CsgSolid,
                           turn_dirty: &mut bool,
                           mill_dirty: &mut bool,
                           z_bins: &[f64],
                           od_r: &[f64],
                           id_r: &[f64],
                           od_machined: &[bool],
                           id_machined: &[bool],
                           applied_mill_events: &[Cad5Event]| {
        if *turn_dirty {
            let mut rebuilt = revolve_profile_solid_with_hex(
                z_bins,
                od_r,
                id_r,
                od_machined,
                id_machined,
                bin_size,
                if hex_flat_r.is_some() { 36 } else { 32 },
                hex_flat_r,
            );
            for ev in applied_mill_events {
                rebuilt = apply_cad5_event(&rebuilt, ev);
            }
            *cad_solid = rebuilt;
            *turn_dirty = false;
            *mill_dirty = true;
        }
    };

    for mv in &sm.moves {
        modals.observe(mv);
        if let Some(sp) = mv.meta["spindle"].as_str() {
            if sp == "main" || sp == "sub" {
                cur_spindle = sp.to_string();
            }
        }
        if let Some(mm) = mv.meta["mt_mode"].as_str() {
            if mm == "turn" || mm == "mill" {
                cur_mode = mm.to_string();
            }
        }

        match mv.kind.as_str() {
            "tool_change" => {
                cur_tool = mv.tool_name.clone();
                continue;
            }
            "spindle" | "coolant" | "g69_cancel" => continue,
            "mode_turn" => {
                cur_mode = "turn".to_string();
                cur_work_plane = None;
                cur_rotary = [0.0, if cur_spindle == "sub" { 180.0 } else { 90.0 }, 0.0];
                cur_axis = if cur_spindle == "sub" {
                    [0.0, 0.0, -1.0]
                } else {
                    [1.0, 0.0, 0.0]
                };
                pending_plane_index = true;
                in_rtcp = false;
                continue;
            }
            "mode_mill" => {
                cur_mode = "mill".to_string();
                cur_pos = [
                    si_dia * 0.5,
                    0.0,
                    if cur_spindle == "sub" { part_rear_z - 30.0 } else { si_z },
                ];
                cur_dia = si_dia;
                pending_plane_index = true;
                continue;
            }
            "work_plane_on" | "work_plane" => {
                cur_mode = "mill".to_string();
                let wp_name = mv
                    .work_plane
                    .clone()
                    .or_else(|| mv.meta["name"].as_str().map(str::to_string))
                    .unwrap_or_else(|| format!("Plane {}", work_planes.len() + 1));
                let a = mv.a.or_else(|| mv.meta["tilt_a_deg"].as_f64()).unwrap_or(0.0);
                let b = mv.b.or_else(|| mv.meta["tilt_b_deg"].as_f64()).unwrap_or(0.0);
                let c = mv.c.or_else(|| mv.meta["rotate_c_deg"].as_f64()).unwrap_or(0.0);
                let origin = meta_vec3(&mv.meta, "origin").unwrap_or([0.0, 0.0, 0.0]);
                let axis = if mv.tx.is_some() || mv.ty.is_some() || mv.tz.is_some() {
                    v_norm([
                        mv.tx.unwrap_or(0.0),
                        mv.ty.unwrap_or(0.0),
                        mv.tz.unwrap_or(1.0),
                    ])
                } else {
                    meta_vec3(&mv.meta, "axis")
                        .or_else(|| meta_vec3(&mv.meta, "plane_w"))
                        .map(v_norm)
                        .unwrap_or([0.0, 0.0, 1.0])
                };
                cur_rotary = [a, b, c];
                cur_axis = axis;
                cur_work_plane = Some(wp_name.clone());
                pending_plane_index = true;
                in_rtcp = false;
                record_work_plane(
                    &mut work_planes,
                    &mut seen_planes,
                    wp_name,
                    a,
                    b,
                    c,
                    origin,
                    axis,
                );
                continue;
            }
            "work_plane_off" | "work_plane_cancel" => {
                cur_work_plane = None;
                cur_axis = [0.0, 0.0, 1.0];
                cur_rotary = [0.0, 0.0, 0.0];
                pending_plane_index = true;
                in_rtcp = false;
                continue;
            }
            "rtcp_on" => {
                pending_plane_index = true;
                in_rtcp = true;
                continue;
            }
            "rtcp_off" => {
                pending_plane_index = true;
                in_rtcp = false;
                continue;
            }
            _ => {}
        }

        // Step boundary snapshot
        if mv.op_kind != "setup_end" {
            if let Some((prev_idx, ref prev_title)) = last_step {
                if prev_idx != mv.step_index {
                    let after_seg = segments.len().saturating_sub(1);
                    step_snapshots.push(Mill5StepSnapshot {
                        step_index: prev_idx,
                        step_title: prev_title.clone(),
                        after_segment: after_seg,
                        voxels_b64: grid.encode_b64(),
                    });
                    flush_cad_solid(
                        &mut cad_solid,
                        &mut turn_dirty_for_cad,
                        &mut mill_dirty_for_cad,
                        &z_bins,
                        &od_r,
                        &id_r,
                        &od_machined,
                        &id_machined,
                        &applied_mill_events,
                    );
                    if mill_dirty_for_cad {
                        last_cad_mesh = cad_solid.to_cad_mesh();
                        mill_dirty_for_cad = false;
                    }
                    cad_step_meshes.push(Mill5CadStepMesh {
                        step_index: prev_idx,
                        step_title: prev_title.clone(),
                        after_segment: after_seg,
                        mesh: last_cad_mesh.clone(),
                    });
                }
            }
            last_step = Some((mv.step_index, mv.step_title.clone()));
        }

        let seg_idx = segments.len();

        // Automated Sub-Spindle Part Transfer event
        if mv.kind == "part_transfer" {
            if let Some(at_z) = mv.meta["physical_at_z_mm"]
                .as_f64()
                .or_else(|| mv.meta["at_z_mm"].as_f64())
                .or_else(|| mv.meta["at_z"].as_f64())
            {
                for i in 0..n_bins {
                    if z_bins[i] < at_z - 0.05 {
                        od_r[i] = 0.0;
                        id_r[i] = 0.0;
                    }
                }
                grid.clear_beyond_z(at_z, false);
                part_rear_z = part_rear_z.max(at_z);
                turn_dirty_for_cad = true;
            }
            cur_spindle = "sub".to_string();
            cur_mode = "turn".to_string();
            cur_axis = [0.0, 0.0, -1.0];
            cur_rotary = [0.0, 180.0, 0.0];
            pending_plane_index = true;
            let (feed_mm_min, spindle_rpm, work_offset, active_g_code, retract_mode) =
                modals.take_for_segment(mv, seg_idx, false);
            segments.push(SimSegment {
                index: seg_idx,
                kind: "pause".into(),
                setup_index: sm.index,
                step_index: mv.step_index,
                step_title: mv.step_title.clone(),
                op_kind: "part_transfer".into(),
                tool_name: cur_tool.clone(),
                source_line: mv.source_line,
                gcode_line: mv.gcode_line,
                from: [r2(cur_pos[0]), r2(cur_pos[1]), r2(cur_pos[2])],
                to: [r2(cur_pos[0]), r2(cur_pos[1]), r2(cur_pos[2])],
                from_dia: Some(r2(cur_dia)),
                to_dia: Some(r2(cur_dia)),
                collision: false,
                pause_reason: Some("Sub-spindle synchronized part transfer (Op 1 -> Op 2)".into()),
                released_clamps: Vec::new(),
                checkpoint: None,
                tool_axis: Some([0.0, 0.0, -1.0]),
                from_tool_axis: Some([r4(cur_axis[0]), r4(cur_axis[1]), r4(cur_axis[2])]),
                rotary_deg: Some([0.0, 180.0, 0.0]),
                work_plane: Some("Sub-Spindle Transfer".into()),
                tailstock_state: None,
                tailstock_z: None,
                mode: None,
                controller_code: None,
                is_checkpoint: None,
                arc_center: None,
                arc_sweep_rad: None,
                feed_mm_min,
                spindle_rpm,
                work_offset,
                active_g_code,
                retract_mode,
            });
            continue;
        }

        if matches!(
            mv.kind.as_str(),
            "pause" | "operator_stop" | "optional_stop" | "probe_datum_z" | "probe_datum_c" | "check_tool"
        ) {
            let seg_k = if matches!(mv.kind.as_str(), "probe_datum_z" | "probe_datum_c" | "check_tool") {
                "probe"
            } else {
                "pause"
            };
            let (feed_mm_min, spindle_rpm, work_offset, active_g_code, retract_mode) =
                modals.take_for_segment(mv, seg_idx, false);
            segments.push(SimSegment {
                index: seg_idx,
                kind: seg_k.into(),
                setup_index: sm.index,
                step_index: mv.step_index,
                step_title: mv.step_title.clone(),
                op_kind: mv.op_kind.clone(),
                tool_name: cur_tool.clone(),
                source_line: mv.source_line,
                gcode_line: mv.gcode_line,
                from: [r2(cur_pos[0]), r2(cur_pos[1]), r2(cur_pos[2])],
                to: [r2(cur_pos[0]), r2(cur_pos[1]), r2(cur_pos[2])],
                from_dia: None,
                to_dia: None,
                collision: false,
                pause_reason: mv.meta["reason"].as_str().map(str::to_string),
                released_clamps: Vec::new(),
                checkpoint: None,
                tool_axis: Some([r4(cur_axis[0]), r4(cur_axis[1]), r4(cur_axis[2])]),
                from_tool_axis: Some([r4(cur_axis[0]), r4(cur_axis[1]), r4(cur_axis[2])]),
                rotary_deg: Some([r2(cur_rotary[0]), r2(cur_rotary[1]), r2(cur_rotary[2])]),
                work_plane: cur_work_plane.clone(),
                tailstock_state: None,
                tailstock_z: None,
                mode: None,
                controller_code: None,
                is_checkpoint: None,
                arc_center: None,
                arc_sweep_rad: None,
                feed_mm_min,
                spindle_rpm,
                work_offset,
                active_g_code,
                retract_mode,
            });
            continue;
        }

        let seg_kind = match mv.kind.as_str() {
            "rapid" => "rapid",
            "linear" => "cut",
            "arc_cw" => "arc_cw",
            "arc_ccw" => "arc_ccw",
            "cycle_drill" | "cycle_peck" | "cycle_tap" => "drill",
            "cycle_thread" => "thread",
            "probe" => "probe",
            _ => continue,
        };

        let is_turn_move = mv.meta["mt_mode"].as_str() == Some("turn")
            || mv.meta["mt_turn"].as_bool().unwrap_or(false)
            || (mv.meta["mt_mode"].as_str() != Some("mill") && (cur_mode == "turn" || mv.dia.is_some()));

        let mut seg_hit = false;
        let mut push_collision =
            |code: &str, kind: &str, msg: String, pt: [f64; 3], dia_opt: Option<f64>| {
                seg_hit = true;
                let key = (mv.step_index, mv.source_line, code.to_string());
                if seen_collisions.insert(key) {
                    all_collisions.push(SimCollision {
                        code: code.to_string(),
                        kind: kind.to_string(),
                        message: msg,
                        setup_index: sm.index,
                        setup_title: sm.title.clone(),
                        step_index: mv.step_index,
                        step_title: mv.step_title.clone(),
                        move_index: seg_idx,
                        source_line: mv.source_line,
                        tool_name: cur_tool.clone(),
                        x: r2(pt[0]),
                        y: r2(pt[1]),
                        z: r2(pt[2]),
                        dia: dia_opt.map(r2),
                    });
                }
            };

        if is_turn_move {
            // ================================================================
            // TURNING MOVE SIMULATION (1D PROFILE + 3D HORIZONTAL VOXEL CARVE)
            // ================================================================
            let tool_fields = cur_tool.as_deref().and_then(|n| prog.tools.get(n));
            let tool_width = mv.meta["tool_width_mm"]
                .as_f64()
                .or_else(|| tool_fields.and_then(|tf| q_val(tf.get("width"), &[Dimension::Length])))
                .unwrap_or(3.0);
            let tool_dia = tool_fields
                .and_then(|tf| q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter]))
                .unwrap_or(10.0);
            let tool_min_bore = tool_fields
                .and_then(|tf| q_val(tf.get("min_bore"), &[Dimension::Length, Dimension::Diameter]));
            let tool_max_reach =
                tool_fields.and_then(|tf| q_val(tf.get("max_reach"), &[Dimension::Length]));
            let tool_max_depth =
                tool_fields.and_then(|tf| q_val(tf.get("max_depth"), &[Dimension::Length]));

            let next_dia = mv.dia.unwrap_or_else(|| mv.x.map(|x| x * 2.0).unwrap_or(cur_dia));
            let next_z = mv.z.unwrap_or(cur_pos[2]);
            let cur_z = cur_pos[2];

            let tool_type = tool_fields
                .and_then(|tf| tf.get("type"))
                .and_then(EvalVal::as_str)
                .unwrap_or("");
            let is_id_groove = mv.op_kind == "groove"
                && (tool_type == "id_groove"
                    || mv.meta.get("groove_side").and_then(|v| v.as_str()) == Some("id"));

            let b_deg = mv.b.unwrap_or_else(|| {
                if cur_spindle == "sub" {
                    180.0
                } else if is_id_groove
                    || matches!(
                        mv.op_kind.as_str(),
                        "drill" | "bore_rough" | "bore_finish" | "tap"
                    )
                {
                    0.0
                } else {
                    90.0
                }
            });
            let next_axis = if mv.tx.is_some() || mv.ty.is_some() || mv.tz.is_some() {
                v_norm([
                    mv.tx.unwrap_or(1.0),
                    mv.ty.unwrap_or(0.0),
                    mv.tz.unwrap_or(0.0),
                ])
            } else if cur_spindle == "sub" {
                [0.0, 0.0, -1.0]
            } else if b_deg.abs() < 15.0 {
                [0.0, 0.0, 1.0]
            } else {
                [1.0, 0.0, 0.0]
            };
            let from_axis = cur_axis;
            let next_rotary = [0.0, b_deg, mv.c.unwrap_or(0.0)];

            // 1. Chuck jaw collision checks (CNC-SIM02)
            let blade_offset = if matches!(mv.op_kind.as_str(), "part_off" | "groove") {
                tool_width
            } else {
                0.0
            };
            let blade_z_shift = mv.meta["blade_z_shift_mm"].as_f64().unwrap_or(0.0);
            if cur_spindle == "main" {
                let end_z = next_z - blade_z_shift - blade_offset;
                if end_z <= jaw_face_z + jaw_margin - 0.05 && next_dia * 0.5 <= chuck_r + 5.0 {
                    push_collision(
                        "CNC-SIM02",
                        "workholding_collision",
                        format!(
                            "INTEGREX turning tool '{}' reaches Z={:.2}mm (eff {:.2}mm), colliding with main chuck jaws at Z={:.2}mm (+{:.1}mm margin).",
                            cur_tool.as_deref().unwrap_or("tool"),
                            next_z,
                            end_z,
                            jaw_face_z,
                            jaw_margin
                        ),
                        [next_dia * 0.5, 0.0, next_z],
                        Some(next_dia),
                    );
                }
            } else if has_sub_spindle && next_z >= sub_jaw_face_z - jaw_margin + 0.05 && next_dia * 0.5 <= chuck_r + 5.0 {
                push_collision(
                    "CNC-SIM02",
                    "workholding_collision",
                    format!(
                        "INTEGREX sub-spindle tool '{}' reaches Z={:.2}mm, colliding with sub-spindle chuck jaws at Z={:.2}mm (-{:.1}mm margin).",
                        cur_tool.as_deref().unwrap_or("tool"),
                        next_z,
                        sub_jaw_face_z,
                        jaw_margin
                    ),
                    [next_dia * 0.5, 0.0, next_z],
                    Some(next_dia),
                );
            }

            // 2. Rapid into uncut bar stock (CNC-SIM01)
            let is_non_cutting_ref = mv.meta["bar_stop"].as_bool() == Some(true)
                || mv.meta["locate_datum"].as_bool() == Some(true)
                || matches!(tool_type, "bar_stop" | "touch_probe");
            if mv.kind == "rapid" && !is_non_cutting_ref {
                let pure_outward_radial = (next_z - cur_z).abs() < 1e-3 && next_dia > cur_dia;
                let pure_away_z = (next_dia - cur_dia).abs() < 1e-3
                    && ((cur_spindle == "main" && next_z > cur_z)
                        || (cur_spindle == "sub" && next_z < cur_z));
                if !pure_outward_radial && !pure_away_z && !pending_plane_index {
                    let dist = ((next_dia - cur_dia) * 0.5).hypot(next_z - cur_z);
                    let steps = ((dist / 0.5).ceil() as usize).clamp(1, 80);
                    for s in 1..=steps {
                        let t = (s as f64) / (steps as f64);
                        let sd = cur_dia + (next_dia - cur_dia) * t;
                        let sz = cur_z + (next_z - cur_z) * t;
                        let sr = sd * 0.5;
                        if let Some(bi) = z_to_bin(sz) {
                            if od_r[bi] > 0.05 && sr < od_r[bi] - 0.35 && sr > id_r[bi] + 0.35 {
                                push_collision(
                                    "CNC-SIM01",
                                    "rapid_into_stock",
                                    format!(
                                        "INTEGREX rapid G00 with '{}' collides with uncut bar at dia {:.2}mm, Z={:.2}mm (stock OD {:.2}mm).",
                                        cur_tool.as_deref().unwrap_or("tool"),
                                        sd,
                                        sz,
                                        od_r[bi] * 2.0
                                    ),
                                    [sr, 0.0, sz],
                                    Some(sd),
                                );
                                break;
                            }
                        }
                    }
                }
            }
            pending_plane_index = false;

            // 3. Boring bar / groove clearance checks (CNC-SIM03)
            if matches!(mv.op_kind.as_str(), "bore_rough" | "bore_finish") {
                if let Some(mb) = tool_min_bore {
                    if next_dia < mb - 0.1 && next_z < z_max - 0.5 && cur_spindle == "main" {
                        push_collision(
                            "CNC-SIM03",
                            "shank_or_clearance_collision",
                            format!(
                                "Boring bar '{}' enters bore dia {:.2}mm < min_bore ({:.2}mm).",
                                cur_tool.as_deref().unwrap_or("bar"),
                                next_dia,
                                mb
                            ),
                            [next_dia * 0.5, 0.0, next_z],
                            Some(next_dia),
                        );
                    }
                }
                if let Some(mr) = tool_max_reach {
                    let reach_used = if cur_spindle == "main" {
                        (part_front_z - next_z).max(0.0)
                    } else {
                        (next_z - part_rear_z).max(0.0)
                    };
                    if reach_used > mr + 0.1 && mv.kind == "linear" {
                        push_collision(
                            "CNC-SIM03",
                            "shank_or_clearance_collision",
                            format!(
                                "Boring bar '{}' reach {:.2}mm exceeds max_reach ({:.2}mm).",
                                cur_tool.as_deref().unwrap_or("bar"),
                                reach_used,
                                mr
                            ),
                            [next_dia * 0.5, 0.0, next_z],
                            Some(next_dia),
                        );
                    }
                }
            }

            // 4. Material removal (1D profile + 3D voxel grid)
            match mv.kind.as_str() {
                "linear" | "arc_cw" | "arc_ccw" if !is_non_cutting_ref => {
                    let r0 = cur_dia * 0.5;
                    let r1 = next_dia * 0.5;
                    let za = cur_z.min(next_z);
                    let zb = cur_z.max(next_z);
                    let is_arc = matches!(mv.kind.as_str(), "arc_cw" | "arc_ccw") && mv.r.is_some();
                    let arc_rad = mv.r.unwrap_or(0.0).abs();
                    let is_cw = mv.kind == "arc_cw";

                    if mv.op_kind == "face" || mv.op_kind == "back_face" {
                        if cur_spindle == "sub" || mv.op_kind == "back_face" {
                            for i in 0..n_bins {
                                if z_bins[i] < next_z - 0.05 {
                                    od_r[i] = 0.0;
                                    id_r[i] = 0.0;
                                }
                            }
                            grid.clear_beyond_z(next_z, false);
                            part_rear_z = part_rear_z.max(next_z);
                        } else {
                            for i in 0..n_bins {
                                if z_bins[i] > next_z + 0.05 {
                                    od_r[i] = 0.0;
                                    id_r[i] = 0.0;
                                }
                            }
                            grid.clear_beyond_z(next_z, true);
                            part_front_z = part_front_z.min(next_z);
                        }
                        turn_dirty_for_cad = true;
                    } else if mv.op_kind == "part_off" {
                        if r1 <= 1.0 {
                            let cut_z = mv.meta["physical_at_z_mm"].as_f64().unwrap_or(next_z - blade_z_shift);
                            for i in 0..n_bins {
                                if z_bins[i] < cut_z + 0.05 {
                                    od_r[i] = 0.0;
                                    id_r[i] = 0.0;
                                }
                            }
                            grid.clear_beyond_z(cut_z, false);
                            part_rear_z = part_rear_z.max(cut_z);
                            turn_dirty_for_cad = true;
                        }
                    } else if mv.op_kind == "groove" {
                        let gza = next_z - tool_width;
                        let gzb = next_z;
                        let z_pad = bin_size * 0.55;
                        if is_id_groove {
                            for i in 0..n_bins {
                                if z_bins[i] >= gza - z_pad && z_bins[i] <= gzb + z_pad && od_r[i] > 0.0 {
                                    let rv = r1.min(od_r[i]);
                                    if rv > id_r[i] {
                                        id_r[i] = rv;
                                        id_machined[i] = true;
                                    }
                                }
                            }
                            grid.carve_turn_id(gza, gzb, |_| r1);
                        } else {
                            for i in 0..n_bins {
                                if z_bins[i] >= gza - 0.05
                                    && z_bins[i] <= gzb + 0.05
                                    && od_r[i] > 0.0
                                    && r1 < od_r[i]
                                {
                                    od_r[i] = r1;
                                    od_machined[i] = true;
                                }
                            }
                            grid.carve_turn_od(gza, gzb, |_| r1);
                        }
                        turn_dirty_for_cad = true;
                    } else if matches!(mv.op_kind.as_str(), "bore_rough" | "bore_finish") {
                        let r_fn = |z: f64| {
                            if (next_z - cur_z).abs() < 1e-4 {
                                r0.max(r1)
                            } else if is_arc {
                                eval_lathe_arc_radius_at_z(z, r0, cur_z, r1, next_z, arc_rad, is_cw)
                            } else {
                                let t = ((z - cur_z) / (next_z - cur_z)).clamp(0.0, 1.0);
                                r0 + (r1 - r0) * t
                            }
                        };
                        for i in 0..n_bins {
                            let z = z_bins[i];
                            if z >= za - 0.05 && z <= zb + 0.05 && od_r[i] > 0.0 {
                                let rv = r_fn(z).min(od_r[i]);
                                if rv > id_r[i] {
                                    id_r[i] = rv;
                                    id_machined[i] = true;
                                }
                            }
                        }
                        grid.carve_turn_id(za, zb, r_fn);
                        turn_dirty_for_cad = true;
                    } else {
                        // General OD turning (turn_rough / turn_finish / chamfers / fillets)
                        let r_fn = |z: f64| {
                            if (next_z - cur_z).abs() < 1e-4 {
                                r0.min(r1)
                            } else if is_arc {
                                eval_lathe_arc_radius_at_z(z, r0, cur_z, r1, next_z, arc_rad, is_cw)
                            } else {
                                let t = ((z - cur_z) / (next_z - cur_z)).clamp(0.0, 1.0);
                                r0 + (r1 - r0) * t
                            }
                        };
                        if (zb - za) > 1e-3 {
                            for i in 0..n_bins {
                                let z = z_bins[i];
                                if z >= za - 0.05 && z <= zb + 0.05 && od_r[i] > 0.0 {
                                    let rv = r_fn(z);
                                    if rv < od_r[i] {
                                        od_r[i] = rv;
                                        od_machined[i] = true;
                                    }
                                }
                            }
                            grid.carve_turn_od(za, zb, r_fn);
                            turn_dirty_for_cad = true;
                        }
                    }
                }
                "cycle_drill" | "cycle_peck" | "cycle_tap" => {
                    let depth = mv.meta["depth_mm"].as_f64().unwrap_or(next_z.abs()).abs();
                    if let Some(md) = tool_max_depth {
                        if depth > md + 0.1 {
                            push_collision(
                                "CNC-SIM03",
                                "shank_or_clearance_collision",
                                format!(
                                    "Axial '{}' depth ({:.2}mm) exceeds tool '{}' max_depth ({:.2}mm).",
                                    mv.op_kind,
                                    depth,
                                    cur_tool.as_deref().unwrap_or("drill"),
                                    md
                                ),
                                [0.0, 0.0, next_z],
                                Some(tool_dia),
                            );
                        }
                    }
                    let drill_r = tool_dia * 0.5;
                    let (za, zb) = if cur_spindle == "sub" {
                        (cur_z.min(next_z), cur_z.max(next_z))
                    } else {
                        (next_z.min(z_max), z_max)
                    };
                    for i in 0..n_bins {
                        if z_bins[i] >= za - 0.05 && z_bins[i] <= zb + 0.05 && od_r[i] > 0.0 {
                            let rv = drill_r.min(od_r[i]);
                            if rv > id_r[i] {
                                id_r[i] = rv;
                                id_machined[i] = true;
                            }
                        }
                    }
                    grid.carve_turn_id(za, zb, |_| drill_r);
                    turn_dirty_for_cad = true;
                }
                "cycle_thread" => {
                    let z_s = mv.meta["z_start_mm"].as_f64().unwrap_or(cur_z);
                    let z_e = mv.meta["z_end_mm"].as_f64().unwrap_or(next_z);
                    let major = mv.meta["major_dia_mm"].as_f64().unwrap_or(cur_dia);
                    let pitch = mv.meta["pitch_mm"].as_f64().unwrap_or(1.5);
                    let pitch_r = (major - 0.65 * pitch) * 0.5;
                    let za = z_s.min(z_e);
                    let zb = z_s.max(z_e);
                    for i in 0..n_bins {
                        if z_bins[i] >= za && z_bins[i] <= zb && od_r[i] > 0.0 {
                            if pitch_r < od_r[i] {
                                od_r[i] = pitch_r;
                                od_machined[i] = true;
                            }
                        }
                    }
                    grid.carve_turn_od(za, zb, |_| pitch_r);
                    turn_dirty_for_cad = true;
                }
                _ => {}
            }

            let wp_lbl = if cur_spindle == "sub" {
                "Sub-Spindle Op 2".to_string()
            } else {
                "Turning (Main)".to_string()
            };

            let (turn_arc_center, turn_arc_sweep) =
                match crate::simulate::compute_lathe_arc_geom(mv, cur_dia * 0.5, cur_z, next_dia * 0.5, next_z) {
                    Some((c, sw)) => (Some(c), Some(sw)),
                    None => (None, None),
                };

            let (feed_mm_min, spindle_rpm, work_offset, active_g_code, _retract_mode) =
                modals.take_for_segment(mv, seg_idx, true);
            segments.push(SimSegment {
                index: seg_idx,
                kind: seg_kind.to_string(),
                setup_index: sm.index,
                step_index: mv.step_index,
                step_title: mv.step_title.clone(),
                op_kind: mv.op_kind.clone(),
                tool_name: cur_tool.clone(),
                source_line: mv.source_line,
                gcode_line: mv.gcode_line,
                from: [r2(cur_dia * 0.5), 0.0, r2(cur_z)],
                to: [r2(next_dia * 0.5), 0.0, r2(next_z)],
                from_dia: Some(r2(cur_dia)),
                to_dia: Some(r2(next_dia)),
                collision: seg_hit,
                pause_reason: None,
                released_clamps: Vec::new(),
                checkpoint: None,
                tool_axis: Some([r4(next_axis[0]), r4(next_axis[1]), r4(next_axis[2])]),
                from_tool_axis: Some([r4(from_axis[0]), r4(from_axis[1]), r4(from_axis[2])]),
                rotary_deg: Some([0.0, r2(next_rotary[1]), r2(next_rotary[2])]),
                work_plane: Some(wp_lbl),
                tailstock_state: None,
                tailstock_z: None,
                mode: None,
                controller_code: None,
                is_checkpoint: None,
                arc_center: turn_arc_center,
                arc_sweep_rad: turn_arc_sweep,
                feed_mm_min,
                spindle_rpm,
                work_offset,
                active_g_code,
                retract_mode: None,
            });

            if mv.kind == "cycle_thread" {
                let zr = mv.meta["z_start_mm"].as_f64().unwrap_or(cur_z);
                cur_pos = [cur_dia * 0.5, 0.0, zr];
            } else if matches!(mv.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap") {
                cur_dia = next_dia;
                let zr = mv.meta["retract_z_mm"].as_f64().unwrap_or(cur_z);
                cur_pos = [next_dia * 0.5, 0.0, zr];
            } else {
                cur_dia = next_dia;
                cur_pos = [next_dia * 0.5, 0.0, next_z];
            }
            cur_axis = next_axis;
            cur_rotary = next_rotary;
        } else {
            // ================================================================
            // B/C-AXIS 3+2 MILLING SIMULATION (3D VOXELS + 3D BOOLEAN CSG)
            // ================================================================
            let next_pos = [
                mv.x.unwrap_or(cur_pos[0]),
                mv.y.unwrap_or(cur_pos[1]),
                mv.z.unwrap_or(cur_pos[2]),
            ];
            let from_axis = cur_axis;
            let next_axis = if mv.tx.is_some() || mv.ty.is_some() || mv.tz.is_some() {
                v_norm([
                    mv.tx.unwrap_or(0.0),
                    mv.ty.unwrap_or(0.0),
                    mv.tz.unwrap_or(1.0),
                ])
            } else {
                cur_axis
            };
            let next_rotary = [
                mv.a.unwrap_or(cur_rotary[0]),
                mv.b.unwrap_or(cur_rotary[1]),
                mv.c.unwrap_or(cur_rotary[2]),
            ];
            let seg_wp = mv
                .work_plane
                .clone()
                .or_else(|| mv.meta["work_plane"].as_str().map(str::to_string))
                .or_else(|| cur_work_plane.clone());
            if let Some(ref wp_n) = seg_wp {
                if work_planes.iter().all(|w| w.name != *wp_n) {
                    record_work_plane(
                        &mut work_planes,
                        &mut seen_planes,
                        wp_n.clone(),
                        next_rotary[0],
                        next_rotary[1],
                        next_rotary[2],
                        [0.0, 0.0, 0.0],
                        next_axis,
                    );
                }
            }

            let tool = ToolAssemblyMt::from_program(prog, tools, cur_tool.as_deref());
            let is_drill_cycle =
                matches!(mv.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap");
            let is_cutting = matches!(
                mv.kind.as_str(),
                "linear" | "arc_cw" | "arc_ccw" | "cycle_drill" | "cycle_peck" | "cycle_tap"
            );
            let is_wall_mill = matches!(
                mv.op_kind.as_str(),
                "pocket" | "rest_pocket" | "profile_outside" | "profile_inside" | "slot"
            );

            let drill_entry_pt = if is_drill_cycle {
                meta_vec3(&mv.meta, "entry_xyz")
                    .or_else(|| meta_vec3(&mv.meta, "r_plane_pt"))
                    .unwrap_or_else(|| {
                        let depth = mv.meta["depth_mm"].as_f64().unwrap_or(10.0).abs();
                        let clr = mv.meta["r_clearance_mm"].as_f64().unwrap_or(2.0).abs();
                        v_add(next_pos, v_scale(next_axis, depth + clr))
                    })
            } else {
                cur_pos
            };

            let (seg_from_pt, seg_to_pt, chords): ([f64; 3], [f64; 3], Vec<([f64; 3], [f64; 3])>) =
                if is_drill_cycle {
                    (drill_entry_pt, next_pos, vec![(drill_entry_pt, next_pos)])
                } else if matches!(mv.kind.as_str(), "arc_cw" | "arc_ccw") {
                    let pts = expand_arc_3d(mv, cur_pos, next_pos, next_axis, grid.cell_max);
                    let mut ch = Vec::with_capacity(pts.len());
                    let mut prev = cur_pos;
                    for pt in pts {
                        ch.push((prev, pt));
                        prev = pt;
                    }
                    (cur_pos, next_pos, ch)
                } else {
                    (cur_pos, next_pos, vec![(cur_pos, next_pos)])
                };

            let rapid_inset = (grid.cell_max * 0.55).max(0.45);
            let holder_inset = (grid.cell_max * 0.50).max(0.40);
            let shank_margin = (grid.cell_max * 0.65).max(0.50);

            let is_clearance_index_arc = mv.kind == "rapid"
                && (pending_plane_index || mv.meta["clearance_index"].as_bool().unwrap_or(false))
                && point_outside_stock_margin(cur_pos, 1.5)
                && point_outside_stock_margin(next_pos, 4.0);
            pending_plane_index = false;

            // 1. Rapid into uncut 3D bar/workpiece (CNC-SIM01)
            if mv.kind == "rapid" {
                let mv_vec = v_sub(next_pos, cur_pos);
                let dist = v_len(mv_vec);
                let pure_axis_retract = dist > 1e-5
                    && (v_dot(mv_vec, next_axis) / dist > 0.94
                        || v_dot(mv_vec, from_axis) / dist > 0.94);
                if !pure_axis_retract && !is_clearance_index_arc && dist > 1e-5 {
                    let check_r = (tool.radius - rapid_inset).max(0.2);
                    let steps =
                        ((dist / (grid.cell_max * 0.8).max(1.0)).ceil() as usize).clamp(1, 80);
                    for s in 1..=steps {
                        let t = (s as f64) / (steps as f64);
                        let p = v_lerp(cur_pos, next_pos, t);
                        let u = v_norm(v_lerp(from_axis, next_axis, t));
                        if let Some(hit) = grid.cylinder_hits_stock(
                            p,
                            u,
                            rapid_inset.min(tool.flute_len * 0.5),
                            tool.flute_len,
                            check_r,
                        ) {
                            push_collision(
                                "CNC-SIM01",
                                "rapid_into_stock",
                                format!(
                                    "INTEGREX milling rapid G00 with '{}' collides with uncut stock at ({:.1}, {:.1}, {:.1})mm.",
                                    cur_tool.as_deref().unwrap_or("tool"),
                                    hit[0],
                                    hit[1],
                                    hit[2]
                                ),
                                hit,
                                None,
                            );
                            break;
                        }
                    }
                }
            } else if is_drill_cycle {
                let check_r = (tool.radius - rapid_inset).max(0.2);
                if let Some(hit) = grid.disk_hits_stock(drill_entry_pt, next_axis, check_r) {
                    push_collision(
                        "CNC-SIM01",
                        "rapid_into_stock",
                        format!(
                            "INTEGREX drill R-plane with '{}' rapids into uncut stock at ({:.1}, {:.1}, {:.1})mm.",
                            cur_tool.as_deref().unwrap_or("tool"),
                            hit[0],
                            hit[1],
                            hit[2]
                        ),
                        hit,
                        None,
                    );
                }
            }

            // 2. Main/Sub chuck collision check (CNC-SIM02)
            'chuck_loop: for (ci, &(c0, c1)) in chords.iter().enumerate() {
                let frac0 = (ci as f64) / (chords.len() as f64);
                let frac1 = ((ci + 1) as f64) / (chords.len() as f64);
                let dist = v_len(v_sub(c1, c0));
                let (start_s, steps) = if is_clearance_index_arc {
                    (1usize, 1usize)
                } else {
                    (0usize, ((dist / 3.0).ceil() as usize).clamp(1, 40))
                };
                for s in start_s..=steps {
                    let st = (s as f64) / (steps as f64);
                    let p = v_lerp(c0, c1, st);
                    let u = v_norm(v_lerp(from_axis, next_axis, frac0 + (frac1 - frac0) * st));
                    if let Some((who, chuck_name, hit)) = check_mill_assembly_chuck_hit(
                        p,
                        u,
                        tool,
                        jaw_face_z,
                        sub_jaw_face_z,
                        has_sub_spindle,
                        cur_spindle == "sub",
                        chuck_r,
                        jaw_margin,
                    ) {
                        push_collision(
                            "CNC-SIM02",
                            "workholding_collision",
                            format!(
                                "INTEGREX {} of '{}' collides with {} at ({:.1}, {:.1}, {:.1})mm.",
                                who,
                                cur_tool.as_deref().unwrap_or("tool"),
                                chuck_name,
                                hit[0],
                                hit[1],
                                hit[2]
                            ),
                            hit,
                            None,
                        );
                        break 'chuck_loop;
                    }
                }
            }

            // 3. Shank / stepped tool holder collision into uncut 3D bar (CNC-SIM03)
            let check_shank_r = (tool.shank_radius - holder_inset * 0.7).max(0.2);
            let check_holder_r = (tool.holder_radius - holder_inset).max(1.0);
            'holder_loop: for (ci, &(c0, c1)) in chords.iter().enumerate() {
                let frac0 = (ci as f64) / (chords.len() as f64);
                let frac1 = ((ci + 1) as f64) / (chords.len() as f64);
                let dist = v_len(v_sub(c1, c0));
                let (start_s, steps) = if is_drill_cycle || is_clearance_index_arc {
                    (1usize, 1usize)
                } else {
                    (0usize, ((dist / 3.0).ceil() as usize).clamp(1, 32))
                };
                for s in start_s..=steps {
                    let st = (s as f64) / (steps as f64);
                    let p = v_lerp(c0, c1, st);
                    let u = v_norm(v_lerp(from_axis, next_axis, frac0 + (frac1 - frac0) * st));
                    if (is_wall_mill || is_drill_cycle || tool.shank_radius > tool.radius + 0.15)
                        && tool.reach > tool.flute_len + shank_margin
                    {
                        if let Some(hit) = grid.cylinder_hits_stock(
                            p,
                            u,
                            tool.flute_len + shank_margin,
                            tool.reach,
                            check_shank_r,
                        ) {
                            push_collision(
                                "CNC-SIM03",
                                "shank_or_clearance_collision",
                                format!(
                                    "INTEGREX non-cutting shank of '{}' hits uncut stock at ({:.1}, {:.1}, {:.1})mm.",
                                    cur_tool.as_deref().unwrap_or("tool"),
                                    hit[0],
                                    hit[1],
                                    hit[2]
                                ),
                                hit,
                                None,
                            );
                            break 'holder_loop;
                        }
                    }
                    if let Some(hit) = grid.cylinder_hits_stock(
                        p,
                        u,
                        tool.reach + holder_inset,
                        tool.reach + tool.holder_len,
                        check_holder_r,
                    ) {
                        push_collision(
                            "CNC-SIM03",
                            "shank_or_clearance_collision",
                            format!(
                                "INTEGREX tool holder of '{}' (dia {:.1}mm) hits uncut stock at ({:.1}, {:.1}, {:.1})mm.",
                                cur_tool.as_deref().unwrap_or("tool"),
                                tool.holder_radius * 2.0,
                                hit[0],
                                hit[1],
                                hit[2]
                            ),
                            hit,
                            None,
                        );
                        break 'holder_loop;
                    }
                }
            }

            // 4. 3D Volumetric carving + Inline Cutting Physics (SIM04/05) + 3D Boolean CSG subtraction
            if is_cutting {
                let mut move_carve_stats = CarveStats3D::default();
                let mut move_peak_ae = 0.0f64;
                let mut move_peak_ap = 0.0f64;
                let mut peak_ae_ap = 0.0f64;
                for (ci, &(c0, c1)) in chords.iter().enumerate() {
                    let frac0 = (ci as f64) / (chords.len() as f64);
                    let frac1 = ((ci + 1) as f64) / (chords.len() as f64);
                    let u0 = v_norm(v_lerp(from_axis, next_axis, frac0));
                    let u1 = v_norm(v_lerp(from_axis, next_axis, frac1));
                    let sub_st = grid.carve_5axis_segment(c0, u0, c1, u1, tool);
                    let sub_ae = sub_st.actual_ae_mm(tool.radius);
                    let sub_ap = sub_st.max_ap_mm;
                    let sub_prod = sub_ae * sub_ap;
                    if sub_prod > peak_ae_ap {
                        peak_ae_ap = sub_prod;
                        move_peak_ae = sub_ae;
                        move_peak_ap = sub_ap;
                    }
                    move_carve_stats.merge(&sub_st);
                }

                let is_indexed_live_mill = !in_rtcp
                    && mv.op_kind != "sampled_5axis"
                    && !mv.meta["rtcp"].as_bool().unwrap_or(false)
                    && v_dot(from_axis, next_axis) > 0.9999
                    && (next_rotary[0] - cur_rotary[0]).abs() < 0.05
                    && (next_rotary[1] - cur_rotary[1]).abs() < 0.05
                    && (next_rotary[2] - cur_rotary[2]).abs() < 0.05;

                if is_indexed_live_mill {
                    let tf_opt = cur_tool.as_deref().and_then(|n| prog.tools.get(n));
                    if let Some(msg) = evaluate_sim04_illegal_plunge(
                        mv,
                        cur_pos,
                        next_pos,
                        next_axis,
                        cur_tool.as_deref(),
                        tf_opt,
                        &move_carve_stats,
                    ) {
                        push_collision("CNC-SIM04", "illegal_axial_plunge", msg, next_pos, None);
                    }
                    if let Some(msg) = evaluate_sim05_engagement_spike(
                        mv,
                        cur_pos,
                        next_pos,
                        next_axis,
                        cur_tool.as_deref(),
                        &move_carve_stats,
                        move_peak_ae,
                        move_peak_ap,
                        &planned_eng_by_line,
                        &planned_eng_by_step_op,
                    ) {
                        push_collision(
                            "CNC-SIM05",
                            "unplanned_engagement_spike",
                            msg,
                            next_pos,
                            None,
                        );
                    }
                }
            }

            if let Some(cad5_ev) = decode_cad5_event(&mv.meta) {
                flush_cad_solid(
                    &mut cad_solid,
                    &mut turn_dirty_for_cad,
                    &mut mill_dirty_for_cad,
                    &z_bins,
                    &od_r,
                    &id_r,
                    &od_machined,
                    &id_machined,
                    &applied_mill_events,
                );
                cad_solid = apply_cad5_event(&cad_solid, &cad5_ev);
                applied_mill_events.push(cad5_ev);
                mill_dirty_for_cad = true;
            }

            let arc3d = crate::simulate_mill5::arc_geom_3d(mv, seg_from_pt, seg_to_pt, next_axis);
            let (feed_mm_min, spindle_rpm, work_offset, active_g_code, retract_mode) =
                modals.take_for_segment(mv, seg_idx, true);
            segments.push(SimSegment {
                index: seg_idx,
                kind: seg_kind.to_string(),
                setup_index: sm.index,
                step_index: mv.step_index,
                step_title: mv.step_title.clone(),
                op_kind: mv.op_kind.clone(),
                tool_name: cur_tool.clone(),
                source_line: mv.source_line,
                gcode_line: mv.gcode_line,
                from: [r2(seg_from_pt[0]), r2(seg_from_pt[1]), r2(seg_from_pt[2])],
                to: [r2(seg_to_pt[0]), r2(seg_to_pt[1]), r2(seg_to_pt[2])],
                from_dia: None,
                to_dia: None,
                collision: seg_hit,
                pause_reason: None,
                released_clamps: Vec::new(),
                checkpoint: None,
                tool_axis: Some([r4(next_axis[0]), r4(next_axis[1]), r4(next_axis[2])]),
                from_tool_axis: Some([r4(from_axis[0]), r4(from_axis[1]), r4(from_axis[2])]),
                rotary_deg: Some([r2(next_rotary[0]), r2(next_rotary[1]), r2(next_rotary[2])]),
                work_plane: seg_wp,
                tailstock_state: None,
                tailstock_z: None,
                mode: None,
                controller_code: None,
                is_checkpoint: None,
                arc_center: arc3d.map(|(c, _)| c),
                arc_sweep_rad: arc3d.map(|(_, s)| s),
                feed_mm_min,
                spindle_rpm,
                work_offset,
                active_g_code,
                retract_mode,
            });

            cur_pos = if is_drill_cycle {
                meta_vec3(&mv.meta, "retract_xyz").unwrap_or(drill_entry_pt)
            } else {
                next_pos
            };
            cur_dia = cur_pos[0].hypot(cur_pos[1]) * 2.0;
            cur_axis = next_axis;
            cur_rotary = next_rotary;
        }
    }

    let final_voxels_b64 = grid.encode_b64();
    flush_cad_solid(
        &mut cad_solid,
        &mut turn_dirty_for_cad,
        &mut mill_dirty_for_cad,
        &z_bins,
        &od_r,
        &id_r,
        &od_machined,
        &id_machined,
        &applied_mill_events,
    );
    let final_cad_mesh = if mill_dirty_for_cad {
        cad_solid.to_cad_mesh()
    } else {
        last_cad_mesh
    };
    if let Some((prev_idx, prev_title)) = last_step {
        let after_seg = segments.len().saturating_sub(1);
        step_snapshots.push(Mill5StepSnapshot {
            step_index: prev_idx,
            step_title: prev_title.clone(),
            after_segment: after_seg,
            voxels_b64: final_voxels_b64.clone(),
        });
        cad_step_meshes.push(Mill5CadStepMesh {
            step_index: prev_idx,
            step_title: prev_title,
            after_segment: after_seg,
            mesh: final_cad_mesh.clone(),
        });
    }

    let fixture = Mill5FixtureInfo {
        fixture_type: "mill_turn_chucks".to_string(),
        base_z_mm: r2(jaw_face_z),
        top_z_mm: r2(sub_jaw_face_z),
        size_xy: [r2(stock_dia), r2(grip_len)],
        trunnion_dia_mm: r2(chuck_dia),
        clearance_sphere_rad_mm: r2(clearance_sphere_rad),
    };

    let referencing = Some(crate::simulate::build_millturn_referencing_plan(
        exp_setup,
        sm,
        stock_dia,
        stock_min[2],
        stock_max[2],
        jaw_face_z,
    ));

    SetupSimulation {
        setup_index: sm.index,
        title: sm.title.clone(),
        orientation: sm.orientation.clone(),
        gcode_program_key: None,
        tools: tools.clone(),
        segments,
        profiles: crate::simulate::extract_setup_profiles(prog, exp_setup),
        lathe: None,
        mill: None,
        mill5: Some(Mill5SimData {
            resolution: res.as_str().to_string(),
            stock_form,
            stock_across_flats_mm: if stock_spec.is_hex_bar {
                Some(r2(stock_spec.across_flats_mm))
            } else {
                None
            },
            stock_min: [r2(stock_min[0]), r2(stock_min[1]), r2(stock_min[2])],
            stock_max: [r2(stock_max[0]), r2(stock_max[1]), r2(stock_max[2])],
            nx: grid.nx,
            ny: grid.ny,
            nz: grid.nz,
            initial_voxels_b64,
            final_voxels_b64,
            kinematics: "integrex_mill_turn_bc".to_string(),
            fixture,
            work_planes,
            step_snapshots,
            cad: Some(Mill5CadModel {
                initial_mesh: initial_cad_mesh,
                step_meshes: cad_step_meshes,
                final_mesh: final_cad_mesh,
            }),
        }),
        referencing,
        under_supports: Vec::new(),
    }
}

// ============================================================================
// UNIT TESTS
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;
    use crate::compiler_mill5::work_plane_basis;
    use crate::diagnostics::SourceSpan;
    use crate::simulate_mill5::decode_voxels_bitpacked_b64;
    use crate::units::Quantity;
    use serde_json::json;

    fn sample_voxel(m5: &Mill5SimData, b64: &str, p: [f64; 3]) -> bool {
        let bytes = decode_voxels_bitpacked_b64(b64);
        let sx = m5.stock_max[0] - m5.stock_min[0];
        let sy = m5.stock_max[1] - m5.stock_min[1];
        let sz = m5.stock_max[2] - m5.stock_min[2];
        let ix = (((p[0] - m5.stock_min[0]) / sx) * m5.nx as f64)
            .floor()
            .clamp(0.0, (m5.nx - 1) as f64) as usize;
        let iy = (((p[1] - m5.stock_min[1]) / sy) * m5.ny as f64)
            .floor()
            .clamp(0.0, (m5.ny - 1) as f64) as usize;
        let iz = (((p[2] - m5.stock_min[2]) / sz) * m5.nz as f64)
            .floor()
            .clamp(0.0, (m5.nz - 1) as f64) as usize;
        let idx = (iz * m5.ny + iy) * m5.nx + ix;
        (bytes[idx >> 3] & (1u8 << (idx & 7))) != 0
    }

    fn base_mt_program() -> (ExpandedProgram, ExpandedSetup, BTreeMap<String, SimToolInfo>) {
        let mut stock = HashMap::new();
        stock.insert("form".into(), EvalVal::Ident("bar".into()));
        stock.insert("dia".into(), EvalVal::Qty(Quantity::dia(64.0)));
        stock.insert("stick_out".into(), EvalVal::Qty(Quantity::mm(95.0)));

        let mut t_turn = HashMap::new();
        t_turn.insert("type".into(), EvalVal::Ident("od_turn".into()));

        let mut t_em = HashMap::new();
        t_em.insert("type".into(), EvalVal::Ident("flat_end_mill".into()));
        t_em.insert("dia".into(), EvalVal::Qty(Quantity::mm(10.0)));
        t_em.insert("flute_len".into(), EvalVal::Qty(Quantity::mm(22.0)));
        t_em.insert("reach".into(), EvalVal::Qty(Quantity::mm(40.0)));
        t_em.insert("holder_dia".into(), EvalVal::Qty(Quantity::mm(36.0)));
        t_em.insert("holder_len".into(), EvalVal::Qty(Quantity::mm(42.0)));

        let mut t_drill = HashMap::new();
        t_drill.insert("type".into(), EvalVal::Ident("twist_drill".into()));
        t_drill.insert("dia".into(), EvalVal::Qty(Quantity::mm(6.0)));
        t_drill.insert("flute_len".into(), EvalVal::Qty(Quantity::mm(30.0)));
        t_drill.insert("reach".into(), EvalVal::Qty(Quantity::mm(44.0)));
        t_drill.insert("holder_dia".into(), EvalVal::Qty(Quantity::mm(32.0)));
        t_drill.insert("holder_len".into(), EvalVal::Qty(Quantity::mm(40.0)));

        let mut tools_map = HashMap::new();
        tools_map.insert("cnmg".into(), t_turn);
        tools_map.insert("em10".into(), t_em);
        tools_map.insert("d6".into(), t_drill);

        let mut machine = HashMap::new();
        machine.insert("kinematics".into(), EvalVal::Ident("integrex_mill_turn_bc".into()));
        machine.insert("has_sub_spindle".into(), EvalVal::Bool(true));
        machine.insert("clearance_sphere_rad".into(), EvalVal::Qty(Quantity::mm(150.0)));

        let mut wh = HashMap::new();
        wh.insert("main_chuck".into(), EvalVal::Ident("hard_3jaw".into()));
        wh.insert("grip_len".into(), EvalVal::Qty(Quantity::mm(25.0)));
        wh.insert("jaw_face_z".into(), EvalVal::Qty(Quantity::mm(-95.0)));
        wh.insert("sub_spindle".into(), EvalVal::Bool(true));
        wh.insert("sub_jaw_face_z".into(), EvalVal::Qty(Quantity::mm(120.0)));

        let setup = ExpandedSetup {
            index: 1,
            title: "INTEGREX Drive Hub".into(),
            orientation: "+Z".into(),
            workholding: wh,
            datum: HashMap::new(),
            safety: HashMap::new(),
            steps: Vec::new(),
            span: SourceSpan::new(1, 1),
        };

        let prog = ExpandedProgram {
            spec_version: "1.0".into(),
            name: "test_integrex".into(),
            flavor: "mill_turn".into(),
            units: "mm".into(),
            material: "4140".into(),
            hardness_hb: None,
            author: String::new(),
            tool_order: None,
            params: HashMap::new(),
            machine,
            stock,
            tools: tools_map,
            tools_declared: Vec::new(),
            tool_declared_slots: HashMap::new(),
            profiles: HashMap::new(),
            contours: HashMap::new(),
            points: HashMap::new(),
            setups: vec![setup.clone()],
        };
        let sim_tools = build_tool_info_mt(&prog);
        (prog, setup, sim_tools)
    }

    #[test]
    fn turned_shaft_plus_radial_flat_and_45deg_port_cad_and_voxels() {
        let (prog, setup, tools) = base_mt_program();
        let (u90, v90, w90) = work_plane_basis(0.0, 90.0, 0.0);
        let (u45, v45, w45) = work_plane_basis(0.0, 45.0, 270.0);

        let moves = vec![
            // Step 1: Turn OD stepped shaft (dia 64 -> 44mm from Z=0 to Z=-45mm)
            Move {
                kind: "tool_change".into(),
                tool_name: Some("cnmg".into()),
                step_index: 1,
                step_title: "Turn OD".into(),
                op_kind: "turn_finish".into(),
                source_line: 10,
                ..Move::default()
            },
            Move {
                kind: "mode_turn".into(),
                step_index: 1,
                step_title: "Turn OD".into(),
                op_kind: "turn_finish".into(),
                source_line: 10,
                ..Move::default()
            },
            Move {
                kind: "rapid".into(),
                dia: Some(44.0),
                z: Some(2.0),
                step_index: 1,
                step_title: "Turn OD".into(),
                op_kind: "turn_finish".into(),
                source_line: 11,
                ..Move::default()
            },
            Move {
                kind: "linear".into(),
                dia: Some(44.0),
                z: Some(-45.0),
                step_index: 1,
                step_title: "Turn OD".into(),
                op_kind: "turn_finish".into(),
                source_line: 12,
                ..Move::default()
            },
            Move {
                kind: "rapid".into(),
                dia: Some(72.0),
                z: Some(-45.0),
                step_index: 1,
                step_title: "Turn OD".into(),
                op_kind: "turn_finish".into(),
                source_line: 13,
                ..Move::default()
            },
            // Step 2: B=90 deg radial flat on +X + 45 deg angled port on -Y
            Move {
                kind: "tool_change".into(),
                tool_name: Some("em10".into()),
                step_index: 2,
                step_title: "B-Axis Mill".into(),
                op_kind: "pocket".into(),
                source_line: 20,
                ..Move::default()
            },
            Move {
                kind: "work_plane_on".into(),
                work_plane: Some("Radial Flat B90".into()),
                b: Some(90.0),
                c: Some(0.0),
                tx: Some(w90[0]),
                ty: Some(w90[1]),
                tz: Some(w90[2]),
                meta: json!({ "origin": [32.0, 0.0, -65.0], "axis": w90 }),
                step_index: 2,
                step_title: "B-Axis Mill".into(),
                op_kind: "work_plane".into(),
                source_line: 21,
                ..Move::default()
            },
            Move {
                kind: "rapid".into(),
                x: Some(45.0),
                y: Some(0.0),
                z: Some(-65.0),
                b: Some(90.0),
                c: Some(0.0),
                tx: Some(w90[0]),
                ty: Some(w90[1]),
                tz: Some(w90[2]),
                meta: json!({ "mt_mode": "mill" }),
                step_index: 2,
                step_title: "B-Axis Mill".into(),
                op_kind: "pocket".into(),
                source_line: 22,
                ..Move::default()
            },
            Move {
                kind: "linear".into(),
                x: Some(26.0),
                y: Some(0.0),
                z: Some(-65.0),
                b: Some(90.0),
                c: Some(0.0),
                tx: Some(w90[0]),
                ty: Some(w90[1]),
                tz: Some(w90[2]),
                meta: json!({
                    "mt_mode": "mill",
                    "cad5_event": {
                        "origin": [32.0, 0.0, -65.0],
                        "plane_u": u90,
                        "plane_v": v90,
                        "plane_w": w90,
                        "event": {
                            "kind": "pocket",
                            "boundary": { "shape": "rect", "cx": 0.0, "cy": 0.0, "w": 18.0, "h": 24.0, "corner_rad": 2.0 },
                            "islands": [],
                            "z_top": 0.0,
                            "z_bottom": -6.0,
                            "wall_alw": 0.0,
                            "floor_alw": 0.0
                        }
                    }
                }),
                step_index: 2,
                step_title: "B-Axis Mill".into(),
                op_kind: "pocket".into(),
                source_line: 23,
                ..Move::default()
            },
            Move {
                kind: "rapid".into(),
                x: Some(50.0),
                y: Some(0.0),
                z: Some(-65.0),
                b: Some(90.0),
                c: Some(0.0),
                tx: Some(w90[0]),
                ty: Some(w90[1]),
                tz: Some(w90[2]),
                meta: json!({ "mt_mode": "mill" }),
                step_index: 2,
                step_title: "B-Axis Mill".into(),
                op_kind: "pocket".into(),
                source_line: 24,
                ..Move::default()
            },
            // Step 3: 45-deg angled grease port (B=45, C=270)
            Move {
                kind: "tool_change".into(),
                tool_name: Some("d6".into()),
                step_index: 3,
                step_title: "45deg Grease Port".into(),
                op_kind: "drill".into(),
                source_line: 30,
                ..Move::default()
            },
            Move {
                kind: "work_plane_on".into(),
                work_plane: Some("Grease Port B45".into()),
                b: Some(45.0),
                c: Some(270.0),
                tx: Some(w45[0]),
                ty: Some(w45[1]),
                tz: Some(w45[2]),
                meta: json!({ "origin": [0.0, -22.0, -15.0], "axis": w45 }),
                step_index: 3,
                step_title: "45deg Grease Port".into(),
                op_kind: "work_plane".into(),
                source_line: 31,
                ..Move::default()
            },
            Move {
                kind: "cycle_drill".into(),
                x: Some(0.0),
                y: Some(-11.4),
                z: Some(-25.6),
                b: Some(45.0),
                c: Some(270.0),
                tx: Some(w45[0]),
                ty: Some(w45[1]),
                tz: Some(w45[2]),
                meta: json!({
                    "mt_mode": "mill",
                    "entry_xyz": [0.0, -24.1, -12.9],
                    "depth_mm": 15.0,
                    "cad5_event": {
                        "origin": [0.0, -22.0, -15.0],
                        "plane_u": u45,
                        "plane_v": v45,
                        "plane_w": w45,
                        "event": {
                            "kind": "hole",
                            "x": 0.0,
                            "y": 0.0,
                            "z_top": 0.0,
                            "depth": 15.0,
                            "dia": 6.0,
                            "hole_kind": "drill",
                            "tip_angle_deg": 118.0
                        }
                    }
                }),
                step_index: 3,
                step_title: "45deg Grease Port".into(),
                op_kind: "drill".into(),
                source_line: 32,
                ..Move::default()
            },
        ];

        let sm = SetupMotion {
            index: 1,
            title: "INTEGREX Drive Hub".into(),
            orientation: "+Z".into(),
            work_offset: "G54".into(),
            work_offsets: Vec::new(),
            station_order: None,
            g52_shift: None,
            datum_comments: Vec::new(),
            soft_jaw: None,
            flipped: false,
            setup_pause: None,
            engagement_opt: None,
            moves,
        };
        let mut cols = Vec::new();
        let sim = simulate_millturn_setup(&prog, &setup, &sm, &tools, SimResolution::High, &mut cols);
        assert!(cols.is_empty(), "clean mill-turn program had collisions: {:?}", cols);

        let m5 = sim.mill5.expect("mill5 populated");
        assert_eq!(m5.kinematics, "integrex_mill_turn_bc");
        assert_eq!(m5.fixture.fixture_type, "mill_turn_chucks");
        assert_eq!(m5.work_planes.len(), 2);

        // Voxel checks: turned OD cleared at r=28mm z=-20mm, solid core at r=16mm z=-20mm,
        // radial flat carved at x=29mm y=0 z=-65mm, untouched opposite side at x=-29mm y=0 z=-65mm
        assert!(!sample_voxel(&m5, &m5.final_voxels_b64, [28.0, 0.0, -20.0]), "turned OD must be air");
        assert!(sample_voxel(&m5, &m5.final_voxels_b64, [16.0, 0.0, -20.0]), "turned shaft core solid");
        assert!(!sample_voxel(&m5, &m5.final_voxels_b64, [29.0, 0.0, -65.0]), "radial flat must be carved");
        assert!(sample_voxel(&m5, &m5.final_voxels_b64, [-29.0, 0.0, -65.0]), "opposite flange side solid");

        // 3D Boolean CAD Solid checks
        let cad = m5.cad.expect("cad solid populated");
        assert_eq!(cad.step_meshes.len(), 3);
        assert!(cad.final_mesh.tri_count > 120, "tri_count={}", cad.final_mesh.tri_count);
        assert!(cad.final_mesh.edge_count > 60, "edge_count={}", cad.final_mesh.edge_count);
        let tags = decode_voxels_bitpacked_b64(&cad.final_mesh.tag_u8_b64);
        assert_eq!(tags.len(), cad.final_mesh.tri_count);
        assert!(tags.contains(&TAG_STOCK));
        assert!(tags.contains(&TAG_MACHINED));
        assert!(tags.contains(&TAG_HOLE));
    }

    #[test]
    fn main_chuck_collision_detected_as_sim02() {
        let (prog, setup, tools) = base_mt_program();
        let moves = vec![
            Move {
                kind: "tool_change".into(),
                tool_name: Some("cnmg".into()),
                step_index: 1,
                step_title: "Crash Chuck".into(),
                op_kind: "turn_finish".into(),
                source_line: 50,
                ..Move::default()
            },
            Move {
                kind: "linear".into(),
                dia: Some(50.0),
                z: Some(-98.0), // past jaw_face_z=-95mm!
                step_index: 1,
                step_title: "Crash Chuck".into(),
                op_kind: "turn_finish".into(),
                source_line: 51,
                ..Move::default()
            },
        ];
        let sm = SetupMotion {
            index: 1,
            title: "INTEGREX".into(),
            orientation: "+Z".into(),
            work_offset: "G54".into(),
            work_offsets: Vec::new(),
            station_order: None,
            g52_shift: None,
            datum_comments: Vec::new(),
            soft_jaw: None,
            flipped: false,
            setup_pause: None,
            engagement_opt: None,
            moves,
        };
        let mut cols = Vec::new();
        let _ = simulate_millturn_setup(&prog, &setup, &sm, &tools, SimResolution::Standard, &mut cols);
        assert!(
            cols.iter().any(|c| c.code == "CNC-SIM02"),
            "expected CNC-SIM02 chuck collision in {:?}",
            cols
        );
    }
}
