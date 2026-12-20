//! Pure-Rust 3D Volumetric 5-Axis Material-Removal & Full Tool-Assembly/Fixture Crash Simulator.
//!
//! - Proportional isotropic 3D bit-packed voxel occupancy grid per setup:
//!   - `Standard`: max axis 44 cells
//!   - `High`: max axis 60 cells (default)
//!   - `Ultra`: max axis 76 cells
//! - Supports all 5-axis stock forms: `block`, `cylinder`, `tube`, `dovetail_block`, `near_net_shape`.
//! - Analytical 3D oriented-tool capsule/cylinder sweep with true tip shapes (flat, 118° drill,
//!   90° spot/chamfer cone, hemispherical ball end mill) across arbitrary 3+2 tilted work planes
//!   and simultaneous 5-axis toolpaths.
//! - Full collision detection surfaced into `ValidationReport`:
//!   - `CNC-SIM01`: Rapid (`G00`) collision into uncut 3D stock (skipping pure `+tool_axis` retracts)
//!   - `CNC-SIM02`: Cutter or stepped tool-holder collision with 5-axis fixture (vise/riser/trunnion)
//!   - `CNC-SIM03`: Non-cutting shank or stepped tool-holder collision into uncut 3D stock
//!   - `CNC-SIM04`: Illegal axial plunge into uncut 3D stock by a non-center-cutting tool (3+2 planes)
//!   - `CNC-SIM05`: Unplanned cutting engagement spike (`actual_ae * actual_ap > 1.6x` planned, 3+2 planes)

use std::collections::{BTreeMap, HashMap, HashSet};

use serde::{Deserialize, Serialize};

use crate::cad_csg3d::{
    apply_cad5_event, box_solid, cylinder_solid, decode_cad5_event, dovetail_block_solid,
    tube_solid, CsgSolid, Mill5CadModel, Mill5CadStepMesh, TAG_STOCK,
};
use crate::expander::{EvalVal, ExpandedProgram, ExpandedSetup};
use crate::motion::{Move, SetupMotion};
use crate::simulate::{SetupSimulation, SimCollision, SimModalTracker, SimResolution, SimSegment, SimToolInfo};
use crate::units::Dimension;

// ============================================================================
// PUBLIC SERIALIZABLE OUTPUT STRUCTS
// ============================================================================

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Mill5WorkPlaneInfo {
    pub index: usize,
    pub name: String,
    pub tilt_a_deg: f64,
    pub tilt_b_deg: f64,
    pub rotate_c_deg: f64,
    pub origin: [f64; 3],
    pub axis: [f64; 3], // unit tool-axis vector in workpiece frame
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Mill5FixtureInfo {
    pub fixture_type: String, // "dovetail_vise" | "five_axis_vise" | "riser" | "pyramid" | "zero_point_chuck"
    pub base_z_mm: f64,
    pub top_z_mm: f64,
    pub size_xy: [f64; 2],
    pub trunnion_dia_mm: f64,
    pub clearance_sphere_rad_mm: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Mill5StepSnapshot {
    pub step_index: usize,
    pub step_title: String,
    pub after_segment: usize,
    pub voxels_b64: String, // bit-packed occupancy grid (1 bit per voxel, LSB-first, total bytes = ceil(nx*ny*nz / 8))
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Mill5SimData {
    pub resolution: String,
    pub stock_form: String, // "block" | "cylinder" | "tube" | "dovetail_block" | "near_net_shape" | "mill_turn_hex_bar"
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stock_across_flats_mm: Option<f64>,
    pub stock_min: [f64; 3],
    pub stock_max: [f64; 3],
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
    pub initial_voxels_b64: String,
    pub final_voxels_b64: String,
    pub kinematics: String, // "trunnion_ac" | "trunnion_bc" | "head_table_bc"
    pub fixture: Mill5FixtureInfo,
    pub work_planes: Vec<Mill5WorkPlaneInfo>,
    pub step_snapshots: Vec<Mill5StepSnapshot>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cad: Option<Mill5CadModel>,
}

// ============================================================================
// BIT-PACKED BASE64 ENCODING / DECODING
// ============================================================================

pub fn encode_voxels_bitpacked_b64(bits: &[u8]) -> String {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(bits.len().div_ceil(3) * 4);
    let mut i = 0;
    while i + 3 <= bits.len() {
        let n = ((bits[i] as u32) << 16) | ((bits[i + 1] as u32) << 8) | (bits[i + 2] as u32);
        out.push(TABLE[((n >> 18) & 63) as usize] as char);
        out.push(TABLE[((n >> 12) & 63) as usize] as char);
        out.push(TABLE[((n >> 6) & 63) as usize] as char);
        out.push(TABLE[(n & 63) as usize] as char);
        i += 3;
    }
    let rem = bits.len() - i;
    if rem == 1 {
        let n = (bits[i] as u32) << 16;
        out.push(TABLE[((n >> 18) & 63) as usize] as char);
        out.push(TABLE[((n >> 12) & 63) as usize] as char);
        out.push('=');
        out.push('=');
    } else if rem == 2 {
        let n = ((bits[i] as u32) << 16) | ((bits[i + 1] as u32) << 8);
        out.push(TABLE[((n >> 18) & 63) as usize] as char);
        out.push(TABLE[((n >> 12) & 63) as usize] as char);
        out.push(TABLE[((n >> 6) & 63) as usize] as char);
        out.push('=');
    }
    out
}

pub fn decode_voxels_bitpacked_b64(b64: &str) -> Vec<u8> {
    let val = |c: u8| -> u8 {
        match c {
            b'A'..=b'Z' => c - b'A',
            b'a'..=b'z' => c - b'a' + 26,
            b'0'..=b'9' => c - b'0' + 52,
            b'+' => 62,
            b'/' => 63,
            _ => 0,
        }
    };
    let b = b64.as_bytes();
    let mut raw = Vec::with_capacity(b.len() * 3 / 4);
    let mut i = 0;
    while i + 4 <= b.len() {
        let n = ((val(b[i]) as u32) << 18)
            | ((val(b[i + 1]) as u32) << 12)
            | ((val(b[i + 2]) as u32) << 6)
            | (val(b[i + 3]) as u32);
        raw.push(((n >> 16) & 0xff) as u8);
        if b[i + 2] != b'=' {
            raw.push(((n >> 8) & 0xff) as u8);
        }
        if b[i + 3] != b'=' {
            raw.push((n & 0xff) as u8);
        }
        i += 4;
    }
    raw
}

// ============================================================================
// 3D VECTOR & HELPER MATH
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
        [0.0, 0.0, 1.0]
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

/// Build an orthonormal pair `(u, v)` perpendicular to unit vector `n`.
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

// ============================================================================
// TOOL ASSEMBLY & TIP SHAPE
// ============================================================================

#[derive(Debug, Clone, Copy)]
enum TipShape5 {
    Flat,
    Cone { half_tan: f64, tip_rad: f64 },
    CenterDrill { pilot_r: f64, pilot_len: f64, cs_half_tan: f64 },
    Ball { radius: f64 },
}

impl TipShape5 {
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

    /// Axial offset above the tool tip at radial distance `r` (`0 <= r <= tool_r`).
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
struct ToolAssembly5 {
    radius: f64,
    shank_radius: f64,
    flute_len: f64,
    reach: f64,
    holder_radius: f64,
    holder_len: f64,
    tip_shape: TipShape5,
}

impl ToolAssembly5 {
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
            .unwrap_or_else(|| (dia * 2.8).clamp(32.0, 56.0))
            .max(shank_dia);
        let holder_radius = holder_dia / 2.0;

        let tip_shape = TipShape5::from_tool(tf, info, radius);

        Self {
            radius,
            shank_radius,
            flute_len,
            reach,
            holder_radius,
            holder_len,
            tip_shape,
        }
    }
}

// ============================================================================
// INLINE VOXEL CUTTING PHYSICS (CNC-SIM04 & CNC-SIM05)
// ============================================================================

/// Per-segment 3D voxel removal and cutting engagement statistics.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct CarveStats3D {
    pub cells_cut: usize,
    pub removed_vol_mm3: f64,
    pub max_ap_mm: f64,
    pub min_perp_mm: f64,
    pub max_perp_mm: f64,
    pub has_perp: bool,
    pub plunge_solid_cells: usize,
    pub plunge_core_solid_cells: usize,
    pub center_cell_solid: bool,
    pub max_plunge_overcut_mm: f64,
}

impl CarveStats3D {
    #[inline]
    pub fn actual_ae_mm(&self, tool_r: f64) -> f64 {
        if self.has_perp {
            (self.max_perp_mm - self.min_perp_mm).clamp(0.0, 2.0 * tool_r)
        } else {
            0.0
        }
    }

    #[inline]
    pub fn merge(&mut self, other: &Self) {
        self.cells_cut += other.cells_cut;
        self.removed_vol_mm3 += other.removed_vol_mm3;
        self.max_ap_mm = self.max_ap_mm.max(other.max_ap_mm);
        if other.has_perp {
            if !self.has_perp {
                self.min_perp_mm = other.min_perp_mm;
                self.max_perp_mm = other.max_perp_mm;
                self.has_perp = true;
            } else {
                self.min_perp_mm = self.min_perp_mm.min(other.min_perp_mm);
                self.max_perp_mm = self.max_perp_mm.max(other.max_perp_mm);
            }
        }
        self.plunge_solid_cells += other.plunge_solid_cells;
        self.plunge_core_solid_cells += other.plunge_core_solid_cells;
        self.center_cell_solid |= other.center_cell_solid;
        self.max_plunge_overcut_mm = self.max_plunge_overcut_mm.max(other.max_plunge_overcut_mm);
    }
}

/// Planned radial/axial cutting engagement for a milling op in a setup.
#[derive(Debug, Clone, Copy)]
pub(crate) struct PlannedEngagement {
    pub ae_mm: f64,
    pub ap_mm: f64,
    pub allows_opening_slot: bool,
}

/// Extract planned `(ae_mm, ap_mm)` maps keyed by `(step_index, source_line)` and `(step_index, op_kind)`.
pub(crate) fn build_planned_engagement_maps(
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
) -> (
    HashMap<(usize, usize), PlannedEngagement>,
    HashMap<(usize, String), PlannedEngagement>,
) {
    let mut by_line: HashMap<(usize, usize), PlannedEngagement> = HashMap::new();
    let mut by_step_op: HashMap<(usize, String), PlannedEngagement> = HashMap::new();

    for st in &exp_setup.steps {
        for op in &st.ops {
            if !matches!(
                op.kind.as_str(),
                "face_mill"
                    | "pocket"
                    | "rest_pocket"
                    | "profile_outside"
                    | "profile_inside"
                    | "adaptive"
                    | "level_rough"
                    | "flat"
            ) {
                continue;
            }
            let tool_fields = op
                .fields
                .get("tool")
                .and_then(EvalVal::as_str)
                .and_then(|n| prog.tools.get(n));
            let tdia = tool_fields
                .and_then(|tf| q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter]))
                .unwrap_or(10.0)
                .max(1.0);

            let explicit_sd = q_val(op.fields.get("step_down"), &[Dimension::Length]);
            let ap_mm = if let Some(sd) = explicit_sd {
                sd.max(0.1)
            } else if op.kind == "face_mill" {
                let fz = q_val(op.fields.get("from_z"), &[Dimension::Length]).unwrap_or(1.0);
                let tz = q_val(op.fields.get("to_z"), &[Dimension::Length]).unwrap_or(0.0);
                (fz - tz).abs().clamp(0.1, 2.0)
            } else {
                let zt = q_val(op.fields.get("z_top"), &[Dimension::Length]).unwrap_or(0.0);
                let zb = q_val(op.fields.get("z_bottom"), &[Dimension::Length])
                    .or_else(|| q_val(op.fields.get("depth"), &[Dimension::Length]).map(|d| zt - d.abs()));
                if let Some(zb) = zb {
                    (zt - zb).abs().max(0.1)
                } else {
                    (tdia * 0.25).clamp(0.5, 4.0)
                }
            };

            let explicit_so = op.fields.get("step_over").and_then(EvalVal::as_qty).map(|q| {
                if q.dimension == Dimension::Percent {
                    (tdia * q.value / 100.0).clamp(0.2, tdia)
                } else if q.dimension == Dimension::Length {
                    q.value.clamp(0.2, tdia)
                } else if q.value > tdia && q.value <= 100.0 {
                    (tdia * q.value / 100.0).clamp(0.2, tdia)
                } else {
                    q.value.clamp(0.2, tdia)
                }
            });

            let ae_mm = if let Some(so) = explicit_so {
                so
            } else {
                match op.kind.as_str() {
                    "face_mill" => {
                        let max_so_pct = tool_fields
                            .and_then(|tf| tf.get("max_step_over").and_then(EvalVal::as_qty))
                            .map(|q| q.value)
                            .unwrap_or(75.0)
                            .clamp(25.0, 95.0);
                        tdia * (max_so_pct / 100.0)
                    }
                    "pocket" | "level_rough" => tdia * 0.55,
                    "rest_pocket" | "adaptive" => tdia * 0.45,
                    _ => tdia,
                }
            };

            let allows_opening_slot = matches!(
                op.kind.as_str(),
                "pocket" | "rest_pocket" | "level_rough" | "adaptive" | "face_mill"
            );

            let eng = PlannedEngagement {
                ae_mm: ae_mm.max(0.25),
                ap_mm: ap_mm.max(0.15),
                allows_opening_slot,
            };
            by_line.insert((st.index, op.span.line), eng);
            by_step_op.entry((st.index, op.kind.clone())).or_insert(eng);
        }
    }

    (by_line, by_step_op)
}

/// Evaluate `CNC-SIM04` (illegal axial plunge by a non-center-cutting tool) for an indexed 3+2 move.
pub(crate) fn evaluate_sim04_illegal_plunge(
    mv: &Move,
    cur_pos: [f64; 3],
    next_pos: [f64; 3],
    axis: [f64; 3],
    tool_name: Option<&str>,
    tool_fields: Option<&HashMap<String, EvalVal>>,
    stats: &CarveStats3D,
) -> Option<String> {
    if mv.kind != "linear"
        || mv.meta["already_done"].as_bool().unwrap_or(false)
        || matches!(
            mv.op_kind.as_str(),
            "drill"
                | "peck_drill"
                | "spot_drill"
                | "center_drill"
                | "tap"
                | "ream"
                | "bore"
                | "countersink"
                | "engrave"
        )
    {
        return None;
    }

    let delta = v_sub(next_pos, cur_pos);
    let v_ax = v_dot(delta, axis);
    let v_perp = v_sub(delta, v_scale(axis, v_ax));
    let perp_d2 = v_dot(v_perp, v_perp);
    if perp_d2 >= 0.05 * 0.05 || v_ax >= -0.15 {
        return None;
    }

    let tool_type_str = tool_fields
        .and_then(|tf| tf.get("type"))
        .and_then(EvalVal::as_str)
        .unwrap_or("");
    let explicit_cc = tool_fields
        .and_then(|tf| tf.get("center_cutting"))
        .and_then(EvalVal::as_bool);
    let is_drill_like = matches!(
        tool_type_str,
        "twist_drill"
            | "u_drill"
            | "indexable_drill"
            | "spot_drill"
            | "center_drill"
            | "rigid_tap"
            | "tap"
            | "reamer"
            | "boring_bar"
            | "countersink"
            | "engraver"
    );
    let is_non_cc = !is_drill_like
        && match explicit_cc {
            Some(false) => true,
            Some(true) => false,
            None => matches!(
                tool_type_str,
                "face_mill" | "t_slot_cutter" | "keyseat_cutter" | "t_slot" | "chamfer_mill"
            ),
        };
    if !is_non_cc {
        return None;
    }

    let min_plunge_depth = if tool_type_str == "chamfer_mill" { 0.50 } else { 0.15 };
    let requires_core_solid = !matches!(
        tool_type_str,
        "face_mill" | "t_slot_cutter" | "keyseat_cutter" | "t_slot"
    );
    let min_vol = if tool_type_str == "chamfer_mill" { 1.0 } else { 0.05 };
    let is_edge_break_chamfer = mv.op_kind == "edge_break" && tool_type_str == "chamfer_mill";
    let core_ok = if tool_type_str == "chamfer_mill" {
        stats.center_cell_solid
    } else {
        !requires_core_solid || stats.plunge_core_solid_cells > 0
    };

    if !is_edge_break_chamfer
        && core_ok
        && stats.plunge_solid_cells > 0
        && stats.removed_vol_mm3 > min_vol
        && stats.max_plunge_overcut_mm > min_plunge_depth
    {
        Some(format!(
            "Illegal vertical axial plunge into uncut solid stock: non-center-cutting {} '{}' plunged {:.2}mm into solid material (removed {:.1}mm³) at ({:.1}, {:.1}, {:.2})mm.",
            if tool_type_str.is_empty() { "tool" } else { tool_type_str },
            tool_name.unwrap_or("tool"),
            stats.max_plunge_overcut_mm,
            stats.removed_vol_mm3,
            next_pos[0],
            next_pos[1],
            next_pos[2]
        ))
    } else {
        None
    }
}

/// Evaluate `CNC-SIM05` (unplanned engagement spike `> 1.6x` planned) for an indexed 3+2 planar cut.
#[allow(clippy::too_many_arguments)]
pub(crate) fn evaluate_sim05_engagement_spike(
    mv: &Move,
    cur_pos: [f64; 3],
    next_pos: [f64; 3],
    axis: [f64; 3],
    tool_name: Option<&str>,
    stats: &CarveStats3D,
    move_peak_ae: f64,
    move_peak_ap: f64,
    planned_eng_by_line: &HashMap<(usize, usize), PlannedEngagement>,
    planned_eng_by_step_op: &HashMap<(usize, String), PlannedEngagement>,
) -> Option<String> {
    if !matches!(mv.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
        || mv.meta["already_done"].as_bool().unwrap_or(false)
        || stats.cells_cut < 3
        || matches!(
            mv.op_kind.as_str(),
            "slot"
                | "t_slot"
                | "drill"
                | "peck_drill"
                | "spot_drill"
                | "center_drill"
                | "tap"
                | "ream"
                | "bore"
                | "countersink"
                | "edge_break"
                | "engrave"
                | "thread_mill"
        )
    {
        return None;
    }

    let delta = v_sub(next_pos, cur_pos);
    let v_ax = v_dot(delta, axis);
    if v_ax.abs() > 0.05 {
        return None;
    }
    let perp_len = v_len(v_sub(delta, v_scale(axis, v_ax)));
    let is_arc_mv = matches!(mv.kind.as_str(), "arc_cw" | "arc_ccw");
    if !is_arc_mv && perp_len <= 0.5 {
        return None;
    }

    let planned = planned_eng_by_line
        .get(&(mv.step_index, mv.source_line))
        .or_else(|| planned_eng_by_step_op.get(&(mv.step_index, mv.op_kind.clone())))
        .copied()?;

    let actual_ap = move_peak_ap.max(stats.max_ap_mm);
    let actual_ae = move_peak_ae;
    let planned_area = (planned.ae_mm * planned.ap_mm).max(0.1);
    let actual_area = actual_ae * actual_ap;

    let is_nominal_opening_slot =
        planned.allows_opening_slot && actual_ap <= planned.ap_mm * 1.20 + 0.15;

    if !is_nominal_opening_slot
        && actual_ap > 0.35
        && actual_ae > 0.5
        && actual_area > 1.6 * planned_area
    {
        let ratio = actual_area / planned_area;
        Some(format!(
            "Unplanned cutting engagement spike ({:.2}× planned): '{}' saw actual ae={:.2}mm × ap={:.2}mm ({:.2}mm²) vs planned ae={:.2}mm × ap={:.2}mm ({:.2}mm²) at ({:.1}, {:.1}, {:.2})mm.",
            ratio,
            tool_name.unwrap_or("tool"),
            actual_ae,
            actual_ap,
            actual_area,
            planned.ae_mm,
            planned.ap_mm,
            planned_area,
            next_pos[0],
            next_pos[1],
            next_pos[2]
        ))
    } else {
        None
    }
}

// ============================================================================
// 3D BIT-PACKED VOXEL GRID
// ============================================================================

struct VoxelGrid {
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

impl VoxelGrid {
    fn new(stock_min: [f64; 3], stock_max: [f64; 3], res: SimResolution) -> Self {
        let max_n = match res {
            SimResolution::Standard => 44,
            SimResolution::High => 60,
            SimResolution::Ultra => 76,
        };
        let sx = (stock_max[0] - stock_min[0]).max(1.0);
        let sy = (stock_max[1] - stock_min[1]).max(1.0);
        let sz = (stock_max[2] - stock_min[2]).max(1.0);
        let max_span = sx.max(sy).max(sz);
        let target_cell = max_span / (max_n as f64);

        let nx = ((sx / target_cell).round() as usize).clamp(8, max_n);
        let ny = ((sy / target_cell).round() as usize).clamp(8, max_n);
        let nz = ((sz / target_cell).round() as usize).clamp(8, max_n);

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

    fn encode_b64(&self) -> String {
        encode_voxels_bitpacked_b64(&self.bits)
    }

    /// Check if a 3D bounding box overlaps the stock grid and return clamped `[ix0..=ix1, iy0..=iy1, iz0..=iz1]`.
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

    /// Analytical 3D oriented-cylinder sweep with fixed unit tool axis `u`.
    /// Clears every occupied voxel swept by the cutting tool moving linearly from `p0` to `p1`,
    /// returning inline 3D removal and cutting-physics engagement statistics.
    fn carve_fixed_axis_segment(
        &mut self,
        p0: [f64; 3],
        p1: [f64; 3],
        u: [f64; 3],
        tool_r: f64,
        flute_len: f64,
        tip_shape: TipShape5,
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

    /// Carve a general 5-axis cutting segment `(p0, u0) -> (p1, u1)`.
    fn carve_5axis_segment(
        &mut self,
        p0: [f64; 3],
        u0: [f64; 3],
        p1: [f64; 3],
        u1: [f64; 3],
        tool: ToolAssembly5,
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

    /// Check if an oriented disk at center `c`, normal `u`, radius `rad` hits any occupied 3D voxel.
    /// Returns the first hit point `[x, y, z]` if colliding.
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
        if rad > self.cell_max * 1.6 {
            let mid_r = rad * 0.5;
            for &(ca, sa) in &[(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)] {
                let off = v_add(v_scale(bx, ca * mid_r), v_scale(by, sa * mid_r));
                let pt = v_add(c, off);
                if self.is_point_occupied(pt) {
                    return Some(pt);
                }
            }
        }
        None
    }

    /// Check if an oriented cylinder segment (`h` in `[h_start..=h_end]` along `u` from `tip`)
    /// with radius `rad` hits any occupied 3D stock voxel.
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
// STOCK GEOMETRY & INITIAL 3D OCCUPANCY
// ============================================================================

struct StockSpec5 {
    form: String,
    stock_min: [f64; 3],
    stock_max: [f64; 3],
    axis: char,
    od: f64,
    id: f64,
    dovetail_height: f64,
    dovetail_angle_deg: f64,
    dovetail_neck_half_y: f64,
    is_cylindrical: bool,
}

fn infer_stock_spec5(
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
    sm: &SetupMotion,
) -> StockSpec5 {
    let raw_form = prog
        .stock
        .get("form")
        .and_then(EvalVal::as_str)
        .map(|s| s.trim().to_ascii_lowercase());

    let form = match raw_form.as_deref() {
        Some("tube" | "pipe" | "hollow_cylinder") => "tube".to_string(),
        Some("cylinder" | "round" | "rod") => "cylinder".to_string(),
        Some("dovetail_block" | "dovetail") => "dovetail_block".to_string(),
        Some("near_net_shape" | "near_net" | "from_program" | "casting" | "forging") => {
            "near_net_shape".to_string()
        }
        Some("block" | "bar" | "plate") => "block".to_string(),
        _ => {
            if prog.stock.contains_key("od") && prog.stock.contains_key("id") {
                "tube".to_string()
            } else if prog.stock.contains_key("dovetail_height") {
                "dovetail_block".to_string()
            } else if prog.stock.contains_key("dia") {
                "cylinder".to_string()
            } else {
                "block".to_string()
            }
        }
    };

    let axis = prog
        .stock
        .get("axis")
        .and_then(EvalVal::as_str)
        .and_then(|s| s.trim().to_ascii_lowercase().chars().next())
        .filter(|c| matches!(c, 'x' | 'y' | 'z'))
        .unwrap_or('z');

    let allowance = q_val(prog.stock.get("allowance"), &[Dimension::Length]).unwrap_or(0.0).max(0.0);

    // Check top Z convention: default Z=0 at stock top-center, or elevated if top face_mill starts above 0.
    let mut z_top = q_val(prog.stock.get("top_z"), &[Dimension::Length])
        .or_else(|| q_val(prog.stock.get("allowance_top"), &[Dimension::Length]))
        .unwrap_or(0.0);
    for st in &exp_setup.steps {
        for op in &st.ops {
            if op.kind == "face_mill" {
                let is_tilted = op
                    .work_plane
                    .as_ref()
                    .is_some_and(|wp| {
                        wp.tilt_a_deg.abs() > 0.1
                            || wp.tilt_b_deg.abs() > 0.1
                            || wp.origin_mm[2].abs() > 0.1
                    })
                    || q_val(op.fields.get("tilt_a"), &[Dimension::Angle])
                        .is_some_and(|v| v.abs() > 0.1)
                    || q_val(op.fields.get("tilt_b"), &[Dimension::Angle])
                        .is_some_and(|v| v.abs() > 0.1);
                if !is_tilted {
                    if let Some(fz) = q_val(op.fields.get("from_z"), &[Dimension::Length]) {
                        if fz > z_top && fz <= 20.0 {
                            z_top = fz;
                        }
                    }
                }
            }
        }
    }
    let z_zero_bottom = exp_setup
        .datum
        .get("z_zero")
        .and_then(EvalVal::as_str)
        .is_some_and(|s| matches!(s, "bottom_of_part" | "bottom_of_stock" | "table"));

    let size_tuple = match prog.stock.get("size") {
        Some(EvalVal::Tuple(t)) if t.len() == 3 => Some([
            t[0].as_qty().map(|q| q.value).unwrap_or(80.0).max(1.0),
            t[1].as_qty().map(|q| q.value).unwrap_or(80.0).max(1.0),
            t[2].as_qty().map(|q| q.value).unwrap_or(50.0).max(1.0),
        ]),
        _ => None,
    };

    let od_opt = q_val(prog.stock.get("od"), &[Dimension::Length, Dimension::Diameter])
        .or_else(|| q_val(prog.stock.get("dia"), &[Dimension::Length, Dimension::Diameter]));
    let id_val = q_val(prog.stock.get("id"), &[Dimension::Length, Dimension::Diameter])
        .or_else(|| q_val(prog.stock.get("bore"), &[Dimension::Length, Dimension::Diameter]))
        .or_else(|| q_val(prog.stock.get("pre_bore"), &[Dimension::Length, Dimension::Diameter]))
        .unwrap_or(0.0)
        .max(0.0);
    let len_opt = q_val(prog.stock.get("length"), &[Dimension::Length])
        .or_else(|| q_val(prog.stock.get("height"), &[Dimension::Length]));

    let is_cylindrical = form == "cylinder"
        || form == "tube"
        || (form == "near_net_shape" && od_opt.is_some() && size_tuple.is_none());

    if is_cylindrical {
        let base_od = od_opt.unwrap_or(80.0).max(2.0);
        let od = base_od + 2.0 * allowance;
        let r = od / 2.0;
        let len = len_opt.unwrap_or(60.0).max(2.0) + if form == "near_net_shape" { allowance } else { 0.0 };
        let id = if form == "tube" || id_val > 0.0 {
            (id_val - 2.0 * allowance).clamp(0.0, (od - 1.0).max(0.0))
        } else {
            0.0
        };

        let (stock_min, stock_max) = match axis {
            'x' => {
                let (zmin, zmax) = if z_zero_bottom {
                    (0.0, 2.0 * r)
                } else {
                    (z_top - 2.0 * r, z_top)
                };
                ([-len / 2.0, -r, zmin], [len / 2.0, r, zmax])
            }
            'y' => {
                let (zmin, zmax) = if z_zero_bottom {
                    (0.0, 2.0 * r)
                } else {
                    (z_top - 2.0 * r, z_top)
                };
                ([-r, -len / 2.0, zmin], [r, len / 2.0, zmax])
            }
            _ => {
                let (zmin, zmax) = if z_zero_bottom {
                    (0.0, len)
                } else {
                    (z_top - len, z_top)
                };
                ([-r, -r, zmin], [r, r, zmax])
            }
        };

        return StockSpec5 {
            form,
            stock_min,
            stock_max,
            axis,
            od,
            id,
            dovetail_height: 0.0,
            dovetail_angle_deg: 45.0,
            dovetail_neck_half_y: r,
            is_cylindrical: true,
        };
    }

    // Rectangular / dovetail / near_net_shape block
    let (sx, sy, sz) = if let Some([x, y, z]) = size_tuple {
        (x + 2.0 * allowance, y + 2.0 * allowance, z + allowance)
    } else {
        // Infer from cutting moves if stock size omitted
        let mut mn = [f64::INFINITY; 3];
        let mut mx = [f64::NEG_INFINITY; 3];
        for mv in &sm.moves {
            if matches!(
                mv.kind.as_str(),
                "linear" | "arc_cw" | "arc_ccw" | "cycle_drill" | "cycle_peck" | "cycle_tap"
            ) {
                if let Some(x) = mv.x {
                    mn[0] = mn[0].min(x);
                    mx[0] = mx[0].max(x);
                }
                if let Some(y) = mv.y {
                    mn[1] = mn[1].min(y);
                    mx[1] = mx[1].max(y);
                }
                if let Some(z) = mv.z {
                    mn[2] = mn[2].min(z);
                    mx[2] = mx[2].max(z);
                }
            }
        }
        if mn[0].is_finite() {
            (
                ((mx[0] - mn[0]) + 20.0).max(40.0),
                ((mx[1] - mn[1]) + 20.0).max(40.0),
                ((z_top - mn[2]) + 10.0).max(30.0),
            )
        } else {
            (80.0, 80.0, 50.0)
        }
    };

    let (z_min, z_max) = if z_zero_bottom {
        (0.0, sz)
    } else {
        (z_top - sz, z_top)
    };

    let dovetail_height = if form == "dovetail_block" {
        q_val(prog.stock.get("dovetail_height"), &[Dimension::Length])
            .unwrap_or_else(|| (sz * 0.14).clamp(4.0, 10.0))
            .clamp(2.0, (sz * 0.45).max(2.0))
    } else {
        0.0
    };
    let dovetail_angle_deg = q_val(prog.stock.get("dovetail_angle"), &[Dimension::Angle])
        .unwrap_or(45.0)
        .clamp(25.0, 75.0);
    let dovetail_inset = (sy * 0.16).clamp(4.0, (sy * 0.25).max(4.0));
    let dovetail_neck_half_y = (sy / 2.0 - dovetail_inset).max(sy * 0.22);

    StockSpec5 {
        form,
        stock_min: [-sx / 2.0, -sy / 2.0, z_min],
        stock_max: [sx / 2.0, sy / 2.0, z_max],
        axis,
        od: sx.max(sy),
        id: 0.0,
        dovetail_height,
        dovetail_angle_deg,
        dovetail_neck_half_y,
        is_cylindrical: false,
    }
}

fn fill_initial_stock(grid: &mut VoxelGrid, spec: &StockSpec5) {
    let r_out = spec.od / 2.0;
    let r_out2 = r_out * r_out + 1e-6;
    let r_in = spec.id / 2.0;
    let r_in2 = if r_in > 0.0 {
        (r_in * r_in - 1e-6).max(0.0)
    } else {
        0.0
    };
    let z_mid = 0.5 * (spec.stock_min[2] + spec.stock_max[2]);
    let half_y_full = 0.5 * (spec.stock_max[1] - spec.stock_min[1]);
    let tan_dt = spec.dovetail_angle_deg.to_radians().tan().max(0.2);

    for iz in 0..grid.nz {
        let cz = grid.stock_min[2] + (iz as f64 + 0.5) * grid.dz;
        let z_off = iz * grid.ny * grid.nx;

        // Precompute dovetail half-Y limit for this Z slice if dovetail_block
        let dt_half_y = if spec.form == "dovetail_block"
            && cz < spec.stock_min[2] + spec.dovetail_height
        {
            let h_from_bot = (cz - spec.stock_min[2]).clamp(0.0, spec.dovetail_height);
            let flare = (spec.dovetail_height - h_from_bot) / tan_dt;
            (spec.dovetail_neck_half_y + flare).min(half_y_full - 0.5 * grid.dy)
        } else {
            half_y_full + 1.0
        };

        for iy in 0..grid.ny {
            let cy = grid.stock_min[1] + (iy as f64 + 0.5) * grid.dy;
            if spec.form == "dovetail_block" && cy.abs() > dt_half_y {
                continue;
            }
            let yz_off = z_off + iy * grid.nx;
            for ix in 0..grid.nx {
                let cx = grid.stock_min[0] + (ix as f64 + 0.5) * grid.dx;
                let occupied = if spec.is_cylindrical {
                    let r2 = match spec.axis {
                        'x' => cy * cy + (cz - z_mid) * (cz - z_mid),
                        'y' => cx * cx + (cz - z_mid) * (cz - z_mid),
                        _ => cx * cx + cy * cy,
                    };
                    r2 <= r_out2 && (r_in <= 0.0 || r2 >= r_in2)
                } else {
                    true
                };
                if occupied {
                    grid.set_idx(yz_off + ix);
                }
            }
        }
    }
}

// ============================================================================
// 5-AXIS FIXTURE ENVELOPE & COLLISION CHECK (CNC-SIM02)
// ============================================================================

fn build_fixture_info(
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
    spec: &StockSpec5,
) -> (String, Mill5FixtureInfo) {
    let kinematics = prog
        .machine
        .get("kinematics")
        .and_then(EvalVal::as_str)
        .unwrap_or("trunnion_ac")
        .to_string();

    let fixture_type = exp_setup
        .workholding
        .get("type")
        .and_then(EvalVal::as_str)
        .map(str::to_string)
        .unwrap_or_else(|| {
            if spec.form == "dovetail_block" {
                "dovetail_vise".to_string()
            } else {
                "five_axis_vise".to_string()
            }
        });

    let sx = (spec.stock_max[0] - spec.stock_min[0]).max(10.0);
    let sy = (spec.stock_max[1] - spec.stock_min[1]).max(10.0);
    let sz = (spec.stock_max[2] - spec.stock_min[2]).max(10.0);

    let top_z = q_val(exp_setup.workholding.get("vise_top_z"), &[Dimension::Length])
        .or_else(|| q_val(exp_setup.workholding.get("jaw_top_z"), &[Dimension::Length]))
        .or_else(|| {
            q_val(exp_setup.workholding.get("grip_z"), &[Dimension::Length]).map(|gz| {
                if gz > 0.0 && spec.stock_min[2] < 0.0 {
                    spec.stock_min[2] + gz
                } else {
                    gz
                }
            })
        })
        .unwrap_or_else(|| match fixture_type.as_str() {
            "dovetail_vise" => spec.stock_min[2] + spec.dovetail_height.max(5.0).min(8.0),
            "five_axis_vise" => spec.stock_min[2] + 6.0,
            _ => spec.stock_min[2],
        });

    let riser_h = q_val(exp_setup.workholding.get("riser_height"), &[Dimension::Length])
        .unwrap_or_else(|| match fixture_type.as_str() {
            "riser" | "pyramid" => 55.0,
            "zero_point_chuck" => 36.0,
            _ => 42.0,
        })
        .max(15.0);

    let base_z = (spec.stock_min[2] - riser_h).min(top_z - 15.0);

    let size_xy = match exp_setup.workholding.get("size") {
        Some(EvalVal::Tuple(t)) if t.len() == 2 => [
            t[0].as_qty().map(|q| q.value).unwrap_or(sx).max(20.0),
            t[1].as_qty().map(|q| q.value).unwrap_or(sy).max(20.0),
        ],
        _ => match fixture_type.as_str() {
            "dovetail_vise" => [(sx * 0.95).clamp(50.0, 120.0), (sy * 0.95).clamp(50.0, 120.0)],
            "five_axis_vise" => [(sx * 1.15).clamp(65.0, 150.0), (sy * 1.25).clamp(70.0, 160.0)],
            "riser" | "pyramid" => [(sx * 0.85).clamp(50.0, 120.0), (sy * 0.85).clamp(50.0, 120.0)],
            "zero_point_chuck" => {
                let d = (sx.max(sy) * 1.05).clamp(60.0, 140.0);
                [d, d]
            }
            _ => [(sx * 1.05).clamp(60.0, 140.0), (sy * 1.15).clamp(60.0, 140.0)],
        },
    };

    let trunnion_dia = q_val(
        prog.machine.get("trunnion_dia"),
        &[Dimension::Length, Dimension::Diameter],
    )
    .or_else(|| {
        q_val(
            exp_setup.workholding.get("trunnion_dia"),
            &[Dimension::Length, Dimension::Diameter],
        )
    })
    .unwrap_or_else(|| (size_xy[0].hypot(size_xy[1]) * 1.35).clamp(160.0, 320.0));

    let half_diag = 0.5 * (sx * sx + sy * sy + sz * sz).sqrt();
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
    .unwrap_or_else(|| (half_diag + 35.0).max(110.0));

    let info = Mill5FixtureInfo {
        fixture_type,
        base_z_mm: r2(base_z),
        top_z_mm: r2(top_z),
        size_xy: [r2(size_xy[0]), r2(size_xy[1])],
        trunnion_dia_mm: r2(trunnion_dia),
        clearance_sphere_rad_mm: r2(clearance_sphere_rad),
    };
    (kinematics, info)
}

#[inline]
fn disk_hits_rect_xy(x: f64, y: f64, r: f64, hx: f64, hy: f64) -> bool {
    let cx = x.clamp(-hx, hx);
    let cy = y.clamp(-hy, hy);
    let dx = x - cx;
    let dy = y - cy;
    dx * dx + dy * dy <= r.max(0.0).powi(2)
}

/// Check if a horizontal/tilted disk of radius `rad` centered at `c` hits the 5-axis fixture:
/// 1. Vise/riser/chuck pedestal below `stock_min[2]`
/// 2. Vise jaws in `[stock_min[2]..fixture.top_z_mm]` (outside the clamped workpiece core)
/// 3. Circular trunnion rotary platter below `fixture.base_z_mm`
fn check_point_fixture_hit(
    c: [f64; 3],
    rad: f64,
    fixture: &Mill5FixtureInfo,
    spec: &StockSpec5,
) -> Option<&'static str> {
    let hx = fixture.size_xy[0] * 0.5;
    let hy = fixture.size_xy[1] * 0.5;
    let eff_r = (rad - 0.1).max(0.0);

    // 3. Trunnion rotary table platter below base_z_mm
    if c[2] < fixture.base_z_mm + 0.05 && c[2] >= fixture.base_z_mm - 50.0 {
        let trun_r = fixture.trunnion_dia_mm * 0.5;
        if c[0].hypot(c[1]) <= trun_r + eff_r {
            return Some("trunnion rotary table");
        }
    }

    // 1. Solid vise / riser / chuck body below stock bottom
    if c[2] >= fixture.base_z_mm - 0.5 && c[2] < spec.stock_min[2] - 0.15 {
        if fixture.fixture_type == "zero_point_chuck" {
            let chuck_r = hx.max(hy);
            if c[0].hypot(c[1]) <= chuck_r + eff_r {
                return Some("zero-point chuck");
            }
        } else if disk_hits_rect_xy(c[0], c[1], eff_r, hx, hy) {
            return Some("5-axis fixture base/riser");
        }
    }

    // 2. Vise jaws clamping the bottom grip zone [stock_min[2]..top_z_mm]
    if fixture.top_z_mm > spec.stock_min[2] + 0.1
        && c[2] >= spec.stock_min[2] - 0.15
        && c[2] < fixture.top_z_mm - 0.05
    {
        if disk_hits_rect_xy(c[0], c[1], eff_r, hx, hy) {
            // Check whether the disk enters the jaw region outside the inner workpiece core
            let in_jaw_band = if fixture.fixture_type == "dovetail_vise" {
                let neck_y = if spec.form == "dovetail_block" {
                    spec.dovetail_neck_half_y
                } else {
                    (spec.stock_max[1] * 0.85).max(5.0)
                };
                c[1].abs() + eff_r > neck_y + 0.2
                    || c[0].abs() + eff_r > spec.stock_max[0] + 0.2
            } else if spec.is_cylindrical {
                let stock_r = spec.od * 0.5;
                c[0].hypot(c[1]) + eff_r > stock_r - 0.25
            } else {
                c[1].abs() + eff_r > spec.stock_max[1] - 0.25
                    || c[0].abs() + eff_r > spec.stock_max[0] - 0.25
            };
            if in_jaw_band {
                return Some("5-axis vise jaws");
            }
        }
    }

    None
}

/// Check full tool assembly (cutter + shank + stepped holder) at `(tip, u)` against the fixture.
fn check_assembly_fixture_hit(
    tip: [f64; 3],
    u: [f64; 3],
    tool: ToolAssembly5,
    fixture: &Mill5FixtureInfo,
    spec: &StockSpec5,
) -> Option<(&'static str, &'static str, [f64; 3])> {
    // Quick vertical AABB reject: if lowest point of entire assembly is well above fixture.top_z_mm
    let top_holder = v_add(tip, v_scale(u, tool.reach + tool.holder_len));
    let min_z = tip[2].min(top_holder[2]) - tool.holder_radius;
    if min_z > fixture.top_z_mm + 0.5 {
        return None;
    }

    // 1. Cutter flute [0..flute_len]
    let n_flute = ((tool.flute_len / 4.0).ceil() as usize).clamp(1, 10);
    for i in 0..=n_flute {
        let h = tool.flute_len * (i as f64) / (n_flute as f64);
        let c = v_add(tip, v_scale(u, h));
        if let Some(part) = check_point_fixture_hit(c, tool.radius, fixture, spec) {
            return Some(("cutter", part, c));
        }
    }

    // 2. Shank [flute_len..reach]
    if tool.reach > tool.flute_len + 0.5 {
        let span = tool.reach - tool.flute_len;
        let n_sh = ((span / 4.0).ceil() as usize).clamp(1, 8);
        for i in 1..=n_sh {
            let h = tool.flute_len + span * (i as f64) / (n_sh as f64);
            let c = v_add(tip, v_scale(u, h));
            if let Some(part) = check_point_fixture_hit(c, tool.shank_radius, fixture, spec) {
                return Some(("shank", part, c));
            }
        }
    }

    // 3. Stepped tool holder [reach..reach+holder_len]
    let n_hold = ((tool.holder_len / 5.0).ceil() as usize).clamp(2, 12);
    for i in 0..=n_hold {
        let h = tool.reach + tool.holder_len * (i as f64) / (n_hold as f64);
        let c = v_add(tip, v_scale(u, h));
        if let Some(part) = check_point_fixture_hit(c, tool.holder_radius, fixture, spec) {
            return Some(("tool holder", part, c));
        }
    }

    None
}

// ============================================================================
// 3D ARC CHORD EXPANSION
// ============================================================================

pub(crate) fn arc_geom_3d(
    mv: &Move,
    p0: [f64; 3],
    p1: [f64; 3],
    u: [f64; 3],
) -> Option<([f64; 3], f64)> {
    if !matches!(mv.kind.as_str(), "arc_cw" | "arc_ccw") {
        return None;
    }
    let center = meta_vec3(&mv.meta, "arc_center").or_else(|| {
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
    })?;
    let r0_raw = v_sub(p0, center);
    let r0_perp = v_sub(r0_raw, v_scale(u, v_dot(r0_raw, u)));
    let rad = v_len(r0_perp);
    if rad < 1e-4 {
        return None;
    }
    let ax_u = v_scale(r0_perp, 1.0 / rad);
    let ax_v = v_cross(u, ax_u);
    let r1_raw = v_sub(p1, center);
    let r1_perp = v_sub(r1_raw, v_scale(u, v_dot(r1_raw, u)));
    let mut sweep = v_dot(r1_perp, ax_v).atan2(v_dot(r1_perp, ax_u));
    if mv.kind == "arc_ccw" {
        if sweep <= 1e-4 {
            sweep += std::f64::consts::TAU;
        }
    } else if sweep >= -1e-4 {
        sweep -= std::f64::consts::TAU;
    }
    let r3 = |v: f64| (v * 1000.0).round() / 1000.0;
    Some(([r3(center[0]), r3(center[1]), r3(center[2])], r4(sweep)))
}

fn expand_arc_3d(
    mv: &Move,
    p0: [f64; 3],
    p1: [f64; 3],
    u: [f64; 3],
    cell_max: f64,
) -> Vec<[f64; 3]> {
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
            sweep += std::f64::consts::TAU;
        }
    } else if sweep >= -1e-4 {
        sweep -= std::f64::consts::TAU;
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

// ============================================================================
// MAIN 5-AXIS SETUP SIMULATOR
// ============================================================================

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

fn build_initial_stock_solid(spec: &StockSpec5) -> CsgSolid {
    let center = [
        0.5 * (spec.stock_min[0] + spec.stock_max[0]),
        0.5 * (spec.stock_min[1] + spec.stock_max[1]),
        0.5 * (spec.stock_min[2] + spec.stock_max[2]),
    ];
    let len = match spec.axis {
        'x' => (spec.stock_max[0] - spec.stock_min[0]).max(1.0),
        'y' => (spec.stock_max[1] - spec.stock_min[1]).max(1.0),
        _ => (spec.stock_max[2] - spec.stock_min[2]).max(1.0),
    };
    if spec.is_cylindrical && spec.id > 0.1 {
        tube_solid(center, spec.axis, spec.od * 0.5, spec.id * 0.5, len, 32, TAG_STOCK)
    } else if spec.is_cylindrical {
        cylinder_solid(center, spec.axis, spec.od * 0.5, len, 32, TAG_STOCK)
    } else if spec.form == "dovetail_block" {
        dovetail_block_solid(
            spec.stock_min,
            spec.stock_max,
            spec.dovetail_height,
            spec.dovetail_angle_deg,
            spec.dovetail_neck_half_y,
            TAG_STOCK,
        )
    } else {
        box_solid(spec.stock_min, spec.stock_max, TAG_STOCK)
    }
}

pub fn simulate_mill5_setup(
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
    sm: &SetupMotion,
    tools: &BTreeMap<String, SimToolInfo>,
    res: SimResolution,
    all_collisions: &mut Vec<SimCollision>,
) -> SetupSimulation {
    let spec = infer_stock_spec5(prog, exp_setup, sm);
    let (kinematics, fixture) = build_fixture_info(prog, exp_setup, &spec);

    let mut grid = VoxelGrid::new(spec.stock_min, spec.stock_max, res);
    fill_initial_stock(&mut grid, &spec);
    let initial_voxels_b64 = grid.encode_b64();

    // True 3D Boolean CSG CAD solid (always initialized; runs booleans for every `cad5_event`)
    let mut cad_solid = build_initial_stock_solid(&spec);
    let initial_cad_mesh = cad_solid.to_cad_mesh();
    let mut cad_step_meshes: Vec<Mill5CadStepMesh> = Vec::new();
    let mut last_cad_mesh = initial_cad_mesh.clone();
    let mut cad_dirty = false;

    let retract_z = q_val(exp_setup.safety.get("retract_z"), &[Dimension::Length])
        .unwrap_or_else(|| (spec.stock_max[2] + 40.0).max(fixture.clearance_sphere_rad_mm * 0.85));

    let mut cur_pos = [0.0, 0.0, retract_z.max(spec.stock_max[2] + 20.0)];
    let mut cur_axis = [0.0, 0.0, 1.0];
    let mut cur_rotary = [0.0, 0.0, 0.0];
    let mut cur_work_plane: Option<String> = None;
    let mut cur_tool: Option<String> = None;
    let mut pending_plane_index = false;
    let mut in_rtcp = false;
    let (planned_eng_by_line, planned_eng_by_step_op) =
        build_planned_engagement_maps(prog, exp_setup);

    let point_outside_stock_margin = |p: [f64; 3], margin: f64| -> bool {
        p[0] < spec.stock_min[0] - margin
            || p[0] > spec.stock_max[0] + margin
            || p[1] < spec.stock_min[1] - margin
            || p[1] > spec.stock_max[1] + margin
            || p[2] < spec.stock_min[2] - margin
            || p[2] > spec.stock_max[2] + margin
    };

    let mut work_planes: Vec<Mill5WorkPlaneInfo> = Vec::new();
    let mut seen_planes: HashSet<String> = HashSet::new();
    let mut segments: Vec<SimSegment> = Vec::new();
    let mut step_snapshots: Vec<Mill5StepSnapshot> = Vec::new();
    let mut seen_collisions: HashSet<(usize, usize, String)> = HashSet::new();
    let mut last_step: Option<(usize, String)> = None;
    let mut modals = SimModalTracker::new(&sm.work_offset);

    for mv in &sm.moves {
        modals.observe(mv);
        match mv.kind.as_str() {
            "tool_change" => {
                cur_tool = mv.tool_name.clone();
                continue;
            }
            "spindle" | "coolant" | "g69_cancel" => {
                continue;
            }
            "work_plane_on" | "work_plane" => {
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
                if let Some(ref wp) = mv.work_plane {
                    cur_work_plane = Some(wp.clone());
                } else {
                    cur_work_plane = Some("RTCP 5-Axis".to_string());
                }
                if mv.tx.is_some() || mv.ty.is_some() || mv.tz.is_some() {
                    cur_axis = v_norm([
                        mv.tx.unwrap_or(0.0),
                        mv.ty.unwrap_or(0.0),
                        mv.tz.unwrap_or(1.0),
                    ]);
                }
                cur_rotary = [
                    mv.a.unwrap_or(cur_rotary[0]),
                    mv.b.unwrap_or(cur_rotary[1]),
                    mv.c.unwrap_or(cur_rotary[2]),
                ];
                pending_plane_index = true;
                in_rtcp = true;
                continue;
            }
            "rtcp_off" => {
                cur_work_plane = None;
                pending_plane_index = true;
                in_rtcp = false;
                continue;
            }
            _ => {}
        }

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
                    if cad_dirty {
                        last_cad_mesh = cad_solid.to_cad_mesh();
                        cad_dirty = false;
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

        if matches!(mv.kind.as_str(), "pause" | "optional_stop") {
            let reason = mv.meta["reason"].as_str().map(str::to_string);
            let checkpoint = mv
                .meta
                .get("checkpoint")
                .and_then(|v| serde_json::from_value(v.clone()).ok());
            let ctrl_code = if mv.kind == "optional_stop" { Some("M01".into()) } else { None };
            let (feed_mm_min, spindle_rpm, work_offset, active_g_code, retract_mode) =
                modals.take_for_segment(mv, seg_idx, false);
            segments.push(SimSegment {
                index: seg_idx,
                kind: "pause".into(),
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
                pause_reason: reason,
                released_clamps: Vec::new(),
                checkpoint,
                tool_axis: Some([r4(cur_axis[0]), r4(cur_axis[1]), r4(cur_axis[2])]),
                from_tool_axis: Some([r4(cur_axis[0]), r4(cur_axis[1]), r4(cur_axis[2])]),
                rotary_deg: Some([r2(cur_rotary[0]), r2(cur_rotary[1]), r2(cur_rotary[2])]),
                work_plane: cur_work_plane.clone(),
                tailstock_state: None,
                tailstock_z: None,
                mode: None,
                controller_code: ctrl_code,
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

        if mv.kind == "check_tool" {
            let (feed_mm_min, spindle_rpm, work_offset, active_g_code, retract_mode) =
                modals.take_for_segment(mv, seg_idx, false);
            segments.push(SimSegment {
                index: seg_idx,
                kind: "probe".into(),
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
                pause_reason: None,
                released_clamps: Vec::new(),
                checkpoint: None,
                tool_axis: Some([r4(cur_axis[0]), r4(cur_axis[1]), r4(cur_axis[2])]),
                from_tool_axis: Some([r4(cur_axis[0]), r4(cur_axis[1]), r4(cur_axis[2])]),
                rotary_deg: Some([r2(cur_rotary[0]), r2(cur_rotary[1]), r2(cur_rotary[2])]),
                work_plane: cur_work_plane.clone(),
                tailstock_state: None,
                tailstock_z: None,
                mode: Some("probe".into()),
                controller_code: Some("CHECK_TOOL".into()),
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
            "probe" => "probe",
            _ => continue,
        };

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
        let tool = ToolAssembly5::from_program(prog, tools, cur_tool.as_deref());
        let tf_opt = cur_tool.as_deref().and_then(|n| prog.tools.get(n));
        let ball_center_shift = if mv.meta["length_ref"].as_str() == Some("ball_center")
            || tf_opt.is_some_and(|tf| {
                crate::validator::resolve_length_ref(tf) == crate::validator::MillLengthRef::BallCenter
            })
        {
            mv.meta["ball_center_shift_mm"].as_f64().unwrap_or_else(|| {
                let tt = tf_opt
                    .and_then(|tf| tf.get("type"))
                    .and_then(EvalVal::as_str)
                    .unwrap_or("");
                if tt == "ball_end_mill" {
                    tool.radius
                } else if tt == "bull_nose_end_mill" {
                    tf_opt
                        .and_then(|tf| q_val(tf.get("tip_rad"), &[Dimension::Length]))
                        .unwrap_or(0.0)
                } else {
                    0.0
                }
            })
        } else {
            0.0
        };
        let raw_next_pos = [
            mv.x.unwrap_or(cur_pos[0]),
            mv.y.unwrap_or(cur_pos[1]),
            mv.z.unwrap_or(cur_pos[2]),
        ];
        let next_pos = if ball_center_shift > 1e-6 && (mv.x.is_some() || mv.y.is_some() || mv.z.is_some()) {
            v_sub(raw_next_pos, v_scale(next_axis, ball_center_shift))
        } else {
            raw_next_pos
        };
        if mv.kind == "probe" {
            let seg_wp_p = mv
                .work_plane
                .clone()
                .or_else(|| mv.meta["work_plane"].as_str().map(str::to_string))
                .or_else(|| cur_work_plane.clone());
            let (feed_mm_min, spindle_rpm, work_offset, active_g_code, retract_mode) =
                modals.take_for_segment(mv, seg_idx, false);
            segments.push(SimSegment {
                index: seg_idx,
                kind: "probe".into(),
                setup_index: sm.index,
                step_index: mv.step_index,
                step_title: mv.step_title.clone(),
                op_kind: mv.op_kind.clone(),
                tool_name: cur_tool.clone(),
                source_line: mv.source_line,
                gcode_line: mv.gcode_line,
                from: [r2(cur_pos[0]), r2(cur_pos[1]), r2(cur_pos[2])],
                to: [r2(next_pos[0]), r2(next_pos[1]), r2(next_pos[2])],
                from_dia: None,
                to_dia: None,
                collision: false,
                pause_reason: None,
                released_clamps: Vec::new(),
                checkpoint: None,
                tool_axis: Some([r4(next_axis[0]), r4(next_axis[1]), r4(next_axis[2])]),
                from_tool_axis: Some([r4(from_axis[0]), r4(from_axis[1]), r4(from_axis[2])]),
                rotary_deg: Some([r2(next_rotary[0]), r2(next_rotary[1]), r2(next_rotary[2])]),
                work_plane: seg_wp_p,
                tailstock_state: None,
                tailstock_z: None,
                mode: Some("probe".into()),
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
            cur_pos = next_pos;
            cur_axis = next_axis;
            cur_rotary = next_rotary;
            continue;
        }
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
        let mut seg_hit = false;

        let mut push_collision = |code: &str, kind: &str, msg: String, pt: [f64; 3]| {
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
                    dia: None,
                });
            }
        };

        let is_drill_cycle = matches!(mv.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap");
        let is_cutting = matches!(
            mv.kind.as_str(),
            "linear" | "arc_cw" | "arc_ccw" | "cycle_drill" | "cycle_peck" | "cycle_tap"
        );
        let is_wall_mill = matches!(
            mv.op_kind.as_str(),
            "pocket" | "rest_pocket" | "profile_outside" | "profile_inside" | "slot" | "level_rough" | "sampled_5axis"
        );

        // Compute drill entry point (R-plane in global workpiece coordinates)
        let drill_entry_pt = if is_drill_cycle {
            meta_vec3(&mv.meta, "entry_xyz")
                .or_else(|| meta_vec3(&mv.meta, "r_plane_pt"))
                .or_else(|| {
                    if (next_axis[2] - 1.0).abs() < 1e-3 {
                        mv.meta["r_plane_mm"]
                            .as_f64()
                            .map(|rz| [next_pos[0], next_pos[1], rz])
                    } else {
                        None
                    }
                })
                .unwrap_or_else(|| {
                    let depth = mv.meta["depth_mm"].as_f64().unwrap_or(10.0).abs();
                    let clr = mv.meta["r_clearance_mm"].as_f64().unwrap_or(2.0).abs();
                    v_add(next_pos, v_scale(next_axis, depth + clr))
                })
        } else {
            cur_pos
        };

        // Build chord sequence for this move (single chord for linear/rapid/drill, subdivided for 3D arcs)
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

        // During a rotary table index between two clearance-sphere positions outside the stock,
        // the machine rotates around the clearance sphere in air rather than taking a straight
        // chord through the workpiece. Still verify the landing position against stock/fixture/holder.
        let is_clearance_index_arc = mv.kind == "rapid"
            && (pending_plane_index || mv.meta["clearance_index"].as_bool().unwrap_or(false))
            && point_outside_stock_margin(cur_pos, 4.0)
            && point_outside_stock_margin(next_pos, 4.0);
        pending_plane_index = false;

        // --------------------------------------------------------------------
        // 1. RAPID INTO UNCUT 3D STOCK (CNC-SIM01)
        // --------------------------------------------------------------------
        if mv.kind == "rapid" {
            let mv_vec = v_sub(next_pos, cur_pos);
            let dist = v_len(mv_vec);
            let pure_axis_retract = dist > 1e-5
                && (v_dot(mv_vec, next_axis) / dist > 0.94
                    || v_dot(mv_vec, from_axis) / dist > 0.94);

            if !pure_axis_retract && !is_clearance_index_arc && dist > 1e-5 {
                let check_r = (tool.radius - rapid_inset).max(0.2);
                let steps = ((dist / (grid.cell_max * 0.8).max(1.0)).ceil() as usize).clamp(1, 80);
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
                                "5-axis rapid G00 with '{}' collides with uncut 3D stock at ({:.1}, {:.1}, {:.1})mm.",
                                cur_tool.as_deref().unwrap_or("tool"),
                                hit[0],
                                hit[1],
                                hit[2]
                            ),
                            hit,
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
                        "5-axis drill R-plane entry with '{}' rapids into uncut 3D stock at ({:.1}, {:.1}, {:.1})mm.",
                        cur_tool.as_deref().unwrap_or("tool"),
                        hit[0],
                        hit[1],
                        hit[2]
                    ),
                    hit,
                );
            }
        }

        // --------------------------------------------------------------------
        // 2. FIXTURE COLLISION: CUTTER + SHANK + STEPPED HOLDER (CNC-SIM02)
        // --------------------------------------------------------------------
        'fixture_loop: for (ci, &(c0, c1)) in chords.iter().enumerate() {
            let frac0 = (ci as f64) / (chords.len() as f64);
            let frac1 = ((ci + 1) as f64) / (chords.len() as f64);
            let dist = v_len(v_sub(c1, c0));
            let (start_s, steps) = if is_clearance_index_arc {
                (1usize, 1usize)
            } else {
                (0usize, ((dist / 3.0).ceil() as usize).clamp(1, 48))
            };
            for s in start_s..=steps {
                let st = (s as f64) / (steps as f64);
                let p = v_lerp(c0, c1, st);
                let global_t = frac0 + (frac1 - frac0) * st;
                let u = v_norm(v_lerp(from_axis, next_axis, global_t));
                if let Some((who, fix_part, hit)) =
                    check_assembly_fixture_hit(p, u, tool, &fixture, &spec)
                {
                    push_collision(
                        "CNC-SIM02",
                        "workholding_collision",
                        format!(
                            "5-axis {} of '{}' collides with {} at ({:.1}, {:.1}, {:.1})mm.",
                            who,
                            cur_tool.as_deref().unwrap_or("tool"),
                            fix_part,
                            hit[0],
                            hit[1],
                            hit[2]
                        ),
                        hit,
                    );
                    break 'fixture_loop;
                }
            }
        }

        // --------------------------------------------------------------------
        // 3. SHANK & STEPPED HOLDER COLLISION INTO UNCUT 3D STOCK (CNC-SIM03)
        // --------------------------------------------------------------------
        let check_shank_r = (tool.shank_radius - holder_inset * 0.7).max(0.2);
        let check_holder_r = (tool.holder_radius - holder_inset).max(1.0);
        'holder_loop: for (ci, &(c0, c1)) in chords.iter().enumerate() {
            let frac0 = (ci as f64) / (chords.len() as f64);
            let frac1 = ((ci + 1) as f64) / (chords.len() as f64);
            let dist = v_len(v_sub(c1, c0));
            let (start_s, steps) = if is_drill_cycle || is_clearance_index_arc {
                (1usize, 1usize)
            } else {
                (0usize, ((dist / 3.0).ceil() as usize).clamp(1, 40))
            };
            for s in start_s..=steps {
                let st = (s as f64) / (steps as f64);
                let p = v_lerp(c0, c1, st);
                let global_t = frac0 + (frac1 - frac0) * st;
                let u = v_norm(v_lerp(from_axis, next_axis, global_t));

                // 3a. Non-cutting shank above flute_len up to reach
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
                                "5-axis non-cutting shank collision: '{}' shank above flute_len ({:.1}mm) hits uncut 3D stock at ({:.1}, {:.1}, {:.1})mm.",
                                cur_tool.as_deref().unwrap_or("tool"),
                                tool.flute_len,
                                hit[0],
                                hit[1],
                                hit[2]
                            ),
                            hit,
                        );
                        break 'holder_loop;
                    }
                }

                // 3b. Stepped tool holder above reach up to reach + holder_len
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
                            "5-axis tool holder collision: '{}' holder (dia {:.1}mm, reach {:.1}mm) hits uncut 3D stock at ({:.1}, {:.1}, {:.1})mm.",
                            cur_tool.as_deref().unwrap_or("tool"),
                            tool.holder_radius * 2.0,
                            tool.reach,
                            hit[0],
                            hit[1],
                            hit[2]
                        ),
                        hit,
                    );
                    break 'holder_loop;
                }
            }
        }

        // --------------------------------------------------------------------
        // 4. 3D VOLUMETRIC MATERIAL REMOVAL + INLINE CUTTING PHYSICS (SIM04/05)
        // --------------------------------------------------------------------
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

            let is_indexed_3plus2 = !in_rtcp
                && mv.op_kind != "sampled_5axis"
                && !mv.meta["rtcp"].as_bool().unwrap_or(false)
                && v_dot(from_axis, next_axis) > 0.9999
                && (next_rotary[0] - cur_rotary[0]).abs() < 0.05
                && (next_rotary[1] - cur_rotary[1]).abs() < 0.05
                && (next_rotary[2] - cur_rotary[2]).abs() < 0.05;

            if is_indexed_3plus2 {
                if let Some(msg) = evaluate_sim04_illegal_plunge(
                    mv,
                    cur_pos,
                    next_pos,
                    next_axis,
                    cur_tool.as_deref(),
                    tf_opt,
                    &move_carve_stats,
                ) {
                    push_collision("CNC-SIM04", "illegal_axial_plunge", msg, next_pos);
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
                    push_collision("CNC-SIM05", "unplanned_engagement_spike", msg, next_pos);
                }
            }
        }

        if let Some(cad5_ev) = decode_cad5_event(&mv.meta) {
            cad_solid = apply_cad5_event(&cad_solid, &cad5_ev);
            cad_dirty = true;
        }

        let arc3d = arc_geom_3d(mv, seg_from_pt, seg_to_pt, next_axis);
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
        cur_axis = next_axis;
        cur_rotary = next_rotary;
    }

    let final_voxels_b64 = grid.encode_b64();
    let final_cad_mesh = if cad_dirty {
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

    let referencing = Some(crate::simulate::build_mill5_referencing_plan(
        exp_setup,
        sm,
        spec.stock_min,
        spec.stock_max,
        &fixture.fixture_type,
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
            stock_form: spec.form,
            stock_across_flats_mm: None,
            stock_min: [r2(spec.stock_min[0]), r2(spec.stock_min[1]), r2(spec.stock_min[2])],
            stock_max: [r2(spec.stock_max[0]), r2(spec.stock_max[1]), r2(spec.stock_max[2])],
            nx: grid.nx,
            ny: grid.ny,
            nz: grid.nz,
            initial_voxels_b64,
            final_voxels_b64,
            kinematics,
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
    use crate::diagnostics::SourceSpan;
    use crate::units::Quantity;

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

    fn base_program(stock: HashMap<String, EvalVal>) -> (ExpandedProgram, ExpandedSetup, BTreeMap<String, SimToolInfo>) {
        let mut t1 = HashMap::new();
        t1.insert("type".into(), EvalVal::Ident("end_mill".into()));
        t1.insert("dia".into(), EvalVal::Qty(Quantity::mm(10.0)));
        t1.insert("flute_len".into(), EvalVal::Qty(Quantity::mm(25.0)));
        t1.insert("reach".into(), EvalVal::Qty(Quantity::mm(40.0)));
        t1.insert("holder_dia".into(), EvalVal::Qty(Quantity::mm(44.0)));
        t1.insert("holder_len".into(), EvalVal::Qty(Quantity::mm(45.0)));

        let mut tools_map = HashMap::new();
        tools_map.insert("em10".into(), t1);

        let mut machine = HashMap::new();
        machine.insert("kinematics".into(), EvalVal::Ident("trunnion_ac".into()));
        machine.insert("clearance_sphere_rad".into(), EvalVal::Qty(Quantity::mm(120.0)));

        let mut wh = HashMap::new();
        wh.insert("type".into(), EvalVal::Ident("dovetail_vise".into()));

        let setup = ExpandedSetup {
            index: 1,
            title: "Op1 5-Axis".into(),
            orientation: "+Z".into(),
            workholding: wh,
            datum: HashMap::new(),
            safety: HashMap::new(),
            steps: Vec::new(),
            span: SourceSpan::new(1, 1),
        };

        let prog = ExpandedProgram {
            spec_version: "1.0".into(),
            name: "test_5axis".into(),
            flavor: "mill_5axis".into(),
            units: "mm".into(),
            material: "6061_T6".into(),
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

        let mut sim_tools = BTreeMap::new();
        sim_tools.insert(
            "em10".into(),
            SimToolInfo {
                name: "em10".into(),
                tool_type: "end_mill".into(),
                dia_mm: Some(10.0),
                flute_len_mm: Some(25.0),
                reach_mm: Some(40.0),
                width_mm: None,
                shank_dia_mm: Some(10.0),
                holder_dia_mm: Some(44.0),
                holder_len_mm: Some(45.0),
                gauge_len_mm: Some(85.0),
                angle_deg: None,
                corner_rad_mm: None,
                flutes: Some(4),
                neck_dia_mm: None,
                cut_width_mm: None,
            },
        );
        (prog, setup, sim_tools)
    }

    #[test]
    fn bitpacked_b64_roundtrip_exact() {
        let data = vec![0b1010_0101, 0b0011_1100, 0xff, 0x01, 0x80];
        let enc = encode_voxels_bitpacked_b64(&data);
        let dec = decode_voxels_bitpacked_b64(&enc);
        assert_eq!(dec, data);
    }

    #[test]
    fn stock_forms_tube_dovetail_cylinder_occupancy() {
        // 1. Hollow tube stock: center bore empty, wall solid, outside corners empty
        let mut tube_stock = HashMap::new();
        tube_stock.insert("form".into(), EvalVal::Ident("tube".into()));
        tube_stock.insert("od".into(), EvalVal::Qty(Quantity::dia(80.0)));
        tube_stock.insert("id".into(), EvalVal::Qty(Quantity::dia(40.0)));
        tube_stock.insert("length".into(), EvalVal::Qty(Quantity::mm(60.0)));
        let (prog, setup, tools) = base_program(tube_stock);
        let sm = SetupMotion {
            index: 1,
            title: "Op1".into(),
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
            moves: Vec::new(),
        };
        let mut cols = Vec::new();
        let sim = simulate_mill5_setup(&prog, &setup, &sm, &tools, SimResolution::Standard, &mut cols);
        let m5 = sim.mill5.expect("mill5");
        assert_eq!(m5.stock_form, "tube");
        assert!(m5.nx <= 44 && m5.ny <= 44 && m5.nz <= 44);
        assert!(!sample_voxel(&m5, &m5.initial_voxels_b64, [0.0, 0.0, -30.0]), "bore must be hollow");
        assert!(sample_voxel(&m5, &m5.initial_voxels_b64, [30.0, 0.0, -30.0]), "wall must be solid");
        assert!(!sample_voxel(&m5, &m5.initial_voxels_b64, [38.0, 38.0, -30.0]), "corner outside OD must be air");

        // 2. Dovetail block: upper body solid, lower dovetail undercut carved on +/-Y
        let mut dt_stock = HashMap::new();
        dt_stock.insert("form".into(), EvalVal::Ident("dovetail_block".into()));
        dt_stock.insert(
            "size".into(),
            EvalVal::Tuple(vec![
                EvalVal::Qty(Quantity::mm(80.0)),
                EvalVal::Qty(Quantity::mm(60.0)),
                EvalVal::Qty(Quantity::mm(50.0)),
            ]),
        );
        dt_stock.insert("dovetail_height".into(), EvalVal::Qty(Quantity::mm(8.0)));
        let (prog2, setup2, tools2) = base_program(dt_stock);
        let sim2 = simulate_mill5_setup(&prog2, &setup2, &sm, &tools2, SimResolution::High, &mut cols);
        let m5_2 = sim2.mill5.expect("mill5");
        assert_eq!(m5_2.stock_form, "dovetail_block");
        assert!(m5_2.nx == 60);
        assert!(sample_voxel(&m5_2, &m5_2.initial_voxels_b64, [0.0, 28.0, -10.0]), "upper block edge solid");
        assert!(!sample_voxel(&m5_2, &m5_2.initial_voxels_b64, [0.0, 28.0, -44.0]), "dovetail neck undercut empty");
        assert!(sample_voxel(&m5_2, &m5_2.initial_voxels_b64, [0.0, 0.0, -46.0]), "dovetail center stub solid");
    }

    #[test]
    fn tilted_side_pocket_carves_3d_and_detects_crashes() {
        let mut blk = HashMap::new();
        blk.insert("form".into(), EvalVal::Ident("block".into()));
        blk.insert(
            "size".into(),
            EvalVal::Tuple(vec![
                EvalVal::Qty(Quantity::mm(80.0)),
                EvalVal::Qty(Quantity::mm(60.0)),
                EvalVal::Qty(Quantity::mm(50.0)),
            ]),
        );
        let (prog, setup, tools) = base_program(blk);

        // Clean +X side plunge & slot (axis = [1,0,0]), plus retract along +X (must NOT trigger SIM01)
        let moves = vec![
            Move {
                kind: "tool_change".into(),
                tool_name: Some("em10".into()),
                step_index: 1,
                step_title: "Side Pocket".into(),
                op_kind: "pocket".into(),
                source_line: 10,
                ..Move::default()
            },
            Move {
                kind: "work_plane_on".into(),
                work_plane: Some("Right +X".into()),
                a: Some(90.0),
                b: Some(0.0),
                c: Some(90.0),
                tx: Some(1.0),
                ty: Some(0.0),
                tz: Some(0.0),
                step_index: 1,
                step_title: "Side Pocket".into(),
                op_kind: "work_plane".into(),
                source_line: 11,
                ..Move::default()
            },
            // Safe rapid around outside to +X clearance
            Move {
                kind: "rapid".into(),
                x: Some(75.0),
                y: Some(0.0),
                z: Some(50.0),
                tx: Some(1.0),
                ty: Some(0.0),
                tz: Some(0.0),
                step_index: 1,
                step_title: "Side Pocket".into(),
                op_kind: "pocket".into(),
                source_line: 12,
                ..Move::default()
            },
            Move {
                kind: "rapid".into(),
                x: Some(45.0),
                y: Some(0.0),
                z: Some(-20.0),
                tx: Some(1.0),
                ty: Some(0.0),
                tz: Some(0.0),
                step_index: 1,
                step_title: "Side Pocket".into(),
                op_kind: "pocket".into(),
                source_line: 13,
                ..Move::default()
            },
            // Cut 12mm deep into +X face (x = 40 -> 28)
            Move {
                kind: "linear".into(),
                x: Some(28.0),
                y: Some(0.0),
                z: Some(-20.0),
                tx: Some(1.0),
                ty: Some(0.0),
                tz: Some(0.0),
                step_index: 1,
                step_title: "Side Pocket".into(),
                op_kind: "pocket".into(),
                source_line: 14,
                ..Move::default()
            },
            // Pure +tool_axis retract out of side bore (must NOT trigger CNC-SIM01)
            Move {
                kind: "rapid".into(),
                x: Some(55.0),
                y: Some(0.0),
                z: Some(-20.0),
                tx: Some(1.0),
                ty: Some(0.0),
                tz: Some(0.0),
                step_index: 1,
                step_title: "Side Pocket".into(),
                op_kind: "pocket".into(),
                source_line: 15,
                ..Move::default()
            },
        ];

        let sm = SetupMotion {
            index: 1,
            title: "Op1".into(),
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
        let sim = simulate_mill5_setup(&prog, &setup, &sm, &tools, SimResolution::High, &mut cols);
        assert!(cols.is_empty(), "clean 5-axis side cut had collisions: {:?}", cols);
        let m5 = sim.mill5.expect("mill5");
        assert_eq!(m5.work_planes.len(), 1);
        assert_eq!(m5.work_planes[0].name, "Right +X");
        assert!(!sample_voxel(&m5, &m5.final_voxels_b64, [34.0, 0.0, -20.0]), "side bore must be carved");
        assert!(sample_voxel(&m5, &m5.final_voxels_b64, [0.0, 0.0, -20.0]), "core must remain solid");

        // Now test CNC-SIM01 (rapid plunge into stock), CNC-SIM02 (fixture crash), CNC-SIM03 (holder crash)
        let bad_moves = vec![
            Move {
                kind: "tool_change".into(),
                tool_name: Some("em10".into()),
                step_index: 1,
                step_title: "Bad".into(),
                op_kind: "pocket".into(),
                source_line: 20,
                ..Move::default()
            },
            // Rapid straight into block center -> CNC-SIM01
            Move {
                kind: "rapid".into(),
                x: Some(0.0),
                y: Some(0.0),
                z: Some(-15.0),
                tx: Some(0.0),
                ty: Some(0.0),
                tz: Some(1.0),
                step_index: 1,
                step_title: "Bad".into(),
                op_kind: "pocket".into(),
                source_line: 21,
                ..Move::default()
            },
            // Cut deep below reach (z = -60mm -> below stock_min=-50mm into riser AND holder hits top stock) -> SIM02 + SIM03
            Move {
                kind: "linear".into(),
                x: Some(0.0),
                y: Some(0.0),
                z: Some(-60.0),
                tx: Some(0.0),
                ty: Some(0.0),
                tz: Some(1.0),
                step_index: 1,
                step_title: "Bad".into(),
                op_kind: "pocket".into(),
                source_line: 22,
                ..Move::default()
            },
        ];
        let sm_bad = SetupMotion {
            index: 1,
            title: "Op1".into(),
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
            moves: bad_moves,
        };
        let mut bad_cols = Vec::new();
        let _ = simulate_mill5_setup(&prog, &setup, &sm_bad, &tools, SimResolution::Standard, &mut bad_cols);
        let codes: HashSet<&str> = bad_cols.iter().map(|c| c.code.as_str()).collect();
        assert!(codes.contains("CNC-SIM01"), "expected CNC-SIM01 in {:?}", bad_cols);
        assert!(codes.contains("CNC-SIM02"), "expected CNC-SIM02 in {:?}", bad_cols);
        assert!(codes.contains("CNC-SIM03"), "expected CNC-SIM03 in {:?}", bad_cols);
    }
}
