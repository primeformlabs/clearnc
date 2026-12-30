//! Pure-Rust Material-Aware Crash Simulator & High-Resolution Visualization Stream for ClearNC v1.
//!
//! - `lathe`: 2D axisymmetric radial-profile bar stock (0.25 / 0.15 / 0.10 mm axial bins) + chuck jaws & tailstock.
//! - `mill_3axis`: Proportional square-cell high-resolution 2.5D height-field grid per setup
//!   (Standard 128, High 224 [default], Ultra 320), true tool-tip profiles (flat end mill,
//!   118° twist drill, 90° spot/countersink/chamfer mill, hemispherical ball end mill),
//!   analytical capsule sweep carving, Base64 little-endian `i16` height encoding (0.01mm),
//!   and vise jaw / strap-clamp keep-outs (honoring `clamp_swap`).
//! - Collision & physics codes surfaced into `ValidationReport`:
//!   - `CNC-SIM01`: Rapid (`G00`) collision into uncut stock
//!   - `CNC-SIM02`: Workholding collision (chuck jaws, tailstock, vise jaws, or active strap clamps)
//!   - `CNC-SIM03`: Non-cutting shank / stepped holder / boring-bar clearance / excessive buried plunge collision
//!   - `CNC-SIM04`: Illegal vertical axial plunge into uncut solid stock by a non-center-cutting tool
//!   - `CNC-SIM05`: Unplanned cutting engagement spike (`actual_ae * actual_ap > 1.6x` planned)

use std::collections::{BTreeMap, HashMap, HashSet};

use serde::{Deserialize, Serialize};

use crate::diagnostics::{DiagnosticLocation, SourceSpan, ValidationReport};
use crate::expander::{EvalVal, ExpandedProgram, ExpandedSetup};
use crate::geom2d::{
    parse_eval_vertices, point_in_polygon, point_to_polygon_signed_dist, polygon_bounds,
    tessellate_loop, DEFAULT_ARC_SEGS,
};
use crate::motion::{MotionPlan, Move, SetupMotion};
use crate::units::Dimension;

pub const HEIGHT_SCALE_MM: f64 = 0.01;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SimResolution {
    Standard,
    High,
    Ultra,
}

impl SimResolution {
    pub fn from_opt(s: Option<&str>) -> Self {
        match s.map(|v| v.trim().to_ascii_lowercase()).as_deref() {
            Some("standard" | "low" | "fast") => Self::Standard,
            Some("ultra" | "max") => Self::Ultra,
            _ => Self::High,
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Standard => "standard",
            Self::High => "high",
            Self::Ultra => "ultra",
        }
    }

    pub fn mill_max_cells(self) -> usize {
        match self {
            Self::Standard => 128,
            Self::High => 224,
            Self::Ultra => 320,
        }
    }

    pub fn mill_max_axis_cells(self) -> usize {
        match self {
            Self::Standard => 320,
            Self::High => 560,
            Self::Ultra => 768,
        }
    }

    /// Compute area-preserving isotropic 2D heightfield grid dimensions `(nx, ny)` for a stock
    /// footprint `sx × sy` (mm). Square stock produces `(max_n, max_n)` identically (`128×128`,
    /// `224×224`, `320×320`), while high-aspect-ratio long plates redistribute the same `max_n²`
    /// cell budget along the longer axis (clamped at `mill_max_axis_cells`) so drills, slots,
    /// and fillets remain crisp without inflating memory or VBO size.
    pub fn mill_grid_dims(self, sx: f64, sy: f64) -> (usize, usize) {
        let sx = sx.max(1.0);
        let sy = sy.max(1.0);
        let max_n = self.mill_max_cells() as f64;
        let max_axis = self.mill_max_axis_cells();
        let budget = max_n * max_n;
        let target_cell = (sx * sy / budget)
            .sqrt()
            .max(sx / (max_axis as f64))
            .max(sy / (max_axis as f64))
            .max(1e-6);
        let nx = ((sx / target_cell).round() as usize).clamp(8, max_axis);
        let ny = ((sy / target_cell).round() as usize).clamp(8, max_axis);
        (nx, ny)
    }

    pub fn lathe_bin_mm(self) -> f64 {
        match self {
            Self::Standard => 0.25,
            Self::High => 0.15,
            Self::Ultra => 0.10,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub(crate) enum ToolTipShape {
    Flat,
    Cone { half_tan: f64, tip_rad: f64 },
    CenterDrill { pilot_r: f64, pilot_len: f64, cs_half_tan: f64 },
    Ball { radius: f64 },
}

impl ToolTipShape {
    pub(crate) fn from_tool_fields(tf: Option<&HashMap<String, EvalVal>>, tool_r: f64) -> Self {
        let ttype = tf
            .and_then(|m| m.get("type"))
            .and_then(EvalVal::as_str)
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
            "spot_drill" | "countersink" | "chamfer_mill" | "engraver" => {
                let tip_rad = tf
                    .and_then(|m| q_val(m.get("tip_rad"), &[Dimension::Length]))
                    .or_else(|| {
                        tf.and_then(|m| q_val(m.get("tip_dia"), &[Dimension::Length, Dimension::Diameter]))
                            .map(|d| d * 0.5)
                    })
                    .unwrap_or(if ttype == "engraver" { 0.15 } else { 0.0 });
                let default_ang = if ttype == "engraver" { 60.0 } else { 90.0 };
                let angle_deg = tf
                    .and_then(|m| q_val(m.get("angle"), &[Dimension::Angle]))
                    .unwrap_or(default_ang)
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
    pub(crate) fn z_at_radius(self, tip_z: f64, dist: f64) -> f64 {
        match self {
            Self::Flat => tip_z,
            Self::Cone { half_tan, tip_rad } => {
                tip_z + (dist - tip_rad).max(0.0) / half_tan.max(1e-4)
            }
            Self::CenterDrill { pilot_r, pilot_len, cs_half_tan } => {
                if dist <= pilot_r {
                    tip_z + dist / 1.664_279_482
                } else {
                    tip_z + pilot_len + (dist - pilot_r) / cs_half_tan.max(1e-4)
                }
            }
            Self::Ball { radius } => {
                let r = radius.max(0.1);
                let d = dist.min(r);
                tip_z + r - (r * r - d * d).max(0.0).sqrt()
            }
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SimCollision {
    pub code: String,
    pub kind: String,
    pub message: String,
    pub setup_index: usize,
    pub setup_title: String,
    pub step_index: usize,
    pub step_title: String,
    pub move_index: usize,
    pub source_line: usize,
    pub tool_name: Option<String>,
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub dia: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SimToolInfo {
    pub name: String,
    pub tool_type: String,
    pub dia_mm: Option<f64>,
    pub flute_len_mm: Option<f64>,
    pub reach_mm: Option<f64>,
    pub width_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shank_dia_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub holder_dia_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub holder_len_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gauge_len_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub angle_deg: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub corner_rad_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flutes: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub neck_dia_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cut_width_mm: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SimCheckpoint {
    pub kind: String,
    pub title: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub work_offset: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub action: Option<String>,
    #[serde(default)]
    pub checklist: Vec<String>,
    pub confirm_label: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SimSegment {
    pub index: usize,
    pub kind: String,
    pub setup_index: usize,
    pub step_index: usize,
    pub step_title: String,
    pub op_kind: String,
    pub tool_name: Option<String>,
    pub source_line: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gcode_line: Option<usize>,
    pub from: [f64; 3],
    pub to: [f64; 3],
    pub from_dia: Option<f64>,
    pub to_dia: Option<f64>,
    pub collision: bool,
    pub pause_reason: Option<String>,
    pub released_clamps: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub checkpoint: Option<SimCheckpoint>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_axis: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub from_tool_axis: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rotary_deg: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub work_plane: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tailstock_state: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tailstock_z: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mode: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub controller_code: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub is_checkpoint: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub arc_center: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub arc_sweep_rad: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feed_mm_min: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spindle_rpm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub work_offset: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub active_g_code: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub retract_mode: Option<String>,
}

/// Lightweight per-setup modal state tracker that delta-encodes `feed_mm_min`,
/// `spindle_rpm`, and `work_offset` onto `SimSegment` so wire payloads stay tiny.
#[derive(Debug, Default)]
pub(crate) struct SimModalTracker {
    cur_feed: Option<f64>,
    cur_rpm: Option<f64>,
    cur_work_offset: Option<String>,
    last_emitted_feed: Option<f64>,
    last_emitted_rpm: Option<f64>,
    last_emitted_wo: Option<String>,
}

impl SimModalTracker {
    pub(crate) fn new(initial_work_offset: &str) -> Self {
        let wo = initial_work_offset.trim();
        Self {
            cur_work_offset: if wo.is_empty() { None } else { Some(wo.to_string()) },
            ..Default::default()
        }
    }

    pub(crate) fn observe(&mut self, mv: &Move) {
        if let Some(f) = mv.feed {
            if f.is_finite() && f > 0.0 {
                self.cur_feed = Some((f * 100.0).round() / 100.0);
            }
        }
        if let Some(rpm) = mv.spindle_rpm {
            if rpm.is_finite() && rpm > 0.0 {
                self.cur_rpm = Some(rpm.round());
            }
        }
        if let Some(wo) = mv
            .work_offset
            .as_deref()
            .or_else(|| mv.meta["work_offset"].as_str())
        {
            let trimmed = wo.trim();
            if !trimmed.is_empty() {
                self.cur_work_offset = Some(trimmed.to_string());
            }
        }
    }

    pub(crate) fn take_for_segment(
        &mut self,
        mv: &Move,
        seg_idx: usize,
        is_motion: bool,
    ) -> (Option<f64>, Option<f64>, Option<String>, Option<String>, Option<String>) {
        let feed_out = if self.cur_feed != self.last_emitted_feed {
            self.last_emitted_feed = self.cur_feed;
            self.cur_feed
        } else {
            None
        };
        let rpm_out = if self.cur_rpm != self.last_emitted_rpm {
            self.last_emitted_rpm = self.cur_rpm;
            self.cur_rpm
        } else {
            None
        };
        let wo_out = if seg_idx == 0 || self.cur_work_offset != self.last_emitted_wo {
            self.last_emitted_wo = self.cur_work_offset.clone();
            self.cur_work_offset.clone()
        } else {
            None
        };
        let active_g = if !is_motion {
            None
        } else {
            mv.meta["active_g_code"]
                .as_str()
                .map(str::to_string)
                .or_else(|| {
                    if mv.gcode_line.is_some() {
                        match mv.kind.as_str() {
                            "rapid" => Some("G00".into()),
                            "linear" => Some("G01".into()),
                            "arc_cw" => Some("G02".into()),
                            "arc_ccw" => Some("G03".into()),
                            "cycle_drill" => Some("G81".into()),
                            "cycle_peck" => Some("G83".into()),
                            "cycle_tap" => Some("G84".into()),
                            "cycle_thread" => Some("G92".into()),
                            _ => None,
                        }
                    } else {
                        None
                    }
                })
        };
        let retract = if matches!(mv.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap") {
            mv.meta["return_plane"]
                .as_str()
                .filter(|s| matches!(*s, "G98" | "G99"))
                .map(str::to_string)
        } else {
            None
        };
        (feed_out, rpm_out, wo_out, active_g, retract)
    }
}

pub(crate) fn compute_mill3_arc_geom(
    mv: &Move,
    cur_x: f64,
    cur_y: f64,
    cur_z: f64,
    next_x: f64,
    next_y: f64,
) -> Option<([f64; 3], f64)> {
    if !matches!(mv.kind.as_str(), "arc_cw" | "arc_ccw") {
        return None;
    }
    if mv.i.is_none() && mv.j.is_none() && mv.r.is_none() {
        return None;
    }
    let cw = mv.kind == "arc_cw";
    let same_xy = (next_x - cur_x).hypot(next_y - cur_y) < 1e-4;
    let (acx, acy, sweep) = if mv.i.is_some() || mv.j.is_some() {
        let cx_a = cur_x + mv.i.unwrap_or(0.0);
        let cy_a = cur_y + mv.j.unwrap_or(0.0);
        let r_a = (cur_x - cx_a).hypot(cur_y - cy_a);
        if r_a < 1e-4 {
            return None;
        }
        let s0 = (cur_y - cy_a).atan2(cur_x - cx_a);
        let sw = if same_xy {
            if cw { -std::f64::consts::TAU } else { std::f64::consts::TAU }
        } else {
            let s1 = (next_y - cy_a).atan2(next_x - cx_a);
            let mut d = s1 - s0;
            if cw {
                while d >= -1e-6 { d -= std::f64::consts::TAU; }
            } else {
                while d <= 1e-6 { d += std::f64::consts::TAU; }
            }
            d
        };
        (cx_a, cy_a, sw)
    } else {
        let r_raw = mv.r.unwrap_or(1.0);
        let r_abs = r_raw.abs();
        let dx_a = next_x - cur_x;
        let dy_a = next_y - cur_y;
        let chord = dx_a.hypot(dy_a);
        if chord < 1e-5 {
            return None;
        }
        let r_eff = r_abs.max(chord * 0.5);
        let h = (r_eff * r_eff - 0.25 * chord * chord).max(0.0).sqrt();
        let left_c = (!cw && r_raw > 0.0) || (cw && r_raw < 0.0);
        let sign = if left_c { 1.0 } else { -1.0 };
        let cx_a = 0.5 * (cur_x + next_x) - sign * (dy_a / chord) * h;
        let cy_a = 0.5 * (cur_y + next_y) + sign * (dx_a / chord) * h;
        let s0 = (cur_y - cy_a).atan2(cur_x - cx_a);
        let s1 = (next_y - cy_a).atan2(next_x - cx_a);
        let mut d = s1 - s0;
        if cw {
            while d >= -1e-6 { d -= std::f64::consts::TAU; }
        } else {
            while d <= 1e-6 { d += std::f64::consts::TAU; }
        }
        (cx_a, cy_a, d)
    };
    let r3 = |v: f64| (v * 1000.0).round() / 1000.0;
    let r4 = |v: f64| (v * 10000.0).round() / 10000.0;
    Some(([r3(acx), r3(acy), r3(cur_z)], r4(sweep)))
}

pub(crate) fn compute_lathe_arc_geom(
    mv: &Move,
    r0: f64,
    z0: f64,
    r1: f64,
    z1: f64,
) -> Option<([f64; 3], f64)> {
    if !matches!(mv.kind.as_str(), "arc_cw" | "arc_ccw") {
        return None;
    }
    let r_raw = mv.r?;
    let cw = mv.kind == "arc_cw";
    let r_abs = r_raw.abs();
    let dz = z1 - z0;
    let dr = r1 - r0;
    let chord = dz.hypot(dr);
    if chord < 1e-5 {
        return None;
    }
    let r_eff = r_abs.max(chord * 0.5);
    let h = (r_eff * r_eff - 0.25 * chord * chord).max(0.0).sqrt();
    let left_c = (!cw && r_raw > 0.0) || (cw && r_raw < 0.0);
    let sign = if left_c { 1.0 } else { -1.0 };
    let cz = 0.5 * (z0 + z1) - sign * (dr / chord) * h;
    let cr = 0.5 * (r0 + r1) + sign * (dz / chord) * h;
    let a0 = (r0 - cr).atan2(z0 - cz);
    let a1 = (r1 - cr).atan2(z1 - cz);
    let mut sweep = a1 - a0;
    if cw {
        while sweep >= -1e-6 {
            sweep -= std::f64::consts::TAU;
        }
    } else {
        while sweep <= 1e-6 {
            sweep += std::f64::consts::TAU;
        }
    }
    let r3 = |v: f64| (v * 1000.0).round() / 1000.0;
    let r4 = |v: f64| (v * 10000.0).round() / 10000.0;
    Some(([r3(cr), 0.0, r3(cz)], r4(sweep)))
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TailstockSimEvent {
    /// 0-based index into `SetupSimulation.segments` for the emitted `tailstock_engage`/`tailstock_retract` segment.
    pub segment_index: usize,
    /// `"engage"` or `"retract"`.
    pub action: String,
    /// Live center tip contact / seating Z position in mm (defaults to `0.0` machined front face if omitted).
    pub center_z_mm: f64,
    /// Retracted live center tip Z position in mm (parked clear in `+Z`).
    pub retracted_z_mm: f64,
    /// Resolved actuation mode: `"auto"` or `"manual"`.
    pub mode: String,
    /// Controller command for the selected machine (e.g. `"M21"`, `"M22"`, `"M56"`, `"M55"`, `"M78"`, `"M79"`, `"M25"`, `"M26"`, or `"M00"` for manual).
    pub controller_code: String,
    pub step_index: usize,
    pub step_title: String,
    pub source_line: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LatheStepSnapshot {
    pub step_index: usize,
    pub step_title: String,
    pub after_segment: usize,
    pub od_r: Vec<f64>,
    pub id_r: Vec<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LatheThreadZone {
    pub step_index: usize,
    pub after_segment: usize,
    pub spec: String,
    pub class: String,
    pub side: String,
    pub z_start_mm: f64,
    pub z_end_mm: f64,
    pub major_dia_mm: f64,
    pub minor_dia_mm: f64,
    pub pitch_mm: f64,
    pub thread_depth_mm: f64,
    pub chamfer_tenths: i64,
    pub tip_offset_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub form: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hand: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub taper_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flank_angle_deg: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LatheKnurlZone {
    pub step_index: usize,
    pub after_segment: usize,
    pub pattern: String,
    pub side: String,
    pub z_start_mm: f64,
    pub z_end_mm: f64,
    pub dia_mm: f64,
    pub pitch_mm: f64,
    pub depth_mm: f64,
    pub mode: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LatheSimData {
    pub resolution: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stock_form: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stock_across_flats_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub workpiece_source: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub z_zero_mode: Option<String>,
    pub stock_dia_mm: f64,
    pub pre_bore_mm: f64,
    pub z_min_mm: f64,
    pub z_max_mm: f64,
    pub jaw_face_z_mm: Option<f64>,
    pub grip_len_mm: f64,
    #[serde(default)]
    pub stick_out_mm: f64,
    pub tailstock_active: bool,
    #[serde(default)]
    pub tailstock_initial_active: bool,
    pub tailstock_center_z_mm: Option<f64>,
    #[serde(default)]
    pub tailstock_events: Vec<TailstockSimEvent>,
    pub bin_size_mm: f64,
    pub z_bins: Vec<f64>,
    pub initial_od_r: Vec<f64>,
    pub initial_id_r: Vec<f64>,
    pub final_od_r: Vec<f64>,
    pub final_id_r: Vec<f64>,
    pub step_snapshots: Vec<LatheStepSnapshot>,
    #[serde(default)]
    pub threads: Vec<LatheThreadZone>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub knurls: Vec<LatheKnurlZone>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub warnings: Vec<SimCollision>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SimClampBox {
    pub name: String,
    pub x_min: f64,
    pub x_max: f64,
    pub y_min: f64,
    pub y_max: f64,
    pub z_top: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub installed_at_segment: Option<usize>,
    pub released_at_segment: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub polygon: Option<Vec<[f64; 2]>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bite_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub overhang_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub workpiece_bounds: Option<[f64; 4]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mount: Option<String>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub is_stud: bool,
    /// Clamp force at the part (kN): the clamp's `force_kn:`, else the workholding's
    /// `clamp_force_kn:`. `None` when the program gives no clamp force.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub force_kn: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SimUnderSupportBox {
    pub name: String,
    pub x_min: f64,
    pub x_max: f64,
    pub y_min: f64,
    pub y_max: f64,
    pub z_top: f64,
    pub z_bottom: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stage_name: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub installed_at_segment: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub released_at_segment: Option<usize>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MillStepSnapshot {
    pub step_index: usize,
    pub step_title: String,
    pub after_segment: usize,
    pub heights_z_b64: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "shape", rename_all = "snake_case")]
pub enum CadContour2D {
    Rect {
        cx: f64,
        cy: f64,
        w: f64,
        h: f64,
        corner_rad: f64,
    },
    Circle {
        cx: f64,
        cy: f64,
        dia: f64,
    },
    Polygon {
        pts: Vec<[f64; 2]>,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum CadMillEvent {
    Face {
        at_segment: usize,
        z_new: f64,
    },
    Pocket {
        at_segment: usize,
        boundary: CadContour2D,
        islands: Vec<CadContour2D>,
        z_top: f64,
        z_bottom: f64,
        wall_alw: f64,
        floor_alw: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tool_rad: Option<f64>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        open_sides: Vec<String>,
    },
    OuterProfile {
        at_segment: usize,
        contour: CadContour2D,
        z_top: f64,
        z_bottom: f64,
        wall_alw: f64,
    },
    Hole {
        at_segment: usize,
        x: f64,
        y: f64,
        z_top: f64,
        depth: f64,
        dia: f64,
        hole_kind: String,
        tip_angle_deg: f64,
    },
    EdgeBreak {
        at_segment: usize,
        contour: CadContour2D,
        side: String,
        z_face: f64,
        size: f64,
    },
    FlatCut {
        at_segment: usize,
        x_min: f64,
        x_max: f64,
        y_plane: f64,
        z_top: f64,
        z_bottom: f64,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CadInheritedPocket {
    pub boundary: CadContour2D,
    pub islands: Vec<CadContour2D>,
    pub z_bottom: f64,
    pub z_top: f64,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub open_sides: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CadInheritedHole {
    pub x: f64,
    pub y: f64,
    pub dia: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CadInheritedOuter {
    pub contour: CadContour2D,
    pub z_bottom: f64,
    pub z_top: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CadInheritedBlindHole {
    pub x: f64,
    pub y: f64,
    pub dia: f64,
    pub z_top: f64,
    pub depth: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tip_angle_deg: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CadMillModel {
    pub stock_form: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub stock_dia_mm: Option<f64>,
    pub stock_min: [f64; 3],
    pub stock_max: [f64; 3],
    pub events: Vec<CadMillEvent>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inherited_outer: Option<CadContour2D>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub inherited_outers: Vec<CadInheritedOuter>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inherited_z_split: Option<f64>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub inherited_same_side: bool,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub inherited_bottom_pockets: Vec<CadInheritedPocket>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub inherited_through_holes: Vec<CadInheritedHole>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub inherited_blind_holes: Vec<CadInheritedBlindHole>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub inherited_through_pockets: Vec<CadInheritedPocket>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SetupHandoffInfo {
    pub mode: String,
    pub work_offset: String,
    pub from_datum: String,
    pub flip_note: String,
    pub manual_method: String,
    pub manual_note: String,
    pub checklist: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SimSubplatePin {
    pub name: String,
    pub x: f64,
    pub y: f64,
    pub dia: f64,
    pub z_bottom: f64,
    pub z_top: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SimSubplate {
    pub x_min: f64,
    pub x_max: f64,
    pub y_min: f64,
    pub y_max: f64,
    pub z_bottom: f64,
    pub z_top: f64,
    pub pins: Vec<SimSubplatePin>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SimDatumMarker {
    pub kind: String,
    pub label: String,
    pub active_from_segment: usize,
    pub x: f64,
    pub y: f64,
    pub z: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dia: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dia2: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub w: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub h: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub x2: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub y2: Option<f64>,
    #[serde(default)]
    pub g68_active: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct DimensionalAuditFinding {
    /// `"unmachined_ridge"` or `"floor_gouge"`.
    pub kind: String,
    /// Declared feature kind (`"face_mill"`, `"pocket"`, `"slot"`, `"drill"`, `"bore"`).
    pub feature_kind: String,
    pub step_index: usize,
    pub step_title: String,
    pub source_line: usize,
    pub x: f64,
    pub y: f64,
    pub actual_z_mm: f64,
    pub target_z_mm: f64,
    pub deviation_mm: f64,
    pub area_mm2: f64,
    pub message: String,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
pub struct MillDimensionalAudit {
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub unmachined_ridges: Vec<DimensionalAuditFinding>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub floor_gouges: Vec<DimensionalAuditFinding>,
}

impl MillDimensionalAudit {
    pub fn is_empty(&self) -> bool {
        self.unmachined_ridges.is_empty() && self.floor_gouges.is_empty()
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MillSimData {
    pub resolution: String,
    #[serde(default)]
    pub work_offset: String,
    pub stock_min: [f64; 3],
    pub stock_max: [f64; 3],
    pub nx: usize,
    pub ny: usize,
    pub height_scale: f64,
    pub initial_z_b64: String,
    pub final_z_b64: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bottom_z_b64: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub breakthrough_z_b64: Option<String>,
    pub jaw_top_z_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub front_jaw_y_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rear_jaw_y_mm: Option<f64>,
    pub parallels_top_z_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub front_parallel_y_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rear_parallel_y_mm: Option<f64>,
    pub workholding_type: Option<String>,
    /// Workholding clamp force (kN) from `workholding { clamp_force_kn: ... }`: vise clamp force,
    /// or the default force of every clamp that has no `force_kn:` of its own.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clamp_force_kn: Option<f64>,
    pub clamps: Vec<SimClampBox>,
    pub step_snapshots: Vec<MillStepSnapshot>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cad: Option<CadMillModel>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub handoff: Option<SetupHandoffInfo>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reseat_at_segment: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vise_stop_x_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub toe_clamps: Vec<SimClampBox>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub under_supports: Vec<SimUnderSupportBox>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub subplate: Option<SimSubplate>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub soft_jaw_contour: Option<CadContour2D>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub soft_jaw_depth_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub datum_markers: Vec<SimDatumMarker>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flip: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub from_setup: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub volumetric_mesh: Option<crate::volumetric_mill3::MillVolumetricMesh>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub warnings: Vec<SimCollision>,
    #[serde(default, skip_serializing_if = "MillDimensionalAudit::is_empty")]
    pub dimensional_audit: MillDimensionalAudit,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SimProfileOverlay {
    /// Declared profile or contour name (e.g., "od_front", "id_bore", "outer_profile").
    pub name: String,
    /// Kind: "od", "id", "face" (lathe turning profiles) or "contour" (2D milling contour).
    pub kind: String,
    /// Turning profile polyline as [r_mm, z_mm] pairs (arcs/chamfers/fillets flattened).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub points_rz: Vec<[f64; 2]>,
    /// 2D milling contour polyline as [x_mm, y_mm] pairs in setup WCS.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub points_xy: Vec<[f64; 2]>,
    /// True when the 2D milling contour forms a closed loop.
    #[serde(default)]
    pub closed: bool,
    /// Representative top Z plane (mm) for 2D milling contours.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub z_mm: Option<f64>,
    /// Bottom Z depth (mm) when referenced by pocket/contour/boss operations.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub z_bottom_mm: Option<f64>,
    /// Operation kinds referencing this profile/contour in this setup.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub used_by: Vec<String>,
    /// 1-based source line where this profile/contour is declared.
    #[serde(default)]
    pub source_line: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TouchPointRef {
    pub index: u8,
    pub label: String,
    pub xyz: [f64; 3],
    pub normal: [f64; 3],
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AxisReference {
    pub axis: String,
    pub label: String,
    pub chip: String,
    pub phase: String,
    pub method: String,
    pub owner: String,
    pub summary: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub formula: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub check_span_mm: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub check_tol_mm: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub check_note: Option<String>,
    #[serde(default)]
    pub datum_tags: Vec<String>,
    #[serde(default)]
    pub touch_points: Vec<TouchPointRef>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub span_line: Option<[[f64; 3]; 2]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub midpoint: Option<[f64; 3]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub highlight_edge: Option<[[f64; 3]; 2]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub highlight_plane_z: Option<f64>,
    pub active_from_segment: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SetupReferencingPlan {
    pub work_offset: String,
    pub pickup_mode: String,
    pub has_preliminary_cut: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub preliminary_cut_label: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub locate_at_segment: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pre_cut_xy_note: Option<String>,
    pub axes: Vec<AxisReference>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SetupSimulation {
    pub setup_index: usize,
    pub title: String,
    pub orientation: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gcode_program_key: Option<String>,
    pub tools: BTreeMap<String, SimToolInfo>,
    pub segments: Vec<SimSegment>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub profiles: Vec<SimProfileOverlay>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lathe: Option<LatheSimData>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mill: Option<MillSimData>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mill5: Option<crate::simulate_mill5::Mill5SimData>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub referencing: Option<SetupReferencingPlan>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub under_supports: Vec<SimUnderSupportBox>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SimulationResult {
    pub ok: bool,
    pub flavor: String,
    pub collision_count: usize,
    pub collisions: Vec<SimCollision>,
    pub setups: Vec<SetupSimulation>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub under_supports: Vec<SimUnderSupportBox>,
}

impl SimulationResult {
    /// Collect all non-fatal simulation physics warnings (e.g. `CNC-SIM05`) across all setups.
    pub fn all_warnings(&self) -> Vec<&SimCollision> {
        let mut warnings = Vec::new();
        for setup in &self.setups {
            if let Some(mill) = &setup.mill {
                warnings.extend(mill.warnings.iter());
            }
            if let Some(lathe) = &setup.lathe {
                warnings.extend(lathe.warnings.iter());
            }
        }
        warnings
    }

    /// Collect all part-vs-target dimensional audit findings (`unmachined_ridges` + `floor_gouges`)
    /// across all mill setups.
    pub fn all_dimensional_findings(&self) -> Vec<&DimensionalAuditFinding> {
        self.setups
            .iter()
            .filter_map(|s| s.mill.as_ref())
            .flat_map(|m| {
                m.dimensional_audit
                    .unmachined_ridges
                    .iter()
                    .chain(m.dimensional_audit.floor_gouges.iter())
            })
            .collect()
    }

    /// Push all simulation collisions as Error diagnostics and physics warnings (`CNC-SIM05`)
    /// as Warning diagnostics into a ValidationReport.
    pub fn append_diagnostics(&self, report: &mut ValidationReport) {
        for c in &self.collisions {
            let is_chuck_grip = c.kind == "zero_chuck_grip";
            let rule = match c.code.as_str() {
                "CNC-SIM01" => "sim_rapid_into_stock",
                "CNC-SIM02" => "sim_workholding_collision",
                "CNC-SIM03" => "sim_shank_or_clearance_collision",
                "CNC-SIM04" => "sim_illegal_axial_plunge",
                "CNC-SIM06" if is_chuck_grip => "sim_zero_chuck_grip",
                "CNC-SIM06" => "sim_zero_vise_grip",
                "CNC-SIM07" => "sim_workpiece_split_in_vise",
                "CNC-SIM09" => "sim_unsupported_parallel",
                _ => "sim_collision",
            };
            let hint = match c.code.as_str() {
                "CNC-SIM01" => Some("Verify retract/clearance planes and stock top Z so G00 rapids stay in clear air."),
                "CNC-SIM02" => Some("Increase jaw/clamp clearance or insert a clamp_swap step before entering this zone."),
                "CNC-SIM03" => Some("Use a longer-flute/longer-reach tool, slimmer holder stage, pre-drill pilot bore, or add roughing passes."),
                "CNC-SIM04" => Some("Use a center-cutting end mill, helical/ramped entry, pre-drilled pilot hole, or plunge in open air outside the stock."),
                "CNC-SIM06" if is_chuck_grip => Some("Adjust jaw_face_z or grip_len so the chuck jaws clamp solid stock or carried-over part stub."),
                "CNC-SIM06" => Some("Raise jaw_top_z to grip solid stock, use lower parallels, or adjust prior setup cuts so both vise jaws clamp real solid walls."),
                "CNC-SIM07" => Some("Mill excess stock down to chips before reaching the vise jaw clamping zone, leave a continuous solid web between both jaws, or re-order setups."),
                "CNC-SIM09" => Some("Adjust parallels_top_z, re-order prior underside cuts, or use custom stepped parallels/fixture supports so both parallels rest under real solid workpiece metal."),
                _ => None,
            };
            let span = if c.source_line > 0 {
                Some(SourceSpan::new(c.source_line, 1))
            } else {
                None
            };
            report.add_error(
                &c.code,
                rule,
                &c.message,
                span,
                Some(&c.setup_title),
                Some(&c.step_title),
                hint,
            );
            report.attach_last_hierarchy(
                (c.setup_index > 0).then_some(c.setup_index),
                (c.step_index > 0).then_some(c.step_index),
                None,
            );
            if c.code == "CNC-SIM06" {
                let (solid_grip_mm, jaw_height_mm, contact_pct) =
                    parse_vise_grip_metrics(&c.message);
                let z_lo = ((c.z - jaw_height_mm) * 100.0).round() / 100.0;
                let z_hi = (c.z * 100.0).round() / 100.0;
                let kind_name = if is_chuck_grip { "chuck_grip" } else { "vise_grip" };
                let label = if is_chuck_grip {
                    "CNC-SIM06 · 0.0mm chuck grip".to_string()
                } else {
                    "CNC-SIM06 · 0.0mm vise grip".to_string()
                };
                report.attach_last_location(DiagnosticLocation {
                    setup_index: (c.setup_index > 0).then_some(c.setup_index),
                    x: c.x,
                    y: c.y,
                    z: c.z,
                    dia: None,
                    kind: Some(kind_name.into()),
                    overlay_kind: Some(kind_name.into()),
                    short_label: Some(label),
                    z_span: Some([z_lo, z_hi]),
                    jaw_height_mm: Some(jaw_height_mm),
                    solid_grip_mm: Some(solid_grip_mm),
                    contact_pct: Some(contact_pct),
                    ..Default::default()
                });
            }
        }
        for w in self.all_warnings() {
            let is_chuck_grip_w = w.kind == "insufficient_chuck_grip";
            let rule = match w.code.as_str() {
                "CNC-SIM05" => "sim_unplanned_engagement_spike",
                "CNC-SIM06" if is_chuck_grip_w => "sim_insufficient_chuck_grip",
                "CNC-SIM06" => "sim_insufficient_vise_grip",
                "CNC-SIM08" => "sim_loose_scrap_slug",
                _ => "sim_warning",
            };
            let hint = match w.code.as_str() {
                "CNC-SIM05" => Some("Check for skipped roughing passes, unfaced stock steps, missing pilot holes, or stage-seam ridges before this cut."),
                "CNC-SIM06" if is_chuck_grip_w => Some("Increase grip_len, shift jaw_face_z onto full-diameter stock, or keep OD/part-off cuts clear of the chuck jaw grip zone."),
                "CNC-SIM06" => {
                    if w.kind == "off_center_vise_grip" {
                        Some("Place a matching parallel/spacer block of equal thickness at the opposite end of the vise jaws to prevent movable-jaw racking.")
                    } else {
                        Some("Raise jaw_top_z to grip higher on solid stock, use lower parallels, clamp with custom soft/step jaws, or reorder prior cuts so clamping walls stay full-height.")
                    }
                }
                "CNC-SIM08" => Some("Mill excess stock down to chips with a pocket/facing pass or add holding tabs so a loose solid scrap slug cannot jam or eject."),
                _ => None,
            };
            let span = if w.source_line > 0 {
                Some(SourceSpan::new(w.source_line, 1))
            } else {
                None
            };
            report.add_warning(
                &w.code,
                rule,
                &w.message,
                span,
                Some(&w.setup_title),
                Some(&w.step_title),
                hint,
            );
            let matches_last = report
                .diagnostics
                .last()
                .is_some_and(|d| d.code == w.code && d.message == w.message);
            if matches_last {
                report.attach_last_hierarchy(
                    (w.setup_index > 0).then_some(w.setup_index),
                    (w.step_index > 0).then_some(w.step_index),
                    None,
                );
                if w.code == "CNC-SIM06" {
                    let (solid_grip_mm, jaw_height_mm, contact_pct) =
                        parse_vise_grip_metrics(&w.message);
                    let z_lo = ((w.z - jaw_height_mm) * 100.0).round() / 100.0;
                    let z_hi = (w.z * 100.0).round() / 100.0;
                    let kind_name = if is_chuck_grip_w { "chuck_grip" } else { "vise_grip" };
                    let short_label = if w.kind == "off_center_vise_grip" {
                        "CNC-SIM06 · Off-center vise grip (add spacer block)".to_string()
                    } else if is_chuck_grip_w {
                        format!(
                            "CNC-SIM06 · Low chuck grip (~{solid_grip_mm:.1}mm / {jaw_height_mm:.1}mm, {contact_pct:.0}%)"
                        )
                    } else if jaw_height_mm > 0.05 {
                        format!(
                            "CNC-SIM06 · Low vise grip (~{solid_grip_mm:.1}mm / {jaw_height_mm:.1}mm, {contact_pct:.0}%)"
                        )
                    } else {
                        "CNC-SIM06 · 0.0mm vise grip".to_string()
                    };
                    report.attach_last_location(DiagnosticLocation {
                        setup_index: (w.setup_index > 0).then_some(w.setup_index),
                        x: w.x,
                        y: w.y,
                        z: w.z,
                        dia: None,
                        kind: Some(kind_name.into()),
                        overlay_kind: Some(kind_name.into()),
                        short_label: Some(short_label),
                        z_span: Some([z_lo, z_hi]),
                        jaw_height_mm: Some(jaw_height_mm),
                        solid_grip_mm: Some(solid_grip_mm),
                        contact_pct: Some(contact_pct),
                        ..Default::default()
                    });
                }
            }
        }
    }
}

/// Extract `(solid_grip_mm, jaw_height_mm, contact_pct)` from a formatted `CNC-SIM06` message.
fn parse_vise_grip_metrics(msg: &str) -> (f64, f64, f64) {
    let solid_grip = msg
        .split_once("touches ~")
        .and_then(|(_, rest)| rest.split_once("mm of the "))
        .and_then(|(num, _)| num.trim().parse::<f64>().ok())
        .unwrap_or(0.0);
    let jaw_height = msg
        .split_once("of the ")
        .and_then(|(_, rest)| rest.split_once("mm jaw height"))
        .and_then(|(num, _)| num.trim().parse::<f64>().ok())
        .unwrap_or(0.0);
    let contact_pct = msg
        .split_once("solid stock (")
        .and_then(|(_, rest)| rest.split_once("% grip"))
        .and_then(|(num, _)| num.trim().parse::<f64>().ok())
        .unwrap_or(0.0);
    (solid_grip, jaw_height, contact_pct)
}

pub fn extract_setup_profiles(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
) -> Vec<SimProfileOverlay> {
    let r3 = |v: f64| (v * 1000.0).round() / 1000.0;

    let collect_contour_refs = |fields: &HashMap<String, EvalVal>| -> Vec<String> {
        let mut names = Vec::new();
        for key in ["contour", "outer", "boundary", "profile"] {
            if let Some(s) = fields.get(key).and_then(EvalVal::as_str) {
                names.push(s.to_string());
            }
        }
        if let Some(EvalVal::List(items)) = fields.get("islands") {
            for item in items {
                if let Some(s) = item.as_str() {
                    names.push(s.to_string());
                }
            }
        }
        names
    };

    let mut all_used_profiles: HashSet<String> = HashSet::new();
    let mut all_used_contours: HashSet<String> = HashSet::new();
    for s in &prog.setups {
        for st in &s.steps {
            for op in &st.ops {
                if let Some(p) = op.fields.get("profile").and_then(EvalVal::as_str) {
                    if prog.profiles.contains_key(p) {
                        all_used_profiles.insert(p.to_string());
                    }
                }
                for c in collect_contour_refs(&op.fields) {
                    if prog.contours.contains_key(&c) {
                        all_used_contours.insert(c);
                    }
                }
            }
        }
    }

    let mut setup_prof_ops: HashMap<String, Vec<String>> = HashMap::new();
    let mut setup_cont_ops: HashMap<
        String,
        (Vec<String>, Option<f64>, Option<f64>, crate::expander::Transform2D),
    > = HashMap::new();

    for st in &setup.steps {
        for op in &st.ops {
            if let Some(p) = op.fields.get("profile").and_then(EvalVal::as_str) {
                if prog.profiles.contains_key(p) {
                    let entry = setup_prof_ops.entry(p.to_string()).or_default();
                    if !entry.contains(&op.kind) {
                        entry.push(op.kind.clone());
                    }
                }
            }
            let z_top = op
                .fields
                .get("z_top")
                .or_else(|| op.fields.get("top_z"))
                .and_then(EvalVal::as_qty)
                .map(|q| q.value + op.transform.dz);
            let z_bot = op
                .fields
                .get("z_bottom")
                .or_else(|| op.fields.get("bottom_z"))
                .and_then(EvalVal::as_qty)
                .map(|q| q.value + op.transform.dz)
                .or_else(|| {
                    op.fields
                        .get("depth")
                        .and_then(EvalVal::as_qty)
                        .map(|d| z_top.unwrap_or(op.transform.dz) - d.value.abs())
                });

            for c in collect_contour_refs(&op.fields) {
                if prog.contours.contains_key(&c) {
                    let entry = setup_cont_ops.entry(c).or_insert_with(|| {
                        (Vec::new(), z_top, z_bot, op.transform.clone())
                    });
                    if !entry.0.contains(&op.kind) {
                        entry.0.push(op.kind.clone());
                    }
                    if entry.1.is_none() && z_top.is_some() {
                        entry.1 = z_top;
                    }
                    if let Some(zb) = z_bot {
                        entry.2 = Some(match entry.2 {
                            Some(prev) => prev.min(zb),
                            None => zb,
                        });
                    }
                }
            }
        }
    }

    let (datum_shift_x, datum_shift_y) = if prog.flavor == "mill_3axis" {
        let df = crate::datum_frame::resolve_mill3_xy_datum(prog, setup);
        (df.shift_x, df.shift_y)
    } else {
        (0.0, 0.0)
    };

    let mut overlays = Vec::new();

    // 1. Turning profiles (OD / ID / Face)
    let mut prof_list: Vec<&crate::expander::EvaluatedProfile> = prog.profiles.values().collect();
    prof_list.sort_by(|a, b| a.span.line.cmp(&b.span.line).then_with(|| a.name.cmp(&b.name)));
    for prof in prof_list {
        let used_here = setup_prof_ops.contains_key(&prof.name);
        let unused_anywhere = !all_used_profiles.contains(&prof.name);
        if !used_here && !(unused_anywhere && setup.index == 1) {
            continue;
        }
        let segs = crate::lathe_path::explicit(prof);
        let pts_rz: Vec<[f64; 2]> = if !segs.is_empty() {
            crate::lathe_path::polyline(&segs)
                .into_iter()
                .map(|p| [r3(p.r), r3(p.z)])
                .collect()
        } else {
            prof.segments
                .iter()
                .map(|s| [r3(s.dia_mm * 0.5), r3(s.z_mm)])
                .collect()
        };
        if pts_rz.len() < 2 {
            continue;
        }
        overlays.push(SimProfileOverlay {
            name: prof.name.clone(),
            kind: prof.side.to_ascii_lowercase(),
            points_rz: pts_rz,
            points_xy: Vec::new(),
            closed: false,
            z_mm: None,
            z_bottom_mm: None,
            used_by: setup_prof_ops.remove(&prof.name).unwrap_or_default(),
            source_line: prof.span.line,
        });
    }

    // 2. 2D Milling contours
    let mut cont_list: Vec<&crate::expander::EvaluatedContour> = prog.contours.values().collect();
    cont_list.sort_by(|a, b| a.span.line.cmp(&b.span.line).then_with(|| a.name.cmp(&b.name)));
    for cont in cont_list {
        let used_here = setup_cont_ops.contains_key(&cont.name);
        let unused_anywhere = !all_used_contours.contains(&cont.name);
        if !used_here && !(unused_anywhere && setup.index == 1) {
            continue;
        }
        let (used_by, z_top, z_bot, xf) = setup_cont_ops
            .remove(&cont.name)
            .unwrap_or_else(|| (Vec::new(), Some(0.0), None, crate::expander::Transform2D::default()));

        let explicitly_open = cont.items.iter().any(|it| {
            it.fields
                .get("closed")
                .and_then(EvalVal::as_bool)
                == Some(false)
        });

        let (raw_pts, closed) = if let Some(poly) = crate::geom2d::contour_to_polygon(cont) {
            (poly, !explicitly_open)
        } else {
            // Fallback for 2-point open paths (start + line)
            let mut open_pts = Vec::new();
            for it in &cont.items {
                if matches!(it.kind.as_str(), "start" | "line" | "arc") {
                    if let Some(EvalVal::Tuple(t)) = it.fields.get("point") {
                        if t.len() >= 2 {
                            if let (Some(x), Some(y)) = (t[0].as_qty(), t[1].as_qty()) {
                                open_pts.push((x.value, y.value));
                            }
                        }
                    }
                }
            }
            (open_pts, false)
        };

        if raw_pts.len() < 2 {
            continue;
        }
        let pts_xy: Vec<[f64; 2]> = raw_pts
            .into_iter()
            .map(|(x, y)| {
                let (tx, ty) = xf.apply_xy(x, y);
                [r3(tx + datum_shift_x), r3(ty + datum_shift_y)]
            })
            .collect();

        overlays.push(SimProfileOverlay {
            name: cont.name.clone(),
            kind: "contour".to_string(),
            points_rz: Vec::new(),
            points_xy: pts_xy,
            closed,
            z_mm: Some(r3(z_top.unwrap_or(0.0))),
            z_bottom_mm: z_bot.map(r3),
            used_by,
            source_line: cont.span.line,
        });
    }

    overlays
}

pub fn simulate_program(prog: &ExpandedProgram, plan: &MotionPlan) -> SimulationResult {
    simulate_program_with_resolution(prog, plan, SimResolution::High)
}

#[derive(Debug, Clone)]
struct FinishedLatheSetupState {
    z_min: f64,
    z_max: f64,
    bin_size: f64,
    od_r: Vec<f64>,
    id_r: Vec<f64>,
    post_od_r: Vec<f64>,
    post_id_r: Vec<f64>,
    part_off_z: Option<f64>,
    part_off_kerf: f64,
    jaw_face_z: f64,
    carried_part_len: Option<f64>,
}

impl FinishedLatheSetupState {
    fn sample_at_z(&self, z: f64) -> Option<(f64, f64)> {
        if self.od_r.is_empty() {
            return None;
        }
        let z_eff = if let Some(po_z) = self.part_off_z {
            if z < po_z - self.bin_size * 1.5 {
                return None;
            }
            z.max(po_z + 1e-4)
        } else {
            z
        };
        if z_eff < self.z_min - self.bin_size || z_eff > self.z_max + self.bin_size {
            return None;
        }
        let idx = ((z_eff - self.z_min) / self.bin_size).floor() as isize;
        let clamped = idx.clamp(0, (self.od_r.len() - 1) as isize) as usize;
        Some((self.od_r[clamped], self.id_r[clamped]))
    }

    /// Sample the remaining bar stub behind the parting kerf, shifted so the newly parted
    /// bar face lies at `z = face_alw` in the next setup (`z <= face_alw`).
    /// Returns `Some((0.0, 0.0))` in front of the bar face, `Some((od, id))` inside the
    /// captured previous setup range, or `None` deeper inside the chuck/spindle bore.
    fn sample_remaining_bar_at_z(&self, z: f64, face_alw: f64) -> Option<(f64, f64)> {
        if self.od_r.is_empty() {
            return None;
        }
        let remnant_face = match self.part_off_z {
            Some(po_z) => po_z - self.part_off_kerf.max(0.0),
            None => 0.0,
        };
        if z > face_alw + self.bin_size * 0.6 {
            return Some((0.0, 0.0));
        }
        let z_prev = remnant_face + (z - face_alw);
        if z_prev < self.z_min - self.bin_size {
            return None;
        }
        // Sample strictly behind the kerf boundary to avoid picking up the zeroed kerf bin itself.
        let z_safe = z_prev.min(remnant_face - self.bin_size * 0.75);
        let idx = ((z_safe - self.z_min) / self.bin_size).floor() as isize;
        let clamped = idx.clamp(0, (self.od_r.len() - 1) as isize) as usize;
        let post_od = self.post_od_r.get(clamped).copied().unwrap_or(0.0);
        let post_id = self.post_id_r.get(clamped).copied().unwrap_or(0.0);
        if post_od > 0.05 {
            Some((post_od, post_id))
        } else {
            Some((self.od_r[clamped], self.id_r[clamped]))
        }
    }
}

#[derive(Debug, Clone)]
struct FinishedMillHole {
    x: f64,
    y: f64,
    dia: f64,
    z_top: f64,
    depth: f64,
    z_bottom: f64,
    is_through: bool,
    on_bottom: bool,
    tip_angle_deg: f64,
}

#[derive(Debug, Clone)]
struct FinishedMillSetupGeom {
    outer: Option<CadContour2D>,
    outer_z_bottom: Option<f64>,
    /// All distinct outer_profile contours carried/cut in this setup: `(contour, z_top, z_bottom)`.
    outers: Vec<(CadContour2D, f64, f64)>,
    /// `(boundary, islands, z_top, z_bottom, on_bottom, open_sides)`
    pockets: Vec<(CadContour2D, Vec<CadContour2D>, f64, f64, bool, Vec<String>)>,
    holes: Vec<FinishedMillHole>,
    removed_top_alw: f64,
    orientation: String,
    rot: crate::motion::Mat3i,
    stock_min: [f64; 3],
    stock_max: [f64; 3],
    raw_stock_center: [f64; 3],
    nx: usize,
    ny: usize,
    top_z: Vec<f64>,
    bottom_z: Vec<f64>,
    datum_shift: [f64; 2],
}

pub fn simulate_program_with_resolution(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    res: SimResolution,
) -> SimulationResult {
    simulate_program_with_lathe_context(prog, plan, res, None, None)
}

pub fn simulate_program_with_lathe_context(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    res: SimResolution,
    controller: Option<&str>,
    lathe_post: Option<&crate::motion::LathePostOptions>,
) -> SimulationResult {
    simulate_program_with_upstream_revolved(prog, plan, res, controller, lathe_post, None)
}

/// Simulate a compiled program with an optional upstream stepped revolved blank (`Turn -> Mill`
/// stock handoff). When `upstream_revolved` is `Some`, a downstream `mill_3axis` program starts
/// its 3D volumetric carving and heightfield directly from that exact turned workpiece.
pub fn simulate_program_with_upstream_revolved(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    res: SimResolution,
    controller: Option<&str>,
    lathe_post: Option<&crate::motion::LathePostOptions>,
    upstream_revolved: Option<&crate::turning_geom::RevolvedBlankSpec>,
) -> SimulationResult {
    let tools = build_tool_info(prog);
    let mut all_collisions = Vec::new();
    let mut setups = Vec::new();
    let mut finished_mill: HashMap<usize, FinishedMillSetupGeom> = HashMap::new();
    let mut published_mill_datums: HashMap<String, PublishedDatumGeom> = HashMap::new();
    let mut finished_lathe: HashMap<usize, (usize, FinishedLatheSetupState)> = HashMap::new();
    let active_revolved: Option<crate::turning_geom::RevolvedBlankSpec> = upstream_revolved
        .cloned()
        .or_else(|| crate::turning_geom::extract_revolved_stock(prog));
    let lathe_machine = if prog.flavor == "lathe" {
        let ctrl_id = controller.unwrap_or("syntec_22ta");
        crate::machines::resolve_machine_for_flavor(ctrl_id, "lathe").ok()
    } else {
        None
    };

    let mill_orientations = if prog.flavor == "mill_3axis" {
        crate::motion::resolve_setup_orientations(&prog.setups)
    } else {
        Vec::new()
    };

    // Enable cumulative 3D volumetric carryover for ALL multi-setup `mill_3axis` programs
    // (including 6-sided, +Z/-Z, +Z/+Z, and polygon billets), as well as any single-setup
    // program with undercut T-slot / keyseat operations.
    let has_tslot_undercut = prog.flavor == "mill_3axis"
        && (prog.setups.iter().any(|s| {
            s.steps.iter().any(|st| st.ops.iter().any(|op| op.kind == "t_slot"))
        }) || prog.tools.values().any(|tf| {
            matches!(
                tf.get("type").and_then(EvalVal::as_str),
                Some("t_slot_cutter" | "keyseat_cutter")
            )
        }));
    let has_side_setup = mill_orientations.iter().any(|o| {
        matches!(o.declared_axis, "+X" | "-X" | "+Y" | "-Y")
            || matches!(
                o.flip_mode,
                "stand_left_up" | "stand_right_up" | "stand_front_up" | "stand_back_up"
            )
    });
    let has_same_side_reclamp = plan.setups.len() >= 2
        && mill_orientations.windows(2).any(|w| {
            crate::motion::is_same_axis(w[0].declared_axis, w[1].declared_axis)
        });
    let is_poly_stock = prog.stock.get("size").is_none() && extract_stock_polygon(prog).is_some();
    // Keep pure 2-setup +Z <-> -Z block programs on crisp analytical 2.5D B-Rep (`volumetric_mesh = None`,
    // preserving `pure_two_sided_sensor_bracket_keeps_volumetric_mesh_none_with_zero_regression`), while
    // enabling cumulative 3D `VolumetricBlock3D` for all side-rotated, same-side reclamp, 3+ setup chain,
    // polygon-billet, and T-slot undercut programs.
    let is_pure_two_sided_z_flip = plan.setups.len() == 2
        && !has_side_setup
        && !has_tslot_undercut
        && !has_same_side_reclamp
        && !is_poly_stock;
    let mut vol_block: Option<crate::volumetric_mill3::VolumetricBlock3D> =
        if prog.flavor == "mill_3axis" && active_revolved.is_some() {
            active_revolved
                .as_ref()
                .and_then(|rev| crate::volumetric_mill3::VolumetricBlock3D::new_revolved(rev, res))
        } else if prog.flavor == "mill_3axis"
            && (has_tslot_undercut || (plan.setups.len() >= 2 && !is_pure_two_sided_z_flip))
        {
            let is_cyl_x = prog
                .stock
                .get("orientation")
                .and_then(EvalVal::as_str)
                .is_some_and(|o| o == "spindle_axis_along_x");
            if !is_cyl_x {
                match prog.stock.get("size") {
                    Some(EvalVal::Tuple(t)) if t.len() == 3 => {
                        let rw = t[0].as_qty().map(|q| q.value).unwrap_or(100.0);
                        let ry = t[1].as_qty().map(|q| q.value).unwrap_or(100.0);
                        let rh = t[2].as_qty().map(|q| q.value).unwrap_or(25.0);
                        Some(crate::volumetric_mill3::VolumetricBlock3D::new(rw, ry, rh, res))
                    }
                    _ => extract_stock_polygon(prog).and_then(|poly| {
                        let rh = q_val(
                            prog.stock.get("thickness").or_else(|| prog.stock.get("height")),
                            &[Dimension::Length],
                        )
                        .unwrap_or(25.0);
                        crate::volumetric_mill3::VolumetricBlock3D::new_polygon(&poly, rh, res)
                    }),
                }
            } else {
                None
            }
        } else {
            None
        };
    // Exact smooth revolved 3D CSG solid maintained alongside `vol_block` for Turn -> Mill
    // handoffs so cylindrical surfaces, stepped shoulders, bores, and milled keyways/flats/holes
    // keep full smooth visual fidelity instead of rasterizing into coarse voxel cubes.
    let mut revolved_csg: Option<crate::cad_csg3d::CsgSolid> =
        if prog.flavor == "mill_3axis" && vol_block.is_some() {
            active_revolved.as_ref().and_then(|rev| {
                let s = crate::cad_csg3d::revolved_blank_solid(rev, 48, crate::cad_csg3d::TAG_STOCK);
                (!s.is_empty()).then_some(s)
            })
        } else {
            None
        };
    // Track how much facing allowance has been removed from each canonical block face:
    // [0:+X, 1:-X, 2:+Y, 3:-Y, 4:+Z, 5:-Z]
    let mut faced_by_face = [0.0f64; 6];

    for (idx, sm) in plan.setups.iter().enumerate() {
        let Some(exp_setup) = prog.setups.get(idx) else {
            continue;
        };
        if prog.flavor == "lathe" {
            let from_setup_idx = exp_setup
                .workholding
                .get("from_setup")
                .and_then(EvalVal::as_qty)
                .map(|q| q.value.round() as usize)
                .or_else(|| if sm.index > 1 { Some(sm.index - 1) } else { None });
            let prev_ref = from_setup_idx
                .and_then(|k| finished_lathe.get(&k))
                .and_then(|(pidx, pst)| prog.setups.get(*pidx).map(|ps| (ps, pst)));
            let (s, fin_lathe) = simulate_lathe_setup(
                prog,
                exp_setup,
                sm,
                &tools,
                res,
                prev_ref,
                lathe_machine.as_ref(),
                lathe_post,
                &mut all_collisions,
            );
            finished_lathe.insert(sm.index, (idx, fin_lathe));
            setups.push(s);
        } else if prog.flavor == "mill_3axis" {
            let resolved_ori = mill_orientations.get(idx);
            let setup_rot = resolved_ori
                .map(|o| o.rot)
                .unwrap_or_else(|| crate::motion::default_rotation_for_axis(&exp_setup.orientation));
            let (s, fin) = simulate_mill_setup(
                prog,
                exp_setup,
                sm,
                &tools,
                res,
                &finished_mill,
                &published_mill_datums,
                resolved_ori,
                has_side_setup,
                active_revolved.as_ref(),
                vol_block.as_mut(),
                revolved_csg.as_mut(),
                &mut faced_by_face,
                &mut all_collisions,
            );
            collect_setup_published_datums(prog, exp_setup, setup_rot, &mut published_mill_datums);
            finished_mill.insert(sm.index, fin);
            setups.push(s);
        } else if prog.flavor == "mill_5axis" {
            let s = crate::simulate_mill5::simulate_mill5_setup(
                prog,
                exp_setup,
                sm,
                &tools,
                res,
                &mut all_collisions,
            );
            setups.push(s);
        } else if prog.flavor == "mill_turn" {
            let s = crate::simulate_millturn::simulate_millturn_setup(
                prog,
                exp_setup,
                sm,
                &tools,
                res,
                &mut all_collisions,
            );
            setups.push(s);
        }
    }

    let under_supports: Vec<SimUnderSupportBox> = setups
        .iter()
        .find_map(|s| {
            if !s.under_supports.is_empty() {
                Some(s.under_supports.clone())
            } else {
                None
            }
        })
        .unwrap_or_default();

    SimulationResult {
        ok: all_collisions.is_empty(),
        flavor: prog.flavor.clone(),
        collision_count: all_collisions.len(),
        collisions: all_collisions,
        setups,
        under_supports,
    }
}

pub fn encode_heights_b64(heights: &[f64]) -> String {
    let mut bytes = Vec::with_capacity(heights.len() * 2);
    for &h in heights {
        let q = (h / HEIGHT_SCALE_MM)
            .round()
            .clamp(i16::MIN as f64, i16::MAX as f64) as i16;
        bytes.extend_from_slice(&q.to_le_bytes());
    }
    base64_encode(&bytes)
}

fn base64_encode(input: &[u8]) -> String {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(input.len().div_ceil(3) * 4);
    let mut i = 0;
    while i + 3 <= input.len() {
        let n = ((input[i] as u32) << 16) | ((input[i + 1] as u32) << 8) | (input[i + 2] as u32);
        out.push(TABLE[((n >> 18) & 63) as usize] as char);
        out.push(TABLE[((n >> 12) & 63) as usize] as char);
        out.push(TABLE[((n >> 6) & 63) as usize] as char);
        out.push(TABLE[(n & 63) as usize] as char);
        i += 3;
    }
    let rem = input.len() - i;
    if rem == 1 {
        let n = (input[i] as u32) << 16;
        out.push(TABLE[((n >> 18) & 63) as usize] as char);
        out.push(TABLE[((n >> 12) & 63) as usize] as char);
        out.push('=');
        out.push('=');
    } else if rem == 2 {
        let n = ((input[i] as u32) << 16) | ((input[i + 1] as u32) << 8);
        out.push(TABLE[((n >> 18) & 63) as usize] as char);
        out.push(TABLE[((n >> 12) & 63) as usize] as char);
        out.push(TABLE[((n >> 6) & 63) as usize] as char);
        out.push('=');
    }
    out
}

fn r2(v: f64) -> f64 {
    let x = (v * 100.0).round() / 100.0;
    if x == 0.0 { 0.0 } else { x }
}

fn q_val(v: Option<&EvalVal>, dims: &[Dimension]) -> Option<f64> {
    let q = v?.as_qty()?;
    if dims.is_empty() || dims.contains(&q.dimension) {
        Some(q.value)
    } else {
        None
    }
}

pub(crate) fn build_tool_info(prog: &ExpandedProgram) -> BTreeMap<String, SimToolInfo> {
    let mut out = BTreeMap::new();
    for (name, tf) in &prog.tools {
        let tool_type = tf
            .get("type")
            .and_then(EvalVal::as_str)
            .unwrap_or("tool")
            .to_string();
        let dia_mm = q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter])
            .or_else(|| q_val(tf.get("stylus_dia"), &[Dimension::Length, Dimension::Diameter]))
            .or_else(|| q_val(tf.get("tip_dia"), &[Dimension::Length, Dimension::Diameter]))
            .or_else(|| {
                tf.get("spec")
                    .and_then(EvalVal::as_str)
                    .and_then(|s| {
                        crate::validator::parse_iso_metric(s)
                            .map(|(d, _)| d)
                            .or_else(|| crate::turning_geom::parse_thread_spec(s).map(|t| t.major_dia_mm))
                    })
            })
            .map(r2);
        let flute_len_mm = q_val(tf.get("flute_len"), &[Dimension::Length]).map(r2);
        let reach_mm = q_val(tf.get("reach"), &[Dimension::Length])
            .or_else(|| q_val(tf.get("stylus_len"), &[Dimension::Length]))
            .or_else(|| q_val(tf.get("length"), &[Dimension::Length]))
            .or_else(|| q_val(tf.get("max_depth"), &[Dimension::Length]))
            .or_else(|| q_val(tf.get("max_reach"), &[Dimension::Length]))
            .map(r2);
        let width_mm = q_val(tf.get("width"), &[Dimension::Length]).map(r2);
        let shank_dia_mm = q_val(tf.get("shank_dia"), &[Dimension::Length, Dimension::Diameter])
            .or_else(|| q_val(tf.get("body_dia"), &[Dimension::Length, Dimension::Diameter]))
            .map(r2);
        let holder_dia_mm = q_val(tf.get("holder_dia"), &[Dimension::Length, Dimension::Diameter]).map(r2);
        let holder_len_mm = q_val(tf.get("holder_len"), &[Dimension::Length]).map(r2);
        let gauge_len_mm = q_val(tf.get("gauge_len"), &[Dimension::Length]).map(r2);
        let angle_deg = q_val(tf.get("angle"), &[Dimension::Angle, Dimension::Count])
            .or_else(|| q_val(tf.get("point_angle"), &[Dimension::Angle, Dimension::Count]))
            .or_else(|| q_val(tf.get("tip_angle"), &[Dimension::Angle, Dimension::Count]))
            .or_else(|| match tool_type.as_str() {
                "twist_drill" => Some(118.0),
                "u_drill" | "indexable_drill" => Some(180.0),
                "spot_drill" | "chamfer_mill" | "countersink" => Some(90.0),
                "engraver" => Some(60.0),
                "center_drill" => Some(60.0),
                "od_thread" | "id_thread" | "thread_mill" => {
                    let form = tf.get("form").and_then(EvalVal::as_str).unwrap_or("");
                    if form.contains("55") {
                        Some(55.0)
                    } else if form.contains("29") {
                        Some(29.0)
                    } else {
                        Some(60.0)
                    }
                }
                _ => None,
            })
            .map(r2);
        let corner_rad_mm = q_val(tf.get("corner_rad"), &[Dimension::Length, Dimension::Radius])
            .or_else(|| q_val(tf.get("tip_rad"), &[Dimension::Length, Dimension::Radius]))
            .or_else(|| q_val(tf.get("nose_rad"), &[Dimension::Length, Dimension::Radius]))
            .or_else(|| {
                if tool_type == "ball_end_mill" {
                    dia_mm.map(|d| d * 0.5)
                } else {
                    None
                }
            })
            .map(r2);
        let flutes = tf
            .get("flutes")
            .or_else(|| tf.get("inserts"))
            .or_else(|| tf.get("teeth"))
            .and_then(EvalVal::as_qty)
            .map(|q| q.value.round().max(0.0) as u32)
            .filter(|&n| n > 0);
        let is_tslot_t = matches!(tool_type.as_str(), "t_slot_cutter" | "keyseat_cutter");
        let neck_dia_mm = q_val(tf.get("neck_dia"), &[Dimension::Length, Dimension::Diameter])
            .or_else(|| if is_tslot_t { shank_dia_mm } else { None })
            .map(r2);
        let cut_width_mm = q_val(tf.get("cut_width"), &[Dimension::Length])
            .or_else(|| q_val(tf.get("thickness"), &[Dimension::Length]))
            .or_else(|| if is_tslot_t { flute_len_mm } else { None })
            .map(r2);
        out.insert(
            name.clone(),
            SimToolInfo {
                name: name.clone(),
                tool_type,
                dia_mm,
                flute_len_mm,
                reach_mm,
                width_mm,
                shank_dia_mm,
                holder_dia_mm,
                holder_len_mm,
                gauge_len_mm,
                angle_deg,
                corner_rad_mm,
                flutes,
                neck_dia_mm,
                cut_width_mm,
            },
        );
    }
    out
}

// ============================================================================
// LATHE 2D AXISYMMETRIC SIMULATION
// ============================================================================

#[allow(clippy::too_many_arguments)]
fn simulate_lathe_setup(
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
    sm: &SetupMotion,
    tools: &BTreeMap<String, SimToolInfo>,
    res: SimResolution,
    prev_lathe: Option<(&ExpandedSetup, &FinishedLatheSetupState)>,
    lathe_machine: Option<&crate::machines::MachineProfile>,
    lathe_post: Option<&crate::motion::LathePostOptions>,
    all_collisions: &mut Vec<SimCollision>,
) -> (SetupSimulation, FinishedLatheSetupState) {
    let stock_spec = crate::turning_geom::resolve_turning_stock(&prog.stock, 40.0);
    let stock_dia = stock_spec.envelope_dia_mm;
    let pre_bore = q_val(
        prog.stock
            .get("pre_bore")
            .or_else(|| prog.stock.get("id"))
            .or_else(|| prog.stock.get("bore")),
        &[Dimension::Length, Dimension::Diameter],
    )
    .unwrap_or(0.0);
    let stick_out = q_val(prog.stock.get("stick_out"), &[Dimension::Length])
        .or_else(|| {
            q_val(
                prog.stock
                    .get("length")
                    .or_else(|| prog.stock.get("thickness"))
                    .or_else(|| prog.stock.get("len")),
                &[Dimension::Length],
            )
        })
        .unwrap_or(80.0);
    let jaw_face_z = q_val(exp_setup.workholding.get("jaw_face_z"), &[Dimension::Length]);
    let declared_grip_len = q_val(exp_setup.workholding.get("grip_len"), &[Dimension::Length]);
    let jaw_margin = q_val(exp_setup.safety.get("jaw_margin"), &[Dimension::Length]).unwrap_or(2.0);
    let is_between_centers = exp_setup
        .workholding
        .get("chuck")
        .or_else(|| exp_setup.workholding.get("type"))
        .and_then(EvalVal::as_str)
        == Some("between_centers");
    let mut planned_radial_doc_by_line: HashMap<usize, f64> = HashMap::new();
    let mut planned_radial_doc_by_tool: HashMap<String, f64> = HashMap::new();
    for st in &exp_setup.steps {
        for op in &st.ops {
            if matches!(op.kind.as_str(), "turn_rough" | "bore_rough") {
                if let Some(doc) = q_val(op.fields.get("doc"), &[Dimension::Length]) {
                    if doc > 0.0 {
                        planned_radial_doc_by_line.insert(op.span.line, doc);
                        if let Some(tname) = op.fields.get("tool").and_then(EvalVal::as_str) {
                            let entry = planned_radial_doc_by_tool
                                .entry(tname.to_string())
                                .or_insert(0.0);
                            if doc > *entry {
                                *entry = doc;
                            }
                        }
                    }
                }
            }
        }
    }
    let tailstock_initial_active = exp_setup
        .workholding
        .get("tailstock_active")
        .and_then(EvalVal::as_bool)
        .unwrap_or(is_between_centers);
    let mut tailstock_active = tailstock_initial_active;
    let mut tailstock_center_z = q_val(exp_setup.workholding.get("tailstock_center_z"), &[Dimension::Length])
        .or_else(|| if tailstock_initial_active { Some(8.0) } else { None });
    let (lathe_headstock, lathe_turret, lathe_default_mounting) =
        crate::turning_geom::resolve_lathe_machine_layout(&prog.machine, lathe_machine);
    let default_lathe_post = crate::motion::LathePostOptions::default();
    let eff_lathe_post = lathe_post.unwrap_or(&default_lathe_post);
    let z_zero_mode = crate::validator::resolve_lathe_z_zero(exp_setup);
    let is_back_datum = z_zero_mode.is_back_datum();
    let back_front_z = if is_back_datum {
        crate::validator::lathe_front_face_z(prog, exp_setup)
    } else {
        0.0
    };

    let mut z_max = back_front_z;
    let mut face_from_max: Option<f64> = None;
    let mut face_to_min: Option<f64> = None;
    for st in &exp_setup.steps {
        for op in &st.ops {
            if op.kind == "face" {
                if let Some(fz) = q_val(op.fields.get("from_z"), &[Dimension::Length]) {
                    z_max = z_max.max(fz);
                    face_from_max = Some(face_from_max.map_or(fz, |cur| cur.max(fz)));
                }
                if let Some(tz) = q_val(op.fields.get("to_z"), &[Dimension::Length]) {
                    face_to_min = Some(face_to_min.map_or(tz, |cur| cur.min(tz)));
                }
            }
        }
    }
    let setup_face_alw = match (face_from_max, face_to_min) {
        (Some(f), Some(t)) if f > t => f - t,
        (Some(f), None) if f > 0.0 => f,
        _ => 0.0,
    };

    let wp_mode = crate::validator::resolve_lathe_workpiece_mode(exp_setup);
    let eff_prev_lathe = match wp_mode {
        crate::validator::LatheWorkpieceMode::Stock => None,
        crate::validator::LatheWorkpieceMode::Parted
        | crate::validator::LatheWorkpieceMode::RemainingStock => prev_lathe,
    };
    let flipped = wp_mode == crate::validator::LatheWorkpieceMode::Parted
        && eff_prev_lathe.is_some()
        && (sm.flipped || crate::validator::lathe_setup_flipped(exp_setup));
    let flip_len: Option<f64> = if let Some((prev_exp_setup, prev_state)) = eff_prev_lathe {
        if flipped {
            // What the program declares, then the part the previous setup actually carried, and
            // only then the stock/stick-out guess (which always answers, so it must come last).
            crate::validator::infer_lathe_flip_length_declared(prog, prev_exp_setup, exp_setup)
                .or_else(|| prev_state.part_off_z.map(|pz| (-pz - setup_face_alw).max(0.5)))
                .or_else(|| prev_state.carried_part_len.map(|pl| (pl - setup_face_alw).max(0.5)))
                .or_else(|| crate::validator::lathe_flip_length_fallback(prog, prev_exp_setup, exp_setup))
                .or_else(|| Some(((-prev_state.z_min) - setup_face_alw).max(0.5)))
        } else {
            None
        }
    } else {
        None
    };

    let min_cut_z = sm
        .moves
        .iter()
        .filter(|m| {
            matches!(
                m.kind.as_str(),
                "linear"
                    | "arc_cw"
                    | "arc_ccw"
                    | "cycle_drill"
                    | "cycle_peck"
                    | "cycle_tap"
                    | "cycle_thread"
            )
        })
        .filter_map(|m| m.z)
        .fold(0.0f64, f64::min);

    let carried_len_opt: Option<f64> = if wp_mode == crate::validator::LatheWorkpieceMode::Parted {
        if let Some((_, prev_state)) = eff_prev_lathe {
            if flipped {
                flip_len
            } else if let Some(pz) = prev_state.part_off_z {
                Some((-pz).max(0.5))
            } else {
                prev_state.carried_part_len
            }
        } else {
            None
        }
    } else {
        None
    };

    let remaining_stick_out_opt: Option<f64> =
        if wp_mode == crate::validator::LatheWorkpieceMode::RemainingStock {
            eff_prev_lathe.and_then(|(_, prev_state)| {
                prev_state.part_off_z.map(|po_z| {
                    let remnant_face = po_z - prev_state.part_off_kerf.max(0.0);
                    (remnant_face - setup_face_alw - prev_state.jaw_face_z).max(5.0)
                })
            })
        } else {
            None
        };

    let (z_min, grip_len, eff_jaw_face_z_opt, eff_stick_out) = if is_back_datum {
        if wp_mode == crate::validator::LatheWorkpieceMode::Parted {
            if let Some((_, prev_state)) = eff_prev_lathe {
                if let Some(pz) = prev_state.part_off_z {
                    z_max = z_max.max((-pz).max(0.5));
                } else if let Some(cl) = prev_state.carried_part_len {
                    z_max = z_max.max(cl);
                }
            }
        }
        if let Some(jfz) = jaw_face_z {
            let gl = declared_grip_len
                .unwrap_or(if jfz > 0.5 { jfz } else { 15.0 })
                .max(0.0);
            let zm = (jfz - gl).min(0.0);
            (zm, gl, Some(jfz), (z_max - jfz).max(0.0))
        } else {
            let gl = declared_grip_len.unwrap_or(15.0).max(0.0);
            let zm = if wp_mode == crate::validator::LatheWorkpieceMode::Parted
                && eff_prev_lathe.is_some()
            {
                0.0
            } else {
                -gl
            };
            (zm, gl, Some(0.0), z_max.max(0.0))
        }
    } else if let Some(clen) = carried_len_opt {
        if let Some(jfz) = jaw_face_z {
            let gl = declared_grip_len.unwrap_or(25.0).max(0.0);
            let zm = (jfz - gl).min(-clen).min(min_cut_z - 2.0).min(-10.0);
            (zm, gl, Some(jfz), (-jfz).max(0.0))
        } else {
            // No explicit jaw_face_z on carried-over setup: fit Z extent cleanly to parted blank
            // instead of generating phantom bar length from Op 1's raw stick_out.
            let zm = (-clen).min(min_cut_z - 2.0).min(-10.0);
            let gl = match declared_grip_len {
                Some(g) => g.max(0.0),
                None => {
                    let base_g = (clen * 0.45).clamp(6.0, 25.0);
                    let avail_behind_cut = if min_cut_z < -0.5 {
                        ((min_cut_z - jaw_margin) - zm).max(4.0)
                    } else {
                        (-zm) * 0.75
                    };
                    base_g.min(avail_behind_cut).min((-zm) * 0.75).max(4.0)
                }
            };
            let zm_fin = zm.min(-gl);
            if declared_grip_len.is_some() {
                // The blank's far end (z = -clen) sits `gl` deep in the jaws: check against that
                // jaw face instead of skipping the chuck collision check.
                let jfz = (gl - clen).min(0.0);
                (zm_fin.min(jfz - gl), gl, Some(jfz), (-jfz).max(0.0))
            } else {
                let jfz_inferred = zm_fin + gl;
                (zm_fin, gl, None, (-jfz_inferred).max(0.0))
            }
        }
    } else if let Some(rem_so) = remaining_stick_out_opt {
        let gl = declared_grip_len.unwrap_or(25.0).max(0.0);
        let eff_jfz = jaw_face_z.unwrap_or(-rem_so);
        let zm = (eff_jfz - gl).min(min_cut_z - 2.0).min(-10.0);
        (zm, gl, Some(eff_jfz), (-eff_jfz).max(0.0))
    } else {
        let gl = declared_grip_len.unwrap_or(25.0);
        let jaw_face = jaw_face_z.unwrap_or(-stick_out);
        ((jaw_face - gl.max(0.0)).min(-20.0), gl, jaw_face_z, stick_out)
    };

    let span_z = (z_max - z_min).max(10.0);
    let target_bin = res.lathe_bin_mm();
    let max_bins = match res {
        SimResolution::Standard => 600.0,
        SimResolution::High => 1000.0,
        SimResolution::Ultra => 1600.0,
    };
    let bin_size = if span_z / target_bin > max_bins {
        (span_z / max_bins * 100.0).ceil() / 100.0
    } else {
        target_bin
    };
    let n_bins = ((span_z / bin_size).ceil() as usize).max(10);
    let z_bins: Vec<f64> = (0..n_bins)
        .map(|i| r2(z_min + (i as f64 + 0.5) * bin_size))
        .collect();

    // Initialize starting OD/ID profile according to `workholding.workpiece`:
    // - `parted` (default on Setup 2+): carry over machined/parted blank (starting from empty air).
    // - `stock`: start fresh from raw bar stock (`stock_dia`, `pre_bore`).
    // - `remaining_stock`: carry over the remaining bar stub behind the parting kerf, re-zeroed at Z=0.
    let (initial_od_r, initial_id_r) = match (wp_mode, eff_prev_lathe) {
        (crate::validator::LatheWorkpieceMode::RemainingStock, Some((_, prev_state))) => {
            let mut init_od: Vec<f64> = vec![r2(stock_dia / 2.0); n_bins];
            let mut init_id: Vec<f64> = vec![r2(pre_bore / 2.0); n_bins];
            for i in 0..n_bins {
                if let Some((prev_od, prev_id)) =
                    prev_state.sample_remaining_bar_at_z(z_bins[i], setup_face_alw)
                {
                    if prev_od > 0.05 {
                        init_od[i] = r2(prev_od.min(stock_dia / 2.0));
                        init_id[i] = r2(prev_id.max(pre_bore / 2.0).min(init_od[i]));
                    } else {
                        init_od[i] = 0.0;
                        init_id[i] = 0.0;
                    }
                }
            }
            (init_od, init_id)
        }
        (crate::validator::LatheWorkpieceMode::Parted, Some((_, prev_state))) => {
            let mut init_od: Vec<f64> = vec![0.0; n_bins];
            let mut init_id: Vec<f64> = vec![0.0; n_bins];
            if flipped {
                let prev_was_back = eff_prev_lathe
                    .is_some_and(|(ps, _)| crate::validator::resolve_lathe_z_zero(ps).is_back_datum());
                let l_fin = flip_len.unwrap_or(0.0);
                for i in 0..n_bins {
                    let z_prev = if is_back_datum && !prev_was_back {
                        // Op 1 front face (z_prev = 0) seats at Op 2 jaw stop (z_cur = 0),
                        // and Op 1 parted back face (z_prev = -L) sits at z_cur = +L.
                        -z_bins[i]
                    } else {
                        -l_fin - z_bins[i]
                    };
                    if let Some((prev_od, prev_id)) = prev_state.sample_at_z(z_prev) {
                        if prev_od > 0.05 {
                            init_od[i] = r2(prev_od.min(stock_dia / 2.0));
                            init_id[i] = r2(prev_id.max(pre_bore / 2.0).min(init_od[i]));
                        }
                    }
                }
            } else {
                let has_part_off = prev_state.part_off_z.is_some();
                let bar_back_od = prev_state.od_r.first().copied().unwrap_or(stock_dia / 2.0);
                let bar_back_id = prev_state.id_r.first().copied().unwrap_or(pre_bore / 2.0);
                for i in 0..n_bins {
                    let z_prev = z_bins[i];
                    if let Some((prev_od, prev_id)) = prev_state.sample_at_z(z_prev) {
                        if prev_od > 0.05 {
                            init_od[i] = r2(prev_od.min(stock_dia / 2.0));
                            init_id[i] = r2(prev_id.max(pre_bore / 2.0).min(init_od[i]));
                        }
                    } else if !has_part_off
                        && z_prev < prev_state.z_min - prev_state.bin_size
                        && bar_back_od > 0.05
                    {
                        init_od[i] = r2(bar_back_od.min(stock_dia / 2.0));
                        init_id[i] = r2(bar_back_id.max(pre_bore / 2.0).min(init_od[i]));
                    }
                }
            }
            (init_od, init_id)
        }
        _ => (
            vec![r2(stock_dia / 2.0); n_bins],
            vec![r2(pre_bore / 2.0); n_bins],
        ),
    };

    let mut od_r = initial_od_r.clone();
    let mut id_r = initial_id_r.clone();
    let mut pre_partoff_state: Option<(Vec<f64>, Vec<f64>, f64, f64)> = None;

        let (si_dia, si_z) = match exp_setup.safety.get("safe_index") {
            Some(EvalVal::Tuple(t)) if t.len() == 2 => (
                t[0].as_qty().map(|q| q.value).unwrap_or(stock_dia + 80.0),
                t[1].as_qty().map(|q| q.value).unwrap_or(back_front_z + 50.0),
            ),
            _ => (stock_dia + 80.0, back_front_z + 50.0),
        };

    let mut cur_dia = si_dia;
    let mut cur_z = si_z;
    let mut cur_tool: Option<String> = None;
    let mut segments: Vec<SimSegment> = Vec::new();
    let mut step_snapshots: Vec<LatheStepSnapshot> = Vec::new();
    let mut threads: Vec<LatheThreadZone> = Vec::new();
    let mut knurls: Vec<LatheKnurlZone> = Vec::new();
    let mut tailstock_events: Vec<TailstockSimEvent> = Vec::new();
    let mut seen_collisions: HashSet<(usize, usize, String)> = HashSet::new();
    let mut warnings: Vec<SimCollision> = Vec::new();
    let mut seen_warnings: HashSet<(usize, usize, String)> = HashSet::new();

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

    let mut last_step: Option<(usize, String)> = None;
    let mut modals = SimModalTracker::new(&sm.work_offset);

    for mv in &sm.moves {
        modals.observe(mv);
        if mv.kind == "tool_change" {
            cur_tool = mv.tool_name.clone();
            continue;
        }
        if matches!(mv.kind.as_str(), "spindle" | "coolant" | "dwell") {
            continue;
        }

        if mv.op_kind != "setup_end" {
            if let Some((prev_idx, ref prev_title)) = last_step {
                if prev_idx != mv.step_index && !segments.is_empty() {
                    step_snapshots.push(LatheStepSnapshot {
                        step_index: prev_idx,
                        step_title: prev_title.clone(),
                        after_segment: segments.len().saturating_sub(1),
                        od_r: od_r.iter().map(|&v| r2(v)).collect(),
                        id_r: id_r.iter().map(|&v| r2(v)).collect(),
                    });
                }
            }
            last_step = Some((mv.step_index, mv.step_title.clone()));
        }

        if mv.kind == "tailstock" {
            let act_raw = mv.meta["action"].as_str().unwrap_or("retract");
            let is_engage = matches!(act_raw, "engage" | "advance" | "in");
            let act_norm = if is_engage { "engage" } else { "retract" };
            tailstock_active = is_engage;
            if let Some(cz) = mv.meta["center_z_mm"].as_f64() {
                tailstock_center_z = Some(cz);
            }
            let event_center_z = r2(mv.meta["center_z_mm"]
                .as_f64()
                .or(tailstock_center_z)
                .unwrap_or(0.0));
            let retracted_z = r2(z_max.max(0.0).max(event_center_z) + 60.0);

            let is_manual = match lathe_machine {
                Some(m) => crate::post_lathe::tailstock_is_manual(mv, m),
                None => mv.meta["mode"].as_str() == Some("manual"),
            };
            let mode_str = if is_manual { "manual" } else { "auto" };
            let controller_code = if is_manual {
                "M00".to_string()
            } else if let Some(m) = lathe_machine {
                let (eng, ret) = crate::post_lathe::resolve_tailstock_mcodes(m, eff_lathe_post);
                if is_engage { eng.to_string() } else { ret.to_string() }
            } else if is_engage {
                eff_lathe_post.tailstock_engage_code.clone()
            } else {
                eff_lathe_post.tailstock_retract_code.clone()
            };

            let seg_idx = segments.len();
            tailstock_events.push(TailstockSimEvent {
                segment_index: seg_idx,
                action: act_norm.to_string(),
                center_z_mm: event_center_z,
                retracted_z_mm: retracted_z,
                mode: mode_str.to_string(),
                controller_code: controller_code.clone(),
                step_index: mv.step_index,
                step_title: mv.step_title.clone(),
                source_line: mv.source_line,
            });

            let (pause_reason, checkpoint) = if is_manual {
                if is_engage {
                    (
                        Some("OPERATOR: ADVANCE TAILSTOCK TO CENTER HOLE, CHECK PRESSURE, CYCLE START".into()),
                        Some(SimCheckpoint {
                            kind: "tailstock_engage".into(),
                            title: "Manual Tailstock Engage (M00)".into(),
                            work_offset: None,
                            action: Some("engage".into()),
                            checklist: vec![
                                format!("Confirm spindle is stopped (M05) and turret is at safe index."),
                                format!("Advance tailstock live center into center-drilled hole (Z={event_center_z:.2}mm)."),
                                "Verify tailstock thrust pressure and lock quill securely.".into(),
                                "Press Cycle Start to resume machining between centers.".into(),
                            ],
                            confirm_label: "Tailstock Locked — Resume".into(),
                        }),
                    )
                } else {
                    (
                        Some("OPERATOR: RETRACT TAILSTOCK CLEAR OF WORKPIECE, CYCLE START".into()),
                        Some(SimCheckpoint {
                            kind: "tailstock_retract".into(),
                            title: "Manual Tailstock Retract (M00)".into(),
                            work_offset: None,
                            action: Some("retract".into()),
                            checklist: vec![
                                "Confirm spindle is stopped (M05) and turret is at safe index.".into(),
                                "Unlock quill and retract tailstock live center clear of the bar.".into(),
                                "Press Cycle Start to continue.".into(),
                            ],
                            confirm_label: "Tailstock Clear — Resume".into(),
                        }),
                    )
                }
            } else {
                (None, None)
            };

            let (feed_mm_min, spindle_rpm, work_offset, active_g_code, retract_mode) =
                modals.take_for_segment(mv, seg_idx, false);
            segments.push(SimSegment {
                index: seg_idx,
                kind: if is_engage { "tailstock_engage" } else { "tailstock_retract" }.into(),
                setup_index: sm.index,
                step_index: mv.step_index,
                step_title: mv.step_title.clone(),
                op_kind: mv.op_kind.clone(),
                tool_name: cur_tool.clone(),
                source_line: mv.source_line,
                gcode_line: mv.gcode_line,
                from: [r2(cur_dia / 2.0), 0.0, r2(cur_z)],
                to: [r2(cur_dia / 2.0), 0.0, r2(cur_z)],
                from_dia: Some(r2(cur_dia)),
                to_dia: Some(r2(cur_dia)),
                collision: false,
                pause_reason,
                released_clamps: Vec::new(),
                checkpoint,
                tool_axis: None,
                from_tool_axis: None,
                rotary_deg: None,
                work_plane: None,
                tailstock_state: Some(if is_engage { "engaged" } else { "retracted" }.into()),
                tailstock_z: Some(if is_engage { event_center_z } else { retracted_z }),
                mode: Some(mode_str.into()),
                controller_code: Some(controller_code),
                is_checkpoint: Some(is_manual),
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

        if matches!(mv.kind.as_str(), "pause" | "operator_stop" | "optional_stop") {
            let reason = mv.meta["reason"]
                .as_str()
                .unwrap_or(if mv.kind == "optional_stop" {
                    "OPERATOR CHECK"
                } else {
                    "OPERATOR ACTION"
                })
                .to_string();
            let seg_idx = segments.len();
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
                from: [r2(cur_dia / 2.0), 0.0, r2(cur_z)],
                to: [r2(cur_dia / 2.0), 0.0, r2(cur_z)],
                from_dia: Some(r2(cur_dia)),
                to_dia: Some(r2(cur_dia)),
                collision: false,
                pause_reason: Some(reason),
                released_clamps: Vec::new(),
                checkpoint: None,
                tool_axis: None,
                from_tool_axis: None,
                rotary_deg: None,
                work_plane: None,
                tailstock_state: None,
                tailstock_z: None,
                mode: None,
                controller_code: Some(if mv.kind == "optional_stop" { "M01".into() } else { "M00".into() }),
                is_checkpoint: Some(true),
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
        if matches!(mv.kind.as_str(), "probe_datum_z" | "check_tool") {
            let next_d = mv.dia.unwrap_or(cur_dia);
            let next_z_p = mv.z.unwrap_or(cur_z);
            let seg_idx = segments.len();
            let (feed_mm_min, spindle_rpm, work_offset, active_g_code, retract_mode) =
                modals.take_for_segment(mv, seg_idx, false);
            segments.push(SimSegment {
                index: seg_idx,
                kind: "probe".into(),
                setup_index: sm.index,
                step_index: mv.step_index,
                step_title: mv.step_title.clone(),
                op_kind: mv.op_kind.clone(),
                tool_name: mv.tool_name.clone().or_else(|| cur_tool.clone()),
                source_line: mv.source_line,
                gcode_line: mv.gcode_line,
                from: [r2(cur_dia / 2.0), 0.0, r2(cur_z)],
                to: [r2(next_d / 2.0), 0.0, r2(next_z_p)],
                from_dia: Some(r2(cur_dia)),
                to_dia: Some(r2(next_d)),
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
                arc_center: None,
                arc_sweep_rad: None,
                feed_mm_min,
                spindle_rpm,
                work_offset,
                active_g_code,
                retract_mode,
            });
            cur_dia = next_d;
            cur_z = next_z_p;
            continue;
        }

        let tname = cur_tool.as_deref();
        let tool_fields = tname.and_then(|n| prog.tools.get(n));
        let tool_type = tool_fields
            .and_then(|tf| tf.get("type"))
            .and_then(EvalVal::as_str)
            .unwrap_or("");
        let is_id_groove = mv.op_kind == "groove" && tool_type == "id_groove";
        let tool_width = tool_fields
            .and_then(|tf| q_val(tf.get("width"), &[Dimension::Length]))
            .unwrap_or(3.0);
        let tool_dia = tool_fields
            .and_then(|tf| q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter]))
            .unwrap_or(10.0);
        let tool_type = tool_fields
            .and_then(|tf| tf.get("type"))
            .and_then(EvalVal::as_str)
            .unwrap_or("");
        let tool_angle = tool_fields
            .and_then(|tf| q_val(tf.get("angle"), &[Dimension::Angle]));
        let tool_body_dia = tool_fields
            .and_then(|tf| q_val(tf.get("body_dia"), &[Dimension::Length, Dimension::Diameter]));
        let tool_pilot_len = tool_fields
            .and_then(|tf| q_val(tf.get("pilot_len"), &[Dimension::Length]));
        let tool_min_bore = tool_fields
            .and_then(|tf| q_val(tf.get("min_bore"), &[Dimension::Length, Dimension::Diameter]));
        let tool_max_reach = tool_fields
            .and_then(|tf| q_val(tf.get("max_reach"), &[Dimension::Length]));
        let tool_max_depth = tool_fields
            .and_then(|tf| q_val(tf.get("max_depth"), &[Dimension::Length]));
        let tool_od_nose_r = tool_fields
            .and_then(|tf| {
                let nr = q_val(tf.get("nose_rad"), &[Dimension::Length]).unwrap_or(0.0).max(0.0);
                if nr <= 1e-6 {
                    return None;
                }
                let left_hand = tf.get("hand").and_then(EvalVal::as_str) == Some("left");
                let ref_pt = tf.get("reference_point").and_then(EvalVal::as_str).unwrap_or("");
                let tip_dir = tf
                    .get("tip_direction")
                    .and_then(EvalVal::as_qty)
                    .map(|q| q.value.round() as i64)
                    .unwrap_or(if left_hand { 4 } else { 3 });
                if ref_pt != "nose_centre" && tip_dir == 3 {
                    Some(nr)
                } else {
                    None
                }
            })
            .unwrap_or(0.0);

        let next_dia = mv.dia.unwrap_or(cur_dia);
        let next_z = mv.z.unwrap_or(cur_z);

        let seg_kind = match mv.kind.as_str() {
            "rapid" => "rapid",
            "linear" => "cut",
            "arc_cw" => "arc_cw",
            "arc_ccw" => "arc_ccw",
            "cycle_drill" | "cycle_peck" | "cycle_tap" => "drill",
            "cycle_thread" => "thread",
            _ => continue,
        };

        let seg_idx = segments.len();
        let mut seg_hit = false;

        let mut push_collision = |code: &str, kind: &str, msg: String, dia_hit: f64, z_hit: f64| {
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
                    x: r2(dia_hit / 2.0),
                    y: 0.0,
                    z: r2(z_hit),
                    dia: Some(r2(dia_hit)),
                });
            }
        };

        let mut push_warning = |code: &str, kind: &str, msg: String, dia_hit: f64, z_hit: f64| {
            let key = (mv.step_index, mv.source_line, code.to_string());
            if seen_warnings.insert(key) {
                warnings.push(SimCollision {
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
                    x: r2(dia_hit / 2.0),
                    y: 0.0,
                    z: r2(z_hit),
                    dia: Some(r2(dia_hit)),
                });
            }
        };

        let is_non_cutting_ref = matches!(
            mv.op_kind.as_str(),
            "bar_stop" | "locate_datum" | "check_tool"
        ) || mv.meta["bar_stop"].as_bool() == Some(true)
            || mv.meta["locate_datum"].as_bool() == Some(true)
            || matches!(tool_type, "bar_stop" | "touch_probe");

        // 1. Check workholding collisions (CNC-SIM02) along move
        let blade_z_shift = if matches!(mv.op_kind.as_str(), "part_off" | "groove") {
            mv.meta["blade_z_shift_mm"].as_f64().unwrap_or_else(|| {
                tool_fields
                    .map(|tf| crate::validator::resolve_ref_edge(tf).blade_z_shift_mm(tool_width))
                    .unwrap_or(0.0)
            })
        } else {
            0.0
        };
        let phys_blade_front_z = next_z - blade_z_shift;
        let phys_blade_back_z = phys_blade_front_z - tool_width;
        let end_z_for_jaw = if matches!(mv.op_kind.as_str(), "part_off" | "groove") {
            phys_blade_back_z
        } else if mv.kind == "cycle_thread" {
            let pitch = mv.meta["pitch_mm"].as_f64().unwrap_or(1.5);
            let side = mv.meta["side"].as_str().unwrap_or("od");
            let tip_off = mv.meta["tip_offset_mm"]
                .as_f64()
                .unwrap_or_else(|| if side == "id" { (2.0 * pitch).max(2.0) } else { (1.5 * pitch).max(1.5) });
            let z_start_m = mv.meta["z_start_mm"].as_f64().unwrap_or(next_z);
            z_start_m.min(next_z) - tip_off
        } else {
            next_z
        };
        if !is_non_cutting_ref {
            if let Some(jfz) = eff_jaw_face_z_opt {
                if end_z_for_jaw <= jfz + jaw_margin - 0.05 && next_dia / 2.0 <= stock_dia / 2.0 + 30.0 {
                    push_collision(
                        "CNC-SIM02",
                        "workholding_collision",
                        format!(
                            "Lathe tool '{}' reaches Z={:.2}mm (eff {:.2}mm), colliding with chuck jaws at Z={:.2}mm (+{:.1}mm margin).",
                            cur_tool.as_deref().unwrap_or("tool"),
                            next_z,
                            end_z_for_jaw,
                            jfz,
                            jaw_margin
                        ),
                        next_dia,
                        next_z,
                    );
                }
            }
        }
        if tailstock_active {
            if let Some(tz) = tailstock_center_z {
                if next_z >= tz - 0.05 && next_dia < 40.0 {
                    push_collision(
                        "CNC-SIM02",
                        "workholding_collision",
                        format!(
                            "Lathe tool '{}' at Ø{:.2}mm, Z={:.2}mm collides with active tailstock at Z={:.2}mm.",
                            cur_tool.as_deref().unwrap_or("tool"),
                            next_dia,
                            next_z,
                            tz
                        ),
                        next_dia,
                        next_z,
                    );
                }
            } else if matches!(mv.op_kind.as_str(), "center_drill" | "drill" | "ream" | "tap") {
                push_collision(
                    "CNC-SIM02",
                    "workholding_collision",
                    format!("Centerline '{}' collides with active tailstock live center.", mv.op_kind),
                    next_dia,
                    next_z,
                );
            }
        }

        // 2. Rapid collision into uncut stock (CNC-SIM01)
        if mv.kind == "rapid" && !is_non_cutting_ref {
            let dr = (next_dia - cur_dia) / 2.0;
            let dz = next_z - cur_z;
            let dist = (dr * dr + dz * dz).sqrt();
            let steps = ((dist / (bin_size.max(0.2))).ceil() as usize).clamp(2, 400);
            for s in 1..=steps {
                let t = (s as f64) / (steps as f64);
                let d = cur_dia + (next_dia - cur_dia) * t;
                let r = d / 2.0;
                let z = cur_z + dz * t;
                if let Some(bi) = z_to_bin(z) {
                    let cur_od = od_r[bi];
                    let cur_id = id_r[bi];
                    if cur_od > 0.05 {
                        let inside_od = r < cur_od - 0.35;
                        let outside_id = if cur_id > 0.05 { r > cur_id + 0.35 } else { r >= -0.05 };
                        if inside_od && outside_id {
                            push_collision(
                                "CNC-SIM01",
                                "rapid_into_stock",
                                format!(
                                    "Rapid G00 move collides with uncut bar stock at Ø{:.2}mm, Z={:.2}mm (stock OD Ø{:.2}mm, ID Ø{:.2}mm).",
                                    d,
                                    z,
                                    cur_od * 2.0,
                                    cur_id * 2.0
                                ),
                                d,
                                z,
                            );
                            break;
                        }
                    }
                }
            }
        }

        // 3. Cutting moves: check CNC-SIM03 & remove material
        if !is_non_cutting_ref {
        match mv.kind.as_str() {
            "linear" | "arc_cw" | "arc_ccw" => {
                let r0 = (cur_dia / 2.0).max(0.0);
                let r1 = (next_dia / 2.0).max(0.0);

                if matches!(mv.op_kind.as_str(), "bore_rough" | "bore_finish") || is_id_groove {
                    if let Some(mb) = tool_min_bore {
                        if let Some(bi) = z_to_bin(next_z.min(cur_z)) {
                            if od_r[bi] > 0.05 && id_r[bi] * 2.0 < mb - 0.1 {
                                push_collision(
                                    "CNC-SIM03",
                                    "shank_or_clearance_collision",
                                    format!(
                                        "Boring bar '{}' (min_bore Ø{:.2}mm) collides inside Ø{:.2}mm bore at Z={:.2}mm.",
                                        cur_tool.as_deref().unwrap_or("bore_bar"),
                                        mb,
                                        id_r[bi] * 2.0,
                                        next_z
                                    ),
                                    next_dia,
                                    next_z,
                                );
                            }
                        }
                    }
                    if let Some(mr) = tool_max_reach {
                        let depth = next_z.min(cur_z).abs();
                        if depth > mr + 0.1 {
                            push_collision(
                                "CNC-SIM03",
                                "shank_or_clearance_collision",
                                format!(
                                    "Boring bar '{}' depth ({:.2}mm) exceeds max_reach ({:.2}mm).",
                                    cur_tool.as_deref().unwrap_or("bore_bar"),
                                    depth,
                                    mr
                                ),
                                next_dia,
                                next_z,
                            );
                        }
                    }
                }
                if mv.op_kind == "turn_finish" && (next_z - cur_z).abs() > 0.5 {
                    let mid_z = 0.5 * (cur_z + next_z);
                    if let Some(bi) = z_to_bin(mid_z) {
                        let radial_eng = od_r[bi] - r1;
                        if radial_eng > 6.0 {
                            push_collision(
                                "CNC-SIM03",
                                "shank_or_clearance_collision",
                                format!(
                                    "Finish pass '{}' buried {:.2}mm radially into uncut stock at Ø{:.2}mm, Z={:.2}mm (missing roughing).",
                                    cur_tool.as_deref().unwrap_or("tool"),
                                    radial_eng,
                                    next_dia,
                                    mid_z
                                ),
                                next_dia,
                                mid_z,
                            );
                        }
                    }
                }
                if mv.op_kind == "groove" {
                    if let Some(md) = tool_max_depth {
                        if let Some(bi) = z_to_bin(next_z) {
                            let radial_depth = if is_id_groove {
                                (r1 - id_r[bi].max(r0)).max(0.0)
                            } else {
                                (stock_dia / 2.0).min(od_r[bi].max(r0)) - r1
                            };
                            if radial_depth > md + 0.1 {
                                push_collision(
                                    "CNC-SIM03",
                                    "shank_or_clearance_collision",
                                    format!(
                                        "Groove plunge depth ({:.2}mm) exceeds insert '{}' max_depth ({:.2}mm).",
                                        radial_depth,
                                        cur_tool.as_deref().unwrap_or("groove"),
                                        md
                                    ),
                                    next_dia,
                                    next_z,
                                );
                            }
                        }
                    }
                }

                // Inline CNC-SIM04: illegal radial or steep back-flank plunge by a non-plunging
                // turning insert (od_turn / id_bore / od_rough / od_finish / id_rough / id_finish).
                if mv.kind == "linear" {
                    let planned_doc_opt = planned_radial_doc_by_line
                        .get(&mv.source_line)
                        .copied()
                        .or_else(|| {
                            cur_tool
                                .as_deref()
                                .and_then(|t| planned_radial_doc_by_tool.get(t))
                                .copied()
                        });
                    if let Some((msg, hit_dia, hit_z)) = evaluate_lathe_sim04_illegal_plunge(
                        cur_tool.as_deref().unwrap_or("tool"),
                        tool_type,
                        tool_fields,
                        &mv.op_kind,
                        planned_doc_opt,
                        r0,
                        cur_z,
                        r1,
                        next_z,
                        back_front_z,
                        bin_size,
                        lathe_headstock,
                        lathe_turret,
                        lathe_default_mounting,
                        &od_r,
                        &id_r,
                        &z_to_bin,
                    ) {
                        push_collision(
                            "CNC-SIM04",
                            "illegal_axial_plunge",
                            msg,
                            hit_dia,
                            hit_z,
                        );
                    }
                }

                if let Some(&planned_doc) = planned_radial_doc_by_line.get(&mv.source_line) {
                    let is_bore = mv.op_kind == "bore_rough";
                    let mut max_eng = 0.0_f64;
                    let mut max_dia = cur_dia;
                    let mut max_z = cur_z;
                    let samples = 8usize;
                    for i in 0..=samples {
                        let t = i as f64 / samples as f64;
                        let dia_t = cur_dia + (next_dia - cur_dia) * t;
                        let z_t = cur_z + (next_z - cur_z) * t;
                        let r_t = (dia_t * 0.5).max(0.0);
                        let Some(bi) = z_to_bin(z_t) else { continue };
                        let eng = if is_bore {
                            if id_r[bi] <= 0.05 {
                                continue;
                            }
                            (r_t - id_r[bi]).max(0.0)
                        } else {
                            if od_r[bi] <= 0.05 {
                                continue;
                            }
                            (od_r[bi] - r_t).max(0.0)
                        };
                        if eng > max_eng {
                            max_eng = eng;
                            max_dia = dia_t;
                            max_z = z_t;
                        }
                    }
                    if max_eng > planned_doc * 1.6 + 0.15 {
                        push_warning(
                            "CNC-SIM05",
                            "unplanned_engagement_spike",
                            format!(
                                "Lathe '{}' removes {:.2}mm radially at Z={:.2}mm (Ø{:.2}mm) — {:.2}× the planned {:.2}mm depth of cut; check for skipped roughing passes or extra raw stock.",
                                cur_tool.as_deref().unwrap_or("tool"),
                                max_eng,
                                max_z,
                                max_dia,
                                max_eng / planned_doc,
                                planned_doc
                            ),
                            max_dia,
                            max_z,
                        );
                    }
                }

                match mv.op_kind.as_str() {
                    "face" => {
                        let z_cut_lim = next_z - bin_size * 0.55;
                        for i in 0..n_bins {
                            if z_bins[i] >= z_cut_lim {
                                od_r[i] = 0.0;
                                id_r[i] = 0.0;
                            }
                        }
                    }
                    "groove" | "part_off" => {
                        if mv.op_kind == "part_off" && pre_partoff_state.is_none() {
                            pre_partoff_state = Some((od_r.clone(), id_r.clone(), phys_blade_front_z, tool_width));
                        }
                        if mv.op_kind == "groove" && (next_z - cur_z).abs() > 1e-4 {
                            let phys_z0 = cur_z - blade_z_shift;
                            let phys_z1 = phys_blade_front_z;
                            let dz = phys_z1 - phys_z0;
                            let z_span_lo = phys_z0.min(phys_z1) - tool_width - 0.05;
                            let z_span_hi = phys_z0.max(phys_z1) + bin_size * 0.6;
                            for i in 0..n_bins {
                                let zb = z_bins[i];
                                if zb < z_span_lo || zb > z_span_hi || od_r[i] <= 0.0 {
                                    continue;
                                }
                                let t_a = (zb - bin_size * 0.6 - phys_z0) / dz;
                                let t_b = (zb + tool_width + 0.05 - phys_z0) / dz;
                                let t_lo = t_a.min(t_b).max(0.0);
                                let t_hi = t_a.max(t_b).min(1.0);
                                if t_lo <= t_hi + 1e-9 {
                                    let ra = r0 + (r1 - r0) * t_lo;
                                    let rb = r0 + (r1 - r0) * t_hi;
                                    if is_id_groove {
                                        let r_cut = ra.max(rb);
                                        id_r[i] = id_r[i].max(r_cut.min(od_r[i]));
                                        if id_r[i] >= od_r[i] {
                                            od_r[i] = 0.0;
                                            id_r[i] = 0.0;
                                        }
                                    } else {
                                        let r_cut = ra.min(rb);
                                        od_r[i] = od_r[i].min(r_cut);
                                        if od_r[i] <= id_r[i] {
                                            od_r[i] = 0.0;
                                            id_r[i] = 0.0;
                                        }
                                    }
                                }
                            }
                        } else {
                            let z_lo = phys_blade_back_z - 0.05;
                            let z_hi = phys_blade_front_z + bin_size * 0.6;
                            if is_id_groove {
                                for i in 0..n_bins {
                                    if z_bins[i] >= z_lo && z_bins[i] <= z_hi && od_r[i] > 0.0 {
                                        id_r[i] = id_r[i].max(r1.min(od_r[i]));
                                        if id_r[i] >= od_r[i] {
                                            od_r[i] = 0.0;
                                            id_r[i] = 0.0;
                                        }
                                    }
                                }
                            } else {
                                for i in 0..n_bins {
                                    if z_bins[i] >= z_lo && z_bins[i] <= z_hi && od_r[i] > 0.0 {
                                        od_r[i] = od_r[i].min(r1);
                                        if od_r[i] <= id_r[i] {
                                            od_r[i] = 0.0;
                                            id_r[i] = 0.0;
                                        }
                                    }
                                }
                            }
                        }
                    }
                    "knurl" => {
                        if let Some(kz) = mv.meta.get("knurl_zone") {
                            let zs = kz["z_start_mm"].as_f64().unwrap_or(cur_z);
                            let ze = kz["z_end_mm"].as_f64().unwrap_or(next_z);
                            knurls.push(LatheKnurlZone {
                                step_index: mv.step_index,
                                after_segment: seg_idx,
                                pattern: kz["pattern"].as_str().unwrap_or("diamond").to_string(),
                                side: kz["side"].as_str().unwrap_or("od").to_string(),
                                z_start_mm: r2(zs.max(ze)),
                                z_end_mm: r2(zs.min(ze)),
                                dia_mm: r2(kz["dia_mm"].as_f64().unwrap_or(next_dia)),
                                pitch_mm: r2(kz["pitch_mm"].as_f64().unwrap_or(0.8)),
                                depth_mm: r2(kz["depth_mm"].as_f64().unwrap_or(0.35)),
                                mode: kz["mode"].as_str().unwrap_or("form").to_string(),
                            });
                        }
                    }
                    "bore_rough" | "bore_finish" => {
                        let za = cur_z.min(next_z);
                        let zb = cur_z.max(next_z);
                        for i in 0..n_bins {
                            let z = z_bins[i];
                            if z >= za - 0.05 && z <= zb + 0.05 && od_r[i] > 0.0 {
                                let t = if (next_z - cur_z).abs() > 1e-6 {
                                    ((z - cur_z) / (next_z - cur_z)).clamp(0.0, 1.0)
                                } else {
                                    1.0
                                };
                                let r_at = r0 + (r1 - r0) * t;
                                id_r[i] = id_r[i].max(r_at.min(od_r[i]));
                            }
                        }
                    }
                    _ => {
                        let za = cur_z.min(next_z);
                        let zb = cur_z.max(next_z);
                        if (zb - za) > 1e-4 {
                            for i in 0..n_bins {
                                let z = z_bins[i];
                                if z >= za - 0.05 && z <= zb + 0.05 && od_r[i] > 0.0 {
                                    let t = ((z - cur_z) / (next_z - cur_z)).clamp(0.0, 1.0);
                                    let r_at = r0 + (r1 - r0) * t;
                                    od_r[i] = od_r[i].min(r_at);
                                }
                            }
                        }
                        // For right-hand OD (tip_direction=3) roughing plunges & -Z passes,
                        // the circular insert nose extends axially from z_tip to z_tip + 2*nose_r.
                        if mv.op_kind == "turn_rough" && tool_od_nose_r > 1e-6 && cur_z >= next_z - 1e-6 {
                            let r_tip = if (cur_z - next_z).abs() <= 1e-4 { r1 } else { r0 };
                            let z_c = zb + tool_od_nose_r;
                            let r_c = r_tip + tool_od_nose_r;
                            for i in 0..n_bins {
                                let z = z_bins[i];
                                if z >= zb - 0.05 && z <= zb + 2.0 * tool_od_nose_r + 0.05 && od_r[i] > 0.0 {
                                    let nr = tool_od_nose_r.abs();
                                    let dz = (z - z_c).clamp(-nr, nr);
                                    let r_nose = r_c - (tool_od_nose_r * tool_od_nose_r - dz * dz).max(0.0).sqrt();
                                    od_r[i] = od_r[i].min(r_nose);
                                }
                            }
                        }
                    }
                }
            }
            "cycle_drill" | "cycle_peck" | "cycle_tap" => {
                let depth = mv.meta["depth_mm"].as_f64().unwrap_or(next_z.abs());
                let z_tip = mv.meta["z_bottom_mm"].as_f64().or(mv.z).unwrap_or(-depth);
                let explicit_depth_ref = mv.meta["depth_ref"].as_str().or_else(|| {
                    tool_fields
                        .and_then(|tf| tf.get("depth_ref"))
                        .and_then(EvalVal::as_str)
                });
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
                            tool_dia,
                            z_tip,
                        );
                    }
                }
                let drill_r = tool_dia / 2.0;
                for i in 0..n_bins {
                    if z_bins[i] >= z_tip - 0.05 && od_r[i] > 0.0 {
                        let h = (z_bins[i] - z_tip).max(0.0);
                        let r_cut = if mv.kind == "cycle_tap"
                            || matches!(mv.op_kind.as_str(), "ream" | "tap")
                            || matches!(tool_type, "reamer" | "tap" | "rigid_tap" | "u_drill" | "indexable_drill")
                        {
                            drill_r
                        } else if tool_type == "center_drill"
                            || (mv.op_kind == "center_drill" && tool_type != "spot_drill")
                        {
                            let pilot_r = drill_r.max(0.25);
                            let body_r = tool_body_dia
                                .map(|d| d * 0.5)
                                .unwrap_or_else(|| (pilot_r * 2.5).max(pilot_r + 1.5))
                                .max(pilot_r);
                            let tip_h = pilot_r / 1.664_279_482;
                            let pilot_len = tool_pilot_len.unwrap_or(tool_dia).max(tip_h);
                            let cs_angle = tool_angle.unwrap_or(60.0).clamp(10.0, 179.0);
                            let cs_half_tan = (cs_angle * 0.5).to_radians().tan();
                            if h < tip_h {
                                h * 1.664_279_482
                            } else if h <= pilot_len {
                                pilot_r
                            } else {
                                (pilot_r + (h - pilot_len) * cs_half_tan).min(body_r)
                            }
                        } else if tool_type == "spot_drill" || mv.op_kind == "spot_drill" {
                            let spot_angle = tool_angle.unwrap_or(90.0).clamp(10.0, 179.0);
                            (h * (spot_angle * 0.5).to_radians().tan()).min(drill_r)
                        } else if explicit_depth_ref.is_some() {
                            // Explicit depth_ref (full_dia or tip): model the conical twist-drill point cleanly.
                            let twist_angle = tool_angle.unwrap_or(118.0).clamp(10.0, 179.0);
                            (h * (twist_angle * 0.5).to_radians().tan()).min(drill_r)
                        } else {
                            // Legacy twist drills without explicit depth_ref: full-diameter depth down to -depth
                            drill_r
                        };
                        id_r[i] = id_r[i].max(r_cut.min(od_r[i]));
                    }
                }
            }
            "cycle_thread" => {
                let raw_z_s = mv.meta["raw_z_start_mm"]
                    .as_f64()
                    .or_else(|| mv.meta["z_start_mm"].as_f64())
                    .unwrap_or(cur_z);
                let lead_z = mv.meta["z_start_mm"].as_f64().unwrap_or(raw_z_s);
                let z_e = mv.meta["z_end_mm"].as_f64().unwrap_or(next_z);
                let major = mv.meta["major_dia_mm"].as_f64().unwrap_or(cur_dia);
                let pitch = mv.meta["pitch_mm"].as_f64().unwrap_or(1.5);
                let side = mv.meta["side"].as_str().unwrap_or("od");
                let tdepth = mv.meta["thread_depth_mm"]
                    .as_f64()
                    .unwrap_or(if side == "id" { 0.5413 * pitch } else { 0.6134 * pitch });
                let minor = mv.meta["minor_dia_mm"]
                    .as_f64()
                    .unwrap_or(major - 2.0 * tdepth);
                let chamfer_tenths = mv.meta["chamfer"].as_i64().unwrap_or(10);
                let tip_offset = mv.meta["tip_offset_mm"]
                    .as_f64()
                    .unwrap_or_else(|| if side == "id" { (2.0 * pitch).max(2.0) } else { (1.5 * pitch).max(1.5) });
                let spec_str = mv.meta["spec"].as_str().unwrap_or("M20x1.5").to_string();
                let class_str = mv.meta["class"]
                    .as_str()
                    .unwrap_or(if side == "id" { "6H" } else { "6g" })
                    .to_string();
                let form_str = mv.meta["form"].as_str().map(str::to_string);
                let hand_str = mv.meta["hand"].as_str().map(str::to_string);
                let taper_mm = mv.meta["taper_mm"].as_f64().filter(|v| v.abs() > 1e-6);
                let flank_angle_deg = mv.meta["flank_angle_deg"].as_f64();
                let major_r = major / 2.0;
                let minor_r = minor / 2.0;
                let cut_toward_chuck = z_e <= raw_z_s;

                // Check tailstock clearance at actual synchronized lead-in Z
                let frontmost_z = lead_z.max(z_e);
                if tailstock_active {
                    if let Some(tz) = tailstock_center_z {
                        if frontmost_z >= tz - 0.05 {
                            push_collision(
                                "CNC-SIM02",
                                "workholding_collision",
                                format!(
                                    "Threading lead-in Z={:.2}mm (with run-in before Z={:.2}mm) collides with active tailstock at Z={:.2}mm.",
                                    frontmost_z, raw_z_s, tz
                                ),
                                major,
                                frontmost_z,
                            );
                        }
                    }
                }

                // Compute actual turned blank OD along the threaded span so G92 single-pass replay
                // never mistakes the thread blank itself for a larger shoulder.
                let span_za = raw_z_s.min(z_e);
                let span_zb = raw_z_s.max(z_e);
                let mut blank_od_r = major_r;
                for i in 0..n_bins {
                    if z_bins[i] >= span_za && z_bins[i] <= span_zb && od_r[i] > 0.05 {
                        if od_r[i] > blank_od_r && od_r[i] <= major_r + 1.5 * pitch {
                            blank_od_r = od_r[i];
                        }
                    }
                }
                let shoulder_ref_r = major_r.max(blank_od_r);

                // Check leading tip allowance ahead of the chuck-side thread end (`[z_end - tip_offset .. z_end]`)
                // when cutting toward the chuck (`z_e <= raw_z_s`).
                if tip_offset > 0.05 && cut_toward_chuck {
                    let tip_z_lo = z_e - tip_offset + 0.05;
                    let tip_z_hi = z_e - bin_size.max(0.25);
                    if tip_z_lo <= tip_z_hi {
                        for i in 0..n_bins {
                            let zb = z_bins[i];
                            if zb < tip_z_lo || zb > tip_z_hi {
                                continue;
                            }
                            if side == "od" {
                                if od_r[i] > shoulder_ref_r + 0.25 {
                                    push_collision(
                                        "CNC-SIM02",
                                        "thread_tip_clearance",
                                        format!(
                                            "Threading insert '{}' leading tip allowance ({:.2}mm ahead of Z={:.2}mm) collides with larger OD shoulder (Ø{:.2}mm) at Z={:.2}mm.",
                                            cur_tool.as_deref().unwrap_or("thread"),
                                            tip_offset,
                                            z_e,
                                            od_r[i] * 2.0,
                                            zb
                                        ),
                                        od_r[i] * 2.0,
                                        zb,
                                    );
                                    break;
                                }
                                if chamfer_tenths == 0 && od_r[i] > minor_r + 0.35 {
                                    push_collision(
                                        "CNC-SIM02",
                                        "thread_relief_insufficient",
                                        format!(
                                            "Threading insert '{}' leading tip allowance ({:.2}mm ahead of Z={:.2}mm, chamfer=0) requires relief below Ø{:.2}mm, but stock is Ø{:.2}mm at Z={:.2}mm.",
                                            cur_tool.as_deref().unwrap_or("thread"),
                                            tip_offset,
                                            z_e,
                                            minor,
                                            od_r[i] * 2.0,
                                            zb
                                        ),
                                        od_r[i] * 2.0,
                                        zb,
                                    );
                                    break;
                                }
                            } else if od_r[i] > 0.05 && id_r[i] < minor_r - 0.25 {
                                push_collision(
                                    "CNC-SIM02",
                                    "thread_blind_bore_collision",
                                    format!(
                                        "Internal threading bar '{}' leading tip allowance ({:.2}mm ahead of Z={:.2}mm) collides with blind bore bottom/step (ID Ø{:.2}mm) at Z={:.2}mm.",
                                        cur_tool.as_deref().unwrap_or("thread"),
                                        tip_offset,
                                        z_e,
                                        id_r[i] * 2.0,
                                        zb
                                    ),
                                    id_r[i] * 2.0,
                                    zb,
                                );
                                break;
                            }
                        }
                    }
                }

                // Preserve true crest radius in od_r / id_r so visualizer carves exact ISO 60° teeth
                let has_nominal_spec = mv.meta.get("spec").and_then(|v| v.as_str()).is_some();
                let za = raw_z_s.min(z_e);
                let zb = raw_z_s.max(z_e);
                let mut mat_min_z = f64::INFINITY;
                let mut mat_max_z = f64::NEG_INFINITY;
                for i in 0..n_bins {
                    if z_bins[i] >= za - 0.05 && z_bins[i] <= zb + 0.05 && od_r[i] > 0.05 {
                        if side == "id" {
                            if id_r[i] > 0.05 {
                                if has_nominal_spec {
                                    id_r[i] = id_r[i].max(minor_r.min(od_r[i]));
                                }
                                mat_min_z = mat_min_z.min(z_bins[i]);
                                mat_max_z = mat_max_z.max(z_bins[i]);
                            }
                        } else if od_r[i] >= minor_r + 0.05 {
                            if has_nominal_spec {
                                od_r[i] = od_r[i].min(major_r);
                            }
                            mat_min_z = mat_min_z.min(z_bins[i]);
                            mat_max_z = mat_max_z.max(z_bins[i]);
                        }
                    }
                }
                let eff_z_end = if mat_min_z.is_finite() { mat_min_z } else { za };
                let eff_z_start = if mat_max_z.is_finite() { mat_max_z } else { zb };
                threads.push(LatheThreadZone {
                    step_index: mv.step_index,
                    after_segment: seg_idx,
                    spec: spec_str,
                    class: class_str,
                    side: side.to_string(),
                    z_start_mm: r2(eff_z_start),
                    z_end_mm: r2(eff_z_end),
                    major_dia_mm: r2(major),
                    minor_dia_mm: r2(minor),
                    pitch_mm: r2(pitch),
                    thread_depth_mm: r2(tdepth),
                    chamfer_tenths,
                    tip_offset_mm: r2(tip_offset),
                    form: form_str,
                    hand: hand_str,
                    taper_mm: taper_mm.map(r2),
                    flank_angle_deg: flank_angle_deg.map(r2),
                });
            }
            _ => {}
        }
        }

        let lathe_arc = compute_lathe_arc_geom(mv, cur_dia / 2.0, cur_z, next_dia / 2.0, next_z);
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
            from: [r2(cur_dia / 2.0), 0.0, r2(cur_z)],
            to: [r2(next_dia / 2.0), 0.0, r2(next_z)],
            from_dia: Some(r2(cur_dia)),
            to_dia: Some(r2(next_dia)),
            collision: seg_hit,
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
            arc_center: lathe_arc.map(|(c, _)| c),
            arc_sweep_rad: lathe_arc.map(|(_, s)| s),
            feed_mm_min,
            spindle_rpm,
            work_offset,
            active_g_code,
            retract_mode: None,
        });

        if mv.kind == "cycle_thread" {
            cur_z = mv.meta["z_start_mm"].as_f64().unwrap_or(cur_z);
        } else if matches!(mv.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap") {
            cur_dia = next_dia;
            cur_z = mv.meta["retract_z_mm"].as_f64().unwrap_or(cur_z);
        } else {
            cur_dia = next_dia;
            cur_z = next_z;
        }
    }

    if let Some((prev_idx, prev_title)) = last_step {
        if !segments.is_empty() {
            step_snapshots.push(LatheStepSnapshot {
                step_index: prev_idx,
                step_title: prev_title,
                after_segment: segments.len().saturating_sub(1),
                od_r: od_r.iter().map(|&v| r2(v)).collect(),
                id_r: id_r.iter().map(|&v| r2(v)).collect(),
            });
        }
    }

    // Lathe chuck-jaw grip-contact safety audit (`CNC-SIM06`):
    // Evaluates actual radial solid contact inside `[jaw_face_z - grip_len, jaw_face_z]`
    // at setup start and after turning/part-off cuts when chuck jaws are explicitly modeled.
    if !is_between_centers && grip_len > 0.0 {
        if let Some(jfz) = jaw_face_z.or(if wp_mode == crate::validator::LatheWorkpieceMode::Parted
            && eff_prev_lathe.is_some()
        {
            eff_jaw_face_z_opt
        } else {
            None
        }) {
            let z_grip_hi = jfz;
            let z_grip_lo = jfz - grip_len;
            let measure_grip = |profile: &[f64], ref_od_r: Option<f64>| -> (f64, f64) {
                let mut solid_len = 0.0f64;
                let mut max_r = 0.0f64;
                for (i, &r_val) in profile.iter().enumerate() {
                    let b_lo = z_bins[i] - 0.5 * bin_size;
                    let b_hi = z_bins[i] + 0.5 * bin_size;
                    let overlap = (b_hi.min(z_grip_hi) - b_lo.max(z_grip_lo)).max(0.0);
                    if overlap <= 1e-6 {
                        continue;
                    }
                    let has_contact = match ref_od_r {
                        Some(rr) => r_val > 0.1 && r_val >= rr - 0.5,
                        None => r_val > 0.1,
                    };
                    if has_contact {
                        solid_len += overlap;
                        max_r = max_r.max(r_val);
                    }
                }
                (solid_len, max_r)
            };

            let (init_solid_len, init_max_r) = measure_grip(&initial_od_r, None);
            let check_od_ref = (init_max_r > 0.1).then_some(init_max_r);
            let (init_contact_len, _) = measure_grip(&initial_od_r, check_od_ref);
            let (final_contact_len, _) = measure_grip(&od_r, check_od_ref);
            let active_declared = declared_grip_len.unwrap_or(grip_len).max(grip_len);
            let eff_len_init = init_contact_len.min(init_solid_len);
            let init_pct = if grip_len > 1e-6 {
                (eff_len_init / grip_len * 100.0).clamp(0.0, 100.0)
            } else {
                0.0
            };
            let final_pct = if grip_len > 1e-6 {
                (final_contact_len / grip_len * 100.0).clamp(0.0, 100.0)
            } else {
                0.0
            };
            let setup_line = exp_setup.span.line.max(1);

            if init_solid_len <= 0.1 {
                all_collisions.push(SimCollision {
                    code: "CNC-SIM06".into(),
                    kind: "zero_chuck_grip".into(),
                    setup_index: sm.index,
                    setup_title: sm.title.clone(),
                    step_index: 0,
                    step_title: "Setup workholding".into(),
                    tool_name: None,
                    source_line: setup_line,
                    move_index: 0,
                    x: 0.0,
                    y: 0.0,
                    z: r2(jfz),
                    dia: None,
                    message: format!(
                        "Chuck jaws clamp air (~0.0mm / {grip_len:.1}mm, 0% contact) across Z[{z_grip_lo:.1}, {z_grip_hi:.1}]mm: no solid stock or carried-over part stub lies inside the chuck grip zone."
                    ),
                });
            } else if init_contact_len >= 5.0 && final_contact_len <= 0.1 {
                all_collisions.push(SimCollision {
                    code: "CNC-SIM06".into(),
                    kind: "zero_chuck_grip".into(),
                    setup_index: sm.index,
                    setup_title: sm.title.clone(),
                    step_index: 0,
                    step_title: "Setup workholding".into(),
                    tool_name: None,
                    source_line: setup_line,
                    move_index: segments.len().saturating_sub(1),
                    x: 0.0,
                    y: 0.0,
                    z: r2(jfz),
                    dia: Some(r2(init_max_r * 2.0)),
                    message: format!(
                        "Turning or part-off eroded the entire active chuck grip (~0.0mm / {grip_len:.1}mm, 0% contact) across Z[{z_grip_lo:.1}, {z_grip_hi:.1}]mm."
                    ),
                });
            } else if eff_len_init < 5.0
                || (active_declared >= 5.0 && eff_len_init < 0.40 * active_declared)
            {
                warnings.push(SimCollision {
                    code: "CNC-SIM06".into(),
                    kind: "insufficient_chuck_grip".into(),
                    setup_index: sm.index,
                    setup_title: sm.title.clone(),
                    step_index: 0,
                    step_title: "Setup workholding".into(),
                    tool_name: None,
                    source_line: setup_line,
                    move_index: 0,
                    x: 0.0,
                    y: 0.0,
                    z: r2(jfz),
                    dia: (init_max_r > 0.1).then_some(r2(init_max_r * 2.0)),
                    message: format!(
                        "Low chuck jaw grip (~{eff_len_init:.1}mm / {grip_len:.1}mm, {init_pct:.0}% contact) across Z[{z_grip_lo:.1}, {z_grip_hi:.1}]mm."
                    ),
                });
            } else if final_contact_len < 5.0
                || (active_declared >= 5.0 && final_contact_len < 0.40 * active_declared)
            {
                warnings.push(SimCollision {
                    code: "CNC-SIM06".into(),
                    kind: "insufficient_chuck_grip".into(),
                    setup_index: sm.index,
                    setup_title: sm.title.clone(),
                    step_index: 0,
                    step_title: "Setup workholding".into(),
                    tool_name: None,
                    source_line: setup_line,
                    move_index: segments.len().saturating_sub(1),
                    x: 0.0,
                    y: 0.0,
                    z: r2(jfz),
                    dia: (init_max_r > 0.1).then_some(r2(init_max_r * 2.0)),
                    message: format!(
                        "Turning/part-off reduced chuck jaw contact (~{final_contact_len:.1}mm / {grip_len:.1}mm, {final_pct:.0}% contact) across Z[{z_grip_lo:.1}, {z_grip_hi:.1}]mm."
                    ),
                });
            }
        }
    }

    let resolved_jaw_face_z = eff_jaw_face_z_opt.unwrap_or(z_min + grip_len);
    let finished_state = match pre_partoff_state {
        Some((po_od, po_id, po_z, po_kerf)) => FinishedLatheSetupState {
            z_min,
            z_max,
            bin_size,
            od_r: po_od,
            id_r: po_id,
            post_od_r: od_r.clone(),
            post_id_r: id_r.clone(),
            part_off_z: Some(po_z),
            part_off_kerf: po_kerf,
            jaw_face_z: resolved_jaw_face_z,
            carried_part_len: Some((-po_z).max(0.5)),
        },
        None => FinishedLatheSetupState {
            z_min,
            z_max,
            bin_size,
            od_r: od_r.clone(),
            id_r: id_r.clone(),
            post_od_r: od_r.clone(),
            post_id_r: id_r.clone(),
            part_off_z: None,
            part_off_kerf: 0.0,
            jaw_face_z: resolved_jaw_face_z,
            carried_part_len: carried_len_opt,
        },
    };

    let workpiece_source = if sm.index <= 1 {
        None
    } else {
        Some(wp_mode.as_str().to_string())
    };

    let referencing = Some(build_lathe_referencing_plan(
        exp_setup,
        sm,
        &segments,
        z_zero_mode,
        stock_dia,
        z_min,
        z_max,
        eff_jaw_face_z_opt,
        eff_stick_out,
        setup_face_alw,
    ));

    (
        SetupSimulation {
            setup_index: sm.index,
            title: sm.title.clone(),
            orientation: sm.orientation.clone(),
            gcode_program_key: None,
            tools: tools.clone(),
            segments,
            profiles: extract_setup_profiles(prog, exp_setup),
            lathe: Some(LatheSimData {
                resolution: res.as_str().into(),
                stock_form: if stock_spec.is_hex_bar {
                    Some("hex_bar".to_string())
                } else if stock_spec.is_round_blank {
                    Some("round_blank".to_string())
                } else if stock_spec.is_tube {
                    Some("tube".to_string())
                } else {
                    None
                },
                stock_across_flats_mm: if stock_spec.is_hex_bar {
                    Some(r2(stock_spec.across_flats_mm))
                } else {
                    None
                },
                workpiece_source,
                z_zero_mode: if is_back_datum {
                    Some(z_zero_mode.as_str().to_string())
                } else {
                    None
                },
                stock_dia_mm: r2(stock_dia),
                pre_bore_mm: r2(pre_bore),
                z_min_mm: r2(z_min),
                z_max_mm: r2(z_max),
                jaw_face_z_mm: eff_jaw_face_z_opt.map(r2),
                grip_len_mm: r2(grip_len),
                stick_out_mm: r2(eff_stick_out),
                tailstock_active,
                tailstock_initial_active,
                tailstock_center_z_mm: tailstock_center_z.map(r2),
                tailstock_events,
                bin_size_mm: r2(bin_size),
                z_bins,
                initial_od_r,
                initial_id_r,
                final_od_r: od_r.iter().map(|&v| r2(v)).collect(),
                final_id_r: id_r.iter().map(|&v| r2(v)).collect(),
                step_snapshots,
                threads,
                knurls,
                warnings,
            }),
            mill: None,
            mill5: None,
            referencing,
            under_supports: Vec::new(),
        },
        finished_state,
    )
}

// ============================================================================
// 3-AXIS MILLING HIGH-RESOLUTION VOXEL SIMULATION
// ============================================================================

fn canonical_face_index(axis: &str) -> usize {
    match crate::motion::normalize_axis_label(axis) {
        "+X" => 0,
        "-X" => 1,
        "+Y" => 2,
        "-Y" => 3,
        "+Z" => 4,
        _ => 5,
    }
}

#[allow(clippy::too_many_arguments)]
fn evaluate_lathe_sim04_illegal_plunge(
    tool_name: &str,
    tool_type: &str,
    tool_fields: Option<&HashMap<String, EvalVal>>,
    op_kind: &str,
    planned_doc: Option<f64>,
    r0: f64,
    z0: f64,
    r1: f64,
    z1: f64,
    front_face_z: f64,
    bin_size: f64,
    headstock: crate::turning_geom::HeadstockSide,
    turret: crate::turning_geom::TurretPosition,
    default_mounting: crate::turning_geom::ToolMounting,
    od_r: &[f64],
    id_r: &[f64],
    z_to_bin: &impl Fn(f64) -> Option<usize>,
) -> Option<(String, f64, f64)> {
    let is_od_turning = matches!(tool_type, "od_turn" | "od_rough" | "od_finish");
    let is_id_turning = matches!(tool_type, "id_bore" | "id_rough" | "id_finish");
    if !is_od_turning && !is_id_turning {
        return None;
    }
    if matches!(
        op_kind,
        "face"
            | "back_face"
            | "groove"
            | "part_off"
            | "thread"
            | "drill"
            | "center_drill"
            | "spot_drill"
            | "ream"
            | "tap"
    ) {
        return None;
    }

    let insert_code = tool_fields
        .and_then(|tf| tf.get("insert"))
        .and_then(EvalVal::as_str);
    let eff_hand = tool_fields
        .map(|tf| crate::turning_geom::resolve_effective_tool_hand(tf, turret, default_mounting))
        .unwrap_or(crate::turning_geom::TurningHand::Right);
    let approach_deg = tool_fields.and_then(|tf| q_val(tf.get("approach"), &[Dimension::Angle]));
    let fallback_nose_r = if is_id_turning { 0.4 } else { 0.8 };
    let explicit_nose_r =
        tool_fields.and_then(|tf| q_val(tf.get("nose_rad"), &[Dimension::Length]));
    let tool_env = crate::turning_geom::TurningToolEnvelope::from_tool_params(
        insert_code,
        Some(eff_hand.as_str()),
        approach_deg,
        explicit_nose_r.unwrap_or(fallback_nose_r).max(0.0),
        is_id_turning,
    )
    .or_else(|_| {
        crate::turning_geom::TurningToolEnvelope::from_tool_params(
            None,
            Some(eff_hand.as_str()),
            approach_deg,
            explicit_nose_r.unwrap_or(fallback_nose_r).max(0.0),
            is_id_turning,
        )
    })
    .ok();

    let nose_r = explicit_nose_r
        .or_else(|| tool_env.as_ref().map(|e| e.nose_rad_mm))
        .unwrap_or(fallback_nose_r)
        .max(0.0);
    let trailing_clearance_deg = tool_env
        .as_ref()
        .map(|e| e.trailing_clearance_deg.max(0.0))
        .unwrap_or(if is_id_turning { 30.0 } else { 5.0 });
    let hand = tool_env.as_ref().map(|e| e.hand).unwrap_or(eff_hand);
    let is_round_insert = tool_env.as_ref().is_some_and(|e| e.insert.is_round);

    // Normal axial cutting direction accounting for headstock side, turret position, and mounting:
    // Left headstock chuck sits at -Z; Right effective hand cuts toward chuck, Left away from chuck.
    let chuck_z = match headstock {
        crate::turning_geom::HeadstockSide::Left => -1.0,
        crate::turning_geom::HeadstockSide::Right => 1.0,
    };
    let feed_z = match hand {
        crate::turning_geom::TurningHand::Left => -chuck_z,
        crate::turning_geom::TurningHand::Right | crate::turning_geom::TurningHand::Neutral => {
            chuck_z
        }
    };

    let dz = z1 - z0;
    let dr = r1 - r0;
    // Positive when moving radially INTO stock material.
    let radial_in = if is_id_turning { dr } else { -dr };
    let plunge_thresh = nose_r + 0.5;
    // High-clearance profiling inserts (35° VNMG / 55° DNMG with >= 30° back-flank clearance)
    // can safely take a shallow radial lead-in (<= 2.5mm) without trailing-flank rub, while
    // low-clearance roughing inserts (80° CNMG/WNMG, < 30° clearance) stay capped at
    // `nose_r + 0.5mm` (or `1 × planned_doc` on compiler-generated valley roughing passes).
    let base_radial_thresh = if trailing_clearance_deg >= 30.0 {
        plunge_thresh.max(2.5)
    } else {
        plunge_thresh
    };
    let radial_plunge_thresh = match planned_doc {
        Some(doc) if matches!(op_kind, "turn_rough" | "bore_rough") => {
            base_radial_thresh.max(doc + 0.25)
        }
        _ => base_radial_thresh,
    };
    let trail_step = (bin_size * 1.5).max(0.5);

    // Helper: confined radial engagement at (r, z) requiring uncut solid stock both at `z`
    // and on the trailing (back-flank) side so legitimate front-face / step-shoulder facing
    // cuts over open air never false-trigger.
    let confined_engagement_at = |r: f64, z: f64| -> f64 {
        let Some(bi_here) = z_to_bin(z) else {
            return 0.0;
        };
        let od_here = od_r[bi_here];
        if od_here <= 0.05 {
            return 0.0;
        }
        let trail_ok_od = |z_probe: f64| -> f64 {
            z_to_bin(z_probe).map(|bi| od_r[bi]).unwrap_or(0.0)
        };
        let trail_ok_id = |z_probe: f64| -> f64 {
            z_to_bin(z_probe)
                .map(|bi| if od_r[bi] > 0.05 { id_r[bi] } else { f64::INFINITY })
                .unwrap_or(f64::INFINITY)
        };

        if is_od_turning {
            let od_trail = match hand {
                crate::turning_geom::TurningHand::Neutral => {
                    trail_ok_od(z + trail_step).min(trail_ok_od(z - trail_step))
                }
                _ => trail_ok_od(z - feed_z * trail_step),
            };
            (od_here.min(od_trail) - r).max(0.0)
        } else {
            let id_here = id_r[bi_here];
            let id_trail = match hand {
                crate::turning_geom::TurningHand::Neutral => {
                    trail_ok_id(z + trail_step).max(trail_ok_id(z - trail_step))
                }
                _ => trail_ok_id(z - feed_z * trail_step),
            };
            let confined_id = id_here.max(id_trail);
            if !confined_id.is_finite() {
                0.0
            } else {
                (r.min(od_here) - confined_id).max(0.0)
            }
        }
    };

    // 1. Strict radial plunge into solid stock (|ΔZ| <= 0.05 mm)
    if dz.abs() <= 0.05 {
        if is_round_insert || radial_in <= radial_plunge_thresh {
            return None;
        }
        let z_mid = 0.5 * (z0 + z1);
        // Never flag valid front-face passes / lead-ins at or in front of the datum face.
        if is_od_turning
            && hand != crate::turning_geom::TurningHand::Left
            && z_mid >= front_face_z - 0.15
        {
            return None;
        }
        let Some(bi_here) = z_to_bin(z_mid) else {
            return None;
        };
        let od_here = od_r[bi_here];
        if od_here <= 0.05 {
            return None;
        }
        let buried_depth = if is_od_turning {
            let od_trail = match hand {
                crate::turning_geom::TurningHand::Neutral => z_to_bin(z_mid + trail_step)
                    .map(|bi| od_r[bi])
                    .unwrap_or(0.0)
                    .min(z_to_bin(z_mid - trail_step).map(|bi| od_r[bi]).unwrap_or(0.0)),
                _ => z_to_bin(z_mid - feed_z * trail_step)
                    .map(|bi| od_r[bi])
                    .unwrap_or(0.0),
            };
            let confined_od = od_here.min(od_trail);
            (r0.min(confined_od) - r1).max(0.0)
        } else {
            let id_here = id_r[bi_here];
            let id_trail = match hand {
                crate::turning_geom::TurningHand::Neutral => {
                    let a = z_to_bin(z_mid + trail_step)
                        .map(|bi| if od_r[bi] > 0.05 { id_r[bi] } else { f64::INFINITY })
                        .unwrap_or(f64::INFINITY);
                    let b = z_to_bin(z_mid - trail_step)
                        .map(|bi| if od_r[bi] > 0.05 { id_r[bi] } else { f64::INFINITY })
                        .unwrap_or(f64::INFINITY);
                    a.max(b)
                }
                _ => z_to_bin(z_mid - feed_z * trail_step)
                    .map(|bi| if od_r[bi] > 0.05 { id_r[bi] } else { f64::INFINITY })
                    .unwrap_or(f64::INFINITY),
            };
            let confined_id = id_here.max(id_trail);
            if !confined_id.is_finite() {
                0.0
            } else {
                (r1.min(od_here) - r0.max(confined_id)).max(0.0)
            }
        };

        if buried_depth > radial_plunge_thresh {
            let side_label = if is_id_turning { "ID boring" } else { "OD turning" };
            return Some((
                format!(
                    "Illegal radial plunge: non-plunging {} insert '{}' ({}) plunges {:.2}mm radially into solid stock at Z={:.2}mm (Ø{:.2}mm -> Ø{:.2}mm, exceeds safe plunge threshold {:.2}mm).",
                    side_label,
                    tool_name,
                    tool_type,
                    buried_depth,
                    z_mid,
                    r0 * 2.0,
                    r1 * 2.0,
                    radial_plunge_thresh,
                ),
                r1 * 2.0,
                z_mid,
            ));
        }
        return None;
    }

    // 2. Steep back-flank or backward axial dive into uncut solid material (|ΔZ| > 0.05 mm)
    let axial_fwd = if hand == crate::turning_geom::TurningHand::Neutral {
        dz.abs()
    } else {
        dz * feed_z
    };

    // Sample live engagement along the segment to verify we are genuinely cutting uncut solid stock.
    let samples = 12usize;
    let mut max_confined_eng = 0.0_f64;
    let mut max_raw_eng = 0.0_f64;
    let mut hit_dia = r1 * 2.0;
    let mut hit_z = z1;
    for i in 1..=samples {
        let t = i as f64 / samples as f64;
        let r_t = r0 + dr * t;
        let z_t = z0 + dz * t;
        let c_eng = confined_engagement_at(r_t, z_t);
        if c_eng > max_confined_eng {
            max_confined_eng = c_eng;
            hit_dia = r_t * 2.0;
            hit_z = z_t;
        }
        if let Some(bi) = z_to_bin(z_t) {
            if od_r[bi] > 0.05 {
                let raw = if is_od_turning {
                    (od_r[bi] - r_t).max(0.0)
                } else {
                    (r_t.min(od_r[bi]) - id_r[bi]).max(0.0)
                };
                if raw > max_raw_eng {
                    max_raw_eng = raw;
                    if max_confined_eng <= 0.05 {
                        hit_dia = r_t * 2.0;
                        hit_z = z_t;
                    }
                }
            }
        }
    }

    // 2a. Forward move diving inward steeper than the insert's trailing clearance angle.
    if axial_fwd > 0.05 && radial_in > plunge_thresh && max_confined_eng > plunge_thresh {
        let dive_angle_deg = radial_in.atan2(axial_fwd).to_degrees();
        if dive_angle_deg > trailing_clearance_deg + 2.0 {
            let side_label = if is_id_turning { "ID boring" } else { "OD turning" };
            return Some((
                format!(
                    "Illegal back-flank plunge: non-plunging {} insert '{}' ({}) dives at {:.1}deg into solid stock at Ø{:.2}mm, Z={:.2}mm ({:.2}mm radial engagement exceeds insert trailing clearance {:.1}deg).",
                    side_label,
                    tool_name,
                    tool_type,
                    dive_angle_deg,
                    hit_dia,
                    hit_z,
                    max_confined_eng,
                    trailing_clearance_deg,
                ),
                hit_dia,
                hit_z,
            ));
        }
    }

    // 2b. Backward axial dive (opposite to insert hand's cutting direction) into uncut solid stock.
    if hand != crate::turning_geom::TurningHand::Neutral
        && axial_fwd < -0.05
        && radial_in >= -0.05
        && max_raw_eng > plunge_thresh
    {
        let side_label = if is_id_turning { "ID boring" } else { "OD turning" };
        let hand_label = match hand {
            crate::turning_geom::TurningHand::Left => "left-hand",
            _ => "right-hand",
        };
        return Some((
            format!(
                "Illegal backward axial dive: {} {} insert '{}' ({}) feeds backward (ΔZ={:+.2}mm) into uncut solid stock at Ø{:.2}mm, Z={:.2}mm ({:.2}mm radial engagement exceeds {:.2}mm).",
                hand_label,
                side_label,
                tool_name,
                tool_type,
                dz,
                hit_dia,
                hit_z,
                max_raw_eng,
                plunge_thresh,
            ),
            hit_dia,
            hit_z,
        ));
    }

    None
}



fn simulate_mill_setup(
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
    sm: &SetupMotion,
    tools: &BTreeMap<String, SimToolInfo>,
    res: SimResolution,
    prev_finished: &HashMap<usize, FinishedMillSetupGeom>,
    published_datums: &HashMap<String, PublishedDatumGeom>,
    resolved_ori: Option<&crate::motion::ResolvedSetupOrientation>,
    has_side_setup: bool,
    active_revolved: Option<&crate::turning_geom::RevolvedBlankSpec>,
    mut vol_block: Option<&mut crate::volumetric_mill3::VolumetricBlock3D>,
    mut revolved_csg: Option<&mut crate::cad_csg3d::CsgSolid>,
    faced_by_face: &mut [f64; 6],
    all_collisions: &mut Vec<SimCollision>,
) -> (SetupSimulation, FinishedMillSetupGeom) {
    let from_setup_idx = resolved_ori
        .map(|o| o.from_setup)
        .unwrap_or_else(|| {
            exp_setup
                .workholding
                .get("from_setup")
                .and_then(EvalVal::as_qty)
                .map(|q| q.value.round() as usize)
                .or_else(|| if sm.index > 1 { Some(1) } else { None })
        });
    let prev_geom = from_setup_idx.and_then(|i| prev_finished.get(&i));
    let is_z_flip = prev_geom.is_some_and(|pg| {
        crate::motion::is_opposite_axis(&pg.orientation, &exp_setup.orientation)
    });
    let is_same_side = prev_geom.is_some_and(|pg| {
        crate::motion::is_same_axis(&pg.orientation, &exp_setup.orientation)
    });
    let is_side_rot = prev_geom.is_some() && !is_z_flip && !is_same_side;
    let raw_flip_opt = exp_setup.workholding.get("flip").and_then(EvalVal::as_str);
    let flip_mode = resolved_ori
        .map(|o| o.flip_mode)
        .unwrap_or_else(|| {
            raw_flip_opt
                .and_then(crate::motion::normalize_flip_mode)
                .unwrap_or(if is_same_side {
                    "none"
                } else {
                    "flip_front_to_back"
                })
        });
    let setup_rot = resolved_ori
        .map(|o| o.rot)
        .unwrap_or_else(|| crate::motion::default_rotation_for_axis(&exp_setup.orientation));

    let datum_frame = crate::datum_frame::resolve_mill3_xy_datum(prog, exp_setup);
    let datum_shift = [datum_frame.shift_x, datum_frame.shift_y];
    let (stock_min, stock_max, raw_stock_center) = infer_mill_stock_box(
        prog,
        exp_setup,
        sm,
        prev_geom,
        Some(setup_rot),
        faced_by_face,
        active_revolved,
    );
    let sx = (stock_max[0] - stock_min[0]).max(1.0);
    let sy = (stock_max[1] - stock_min[1]).max(1.0);
    let (nx, ny) = res.mill_grid_dims(sx, sy);
    let dx = sx / (nx as f64);
    let dy = sy / (ny as f64);
    let cell_diag = (dx * dx + dy * dy).sqrt();

    let jaw_top_z = q_val(exp_setup.workholding.get("jaw_top_z"), &[Dimension::Length]);
    let parallels_top_z = q_val(exp_setup.workholding.get("parallels_top_z"), &[Dimension::Length]);

    // Compute inherited Op 1 -> Op 2+ features once for BOTH CAD Solid and Voxel: High!
    // Supports 180° Z-flips (`+Z <-> -Z`) AND same-side reclamps (`+Z -> +Z`, `-Z -> -Z`),
    // preserving multiple outer_profile tiers, exact partial-depth `inherited_z_split`,
    // blind/through pockets & holes, and multi-setup chains (`Op 1 -> Op 2 -> Op 3`).
    let (
        inherited_outer,
        inherited_outers,
        inherited_z_split,
        inherited_same_side,
        inherited_bottom_pockets,
        inherited_through_holes,
        inherited_blind_holes,
        inherited_through_pockets,
        inherited_top_cad_events,
        breakthrough_z,
        has_breakthrough,
        outer_breakthrough_z,
    ) = if let Some(pg) = prev_geom.filter(|_| is_z_flip) {
        let part_h = q_val(exp_setup.datum.get("part_thickness"), &[Dimension::Length])
            .or_else(|| parallels_top_z.filter(|&z| z < 0.0).map(f64::abs))
            .unwrap_or_else(|| stock_min[2].abs().max(1.0));
        // Exact 180° Z-flip mapping: Op 1's finished top face (`pg.stock_max[2] - pg.removed_top_alw`)
        // lands on Op 2's underside (`-part_h`), so `z_op2 = z_flip_sum - z_op1`.
        // When Op 1 finished at Z = 0 (`finished_top_face`), `z_flip_sum == -part_h`.
        // When Op 1 faced from Z = 0 to Z = -2 (`stock_top`), `z_flip_sum == -part_h - 2.0`.
        let op1_finished_top_z = pg.stock_max[2] - pg.removed_top_alw;
        let z_flip_sum = -part_h + op1_finished_top_z;
        let op1_through_z = op1_finished_top_z - part_h;
        let inh_outer = pg
            .outer
            .as_ref()
            .map(|c| flip_cad_contour_shifted(c, pg.datum_shift, flip_mode, datum_shift));
        let inh_outers: Vec<CadInheritedOuter> = pg
            .outers
            .iter()
            .filter_map(|(c, oz_top, oz_bot)| {
                let z_bot2 = r2((z_flip_sum - *oz_top).clamp(-part_h, 0.0));
                let z_top2 = r2((z_flip_sum - *oz_bot).clamp(-part_h, 0.0));
                if z_top2 <= z_bot2 + 0.01 && *oz_bot > op1_through_z + 0.1 {
                    return None;
                }
                let final_z_top = if z_top2 <= z_bot2 + 0.01 { 0.0 } else { z_top2 };
                Some(CadInheritedOuter {
                    contour: flip_cad_contour_shifted(c, pg.datum_shift, flip_mode, datum_shift),
                    z_bottom: z_bot2,
                    z_top: final_z_top,
                })
            })
            .collect();
        let inh_z_split = inh_outer.as_ref().map(|_| {
            if let Some(oz) = pg.outer_z_bottom {
                r2((z_flip_sum - oz).clamp(-part_h, 0.0))
            } else {
                0.0
            }
        });
        let mut bottom_pockets = Vec::new();
        let mut through_holes: Vec<CadInheritedHole> = Vec::new();
        let mut blind_holes: Vec<CadInheritedBlindHole> = Vec::new();
        let mut through_pockets: Vec<CadInheritedPocket> = Vec::new();
        let mut flipped_to_top_events: Vec<CadMillEvent> = Vec::new();

        // Track voxel breakthrough cavities (flipped Op 1 regions cut through finished part bottom):
        // (flipped_contour, flipped_islands, op2_cavity_top_z)
        let mut voxel_through_cavities: Vec<(CadContour2D, Vec<CadContour2D>, f64)> = Vec::new();
        let mut voxel_through_holes: Vec<(f64, f64, f64, f64)> = Vec::new(); // (fx, fy, r, op2_cavity_top_z)

        for (bnd, isls, z_top, z_bot, on_bottom, open_sides) in &pg.pockets {
            let depth = (z_top - z_bot).max(0.0);
            let flipped_open = flip_open_sides(open_sides, flip_mode);
            if *on_bottom {
                // Pocket sat on prev setup's underside -> flipping 180° brings it onto THIS setup's TOP face!
                if depth > 0.1 {
                    let flipped_bnd =
                        flip_cad_contour_shifted(bnd, pg.datum_shift, flip_mode, datum_shift);
                    let flipped_isls: Vec<CadContour2D> = isls
                        .iter()
                        .map(|i| flip_cad_contour_shifted(i, pg.datum_shift, flip_mode, datum_shift))
                        .collect();
                    let top_z_new = r2((z_flip_sum - *z_bot).clamp(-part_h, 0.0));
                    let bot_z_new = r2((z_flip_sum - *z_top).clamp(-part_h, 0.0));
                    if top_z_new > bot_z_new + 0.05 {
                        flipped_to_top_events.push(CadMillEvent::Pocket {
                            at_segment: 0,
                            boundary: flipped_bnd,
                            islands: flipped_isls,
                            z_top: top_z_new,
                            z_bottom: bot_z_new,
                            wall_alw: 0.0,
                            floor_alw: 0.0,
                            tool_rad: None,
                            open_sides: flipped_open,
                        });
                    }
                }
                continue;
            }
            let is_through = depth >= part_h - 0.1 || *z_bot <= op1_through_z + 0.1;
            if is_through {
                let z_cav = (z_flip_sum - *z_bot).max(0.0);
                let flipped_bnd = flip_cad_contour_shifted(bnd, pg.datum_shift, flip_mode, datum_shift);
                let flipped_isls: Vec<CadContour2D> = isls
                    .iter()
                    .map(|i| flip_cad_contour_shifted(i, pg.datum_shift, flip_mode, datum_shift))
                    .collect();
                voxel_through_cavities.push((flipped_bnd.clone(), flipped_isls.clone(), z_cav));

                if let CadContour2D::Circle { cx, cy, dia } = bnd {
                    if isls.is_empty() {
                        let (fx, fy) = flip_xy_shifted(*cx, *cy, pg.datum_shift, flip_mode, datum_shift);
                        through_holes.push(CadInheritedHole {
                            x: r2(fx),
                            y: r2(fy),
                            dia: r2(*dia),
                        });
                        continue;
                    }
                }
                through_pockets.push(CadInheritedPocket {
                    boundary: flipped_bnd,
                    islands: flipped_isls,
                    z_bottom: r2((z_flip_sum - *z_top).clamp(-part_h, 0.0)),
                    z_top: 0.0,
                    open_sides: flipped_open,
                });
            } else if depth > 0.1 {
                let zb2 = r2((z_flip_sum - *z_top).clamp(-part_h, 0.0));
                let zt2 = r2((z_flip_sum - *z_bot).clamp(-part_h, 0.0));
                if zt2 > zb2 + 0.05 {
                    bottom_pockets.push(CadInheritedPocket {
                        boundary: flip_cad_contour_shifted(bnd, pg.datum_shift, flip_mode, datum_shift),
                        islands: isls
                            .iter()
                            .map(|i| flip_cad_contour_shifted(i, pg.datum_shift, flip_mode, datum_shift))
                            .collect(),
                        z_bottom: zb2,
                        z_top: zt2,
                        open_sides: flipped_open,
                    });
                }
            }
        }
        for h in &pg.holes {
            let (fx, fy) = flip_xy_shifted(h.x, h.y, pg.datum_shift, flip_mode, datum_shift);
            if h.on_bottom {
                // Hole sat on prev setup's underside -> flipping 180° brings it onto THIS setup's TOP face!
                let top_z_new = r2((z_flip_sum - h.z_bottom).clamp(-part_h, 0.0));
                let bot_z_new = r2((z_flip_sum - h.z_top).clamp(-part_h, 0.0));
                let eff_dep = r2(top_z_new - bot_z_new);
                if eff_dep > 0.05 {
                    flipped_to_top_events.push(CadMillEvent::Hole {
                        at_segment: 0,
                        x: r2(fx),
                        y: r2(fy),
                        z_top: top_z_new,
                        depth: eff_dep,
                        dia: r2(h.dia),
                        hole_kind: if h.tip_angle_deg < 175.0 {
                            "drill".to_string()
                        } else {
                            "bore".to_string()
                        },
                        tip_angle_deg: r2(h.tip_angle_deg),
                    });
                }
                continue;
            }
            if h.is_through || h.depth >= part_h - 0.1 || h.z_bottom <= op1_through_z + 0.1 {
                let z_cav = (z_flip_sum - h.z_bottom).max(0.0);
                voxel_through_holes.push((fx, fy, h.dia * 0.5, z_cav));
                let dup = through_holes
                    .iter()
                    .any(|th| (th.x - fx).abs() < 0.2 && (th.y - fy).abs() < 0.2);
                if !dup {
                    through_holes.push(CadInheritedHole {
                        x: r2(fx),
                        y: r2(fy),
                        dia: r2(h.dia),
                    });
                }
            } else if h.depth > 0.05 {
                let zb2 = r2((z_flip_sum - h.z_top).clamp(-part_h, 0.0));
                let zt2 = r2((z_flip_sum - h.z_bottom).clamp(-part_h, 0.0));
                let eff_dep = r2(zt2 - zb2);
                if eff_dep > 0.05 {
                    let dup = blind_holes.iter().any(|bh| {
                        (bh.x - fx).abs() < 0.2
                            && (bh.y - fy).abs() < 0.2
                            && (bh.dia - h.dia).abs() < 0.1
                            && (bh.z_top - zt2).abs() < 0.1
                    });
                    if !dup {
                        blind_holes.push(CadInheritedBlindHole {
                            x: r2(fx),
                            y: r2(fy),
                            dia: r2(h.dia),
                            z_top: zt2,
                            depth: eff_dep,
                            tip_angle_deg: Some(r2(h.tip_angle_deg)),
                        });
                    }
                }
            }
        }

        // Build per-cell breakthrough height threshold for Op 2 Voxel: High carryover.
        // Works for BOTH full-depth (oz <= op1_through_z) AND partial-depth (oz > op1_through_z) Op 1
        // `profile_outside` cuts so detached lower corner scrap up to `oz_cav = z_flip_sum - oz`
        // is always cleaned while keeping any unprofiled upper shoulder above `oz_cav` intact!
        let outer_breakthrough = inh_outer.as_ref().and_then(|c| {
            let oz = pg.outer_z_bottom?;
            if oz < op1_finished_top_z - 0.05 {
                let oz_cav = z_flip_sum - oz;
                if oz_cav > stock_min[2] + 0.05 {
                    Some((c, oz_cav))
                } else {
                    None
                }
            } else {
                None
            }
        });
        let outer_bt_z = outer_breakthrough.map(|(_, oz_cav)| oz_cav);
        let mut bt = vec![f64::NEG_INFINITY; nx * ny];
        let mut any_bt = false;
        if outer_breakthrough.is_some()
            || !voxel_through_cavities.is_empty()
            || !voxel_through_holes.is_empty()
        {
            for iy in 0..ny {
                let cy = stock_min[1] + (iy as f64 + 0.5) * dy;
                let row = iy * nx;
                for ix in 0..nx {
                    let cx = stock_min[0] + (ix as f64 + 0.5) * dx;
                    let mut z_bt = f64::NEG_INFINITY;
                    if let Some((outer_c, oz_cav)) = outer_breakthrough {
                        if !point_in_cad_contour(cx, cy, outer_c) {
                            z_bt = z_bt.max(oz_cav);
                        }
                    }
                    for (bnd, isls, cz_cav) in &voxel_through_cavities {
                        if point_in_cad_contour(cx, cy, bnd)
                            && !isls.iter().any(|ic| point_in_cad_contour(cx, cy, ic))
                        {
                            z_bt = z_bt.max(*cz_cav);
                        }
                    }
                    for &(hx, hy, hr, hz_cav) in &voxel_through_holes {
                        let dxh = cx - hx;
                        let dyh = cy - hy;
                        if dxh * dxh + dyh * dyh <= hr * hr + 1e-6 {
                            z_bt = z_bt.max(hz_cav);
                        }
                    }
                    if z_bt.is_finite() {
                        bt[row + ix] = z_bt;
                        any_bt = true;
                    }
                }
            }
        }
        (
            inh_outer,
            inh_outers,
            inh_z_split,
            false,
            bottom_pockets,
            through_holes,
            blind_holes,
            through_pockets,
            flipped_to_top_events,
            bt,
            any_bt,
            outer_bt_z,
        )
    } else if let Some(pg) = prev_geom.filter(|_| is_same_side) {
        // Same-side reclamp (+Z -> +Z or -Z -> -Z): carry all prior outer profiles, pockets,
        // and holes directly without flipping orientation!
        let part_h = q_val(exp_setup.datum.get("part_thickness"), &[Dimension::Length])
            .or_else(|| parallels_top_z.filter(|&z| z < 0.0).map(f64::abs))
            .unwrap_or_else(|| (stock_max[2] - stock_min[2]).abs().max(1.0));
        let z_offset = stock_min[2] - pg.stock_min[2];
        let inh_outer = pg
            .outer
            .as_ref()
            .map(|c| flip_cad_contour_shifted(c, pg.datum_shift, flip_mode, datum_shift));
        let inh_outers: Vec<CadInheritedOuter> = pg
            .outers
            .iter()
            .map(|(c, oz_top, oz_bot)| CadInheritedOuter {
                contour: flip_cad_contour_shifted(c, pg.datum_shift, flip_mode, datum_shift),
                z_bottom: r2((oz_bot + z_offset).clamp(stock_min[2], stock_max[2])),
                z_top: r2((oz_top + z_offset).clamp(stock_min[2], stock_max[2])),
            })
            .collect();
        let inh_z_split = inh_outer.as_ref().map(|_| {
            pg.outer_z_bottom
                .map(|oz| r2((oz + z_offset).clamp(stock_min[2], stock_max[2])))
                .unwrap_or_else(|| r2(stock_min[2]))
        });
        let mut blind_pockets: Vec<CadInheritedPocket> = Vec::new();
        let mut through_pockets: Vec<CadInheritedPocket> = Vec::new();
        let mut through_holes: Vec<CadInheritedHole> = Vec::new();
        let mut blind_holes: Vec<CadInheritedBlindHole> = Vec::new();

        for (bnd, isls, z_top, z_bot, on_bottom, open_sides) in &pg.pockets {
            let depth = (z_top - z_bot).max(0.0);
            if depth <= 0.1 {
                continue;
            }
            let xform_bnd = flip_cad_contour_shifted(bnd, pg.datum_shift, flip_mode, datum_shift);
            let xform_isls: Vec<CadContour2D> = isls
                .iter()
                .map(|i| flip_cad_contour_shifted(i, pg.datum_shift, flip_mode, datum_shift))
                .collect();
            let xform_open = flip_open_sides(open_sides, flip_mode);
            let zb2 = r2((z_bot + z_offset).clamp(stock_min[2], stock_max[2]));
            let zt2 = r2((z_top + z_offset).clamp(stock_min[2], stock_max[2]));
            let is_through = !on_bottom && (depth >= part_h - 0.1 || *z_bot <= pg.stock_min[2] + 0.1);
            if is_through {
                if let CadContour2D::Circle { cx, cy, dia } = bnd {
                    if isls.is_empty() {
                        let (fx, fy) = flip_xy_shifted(*cx, *cy, pg.datum_shift, flip_mode, datum_shift);
                        through_holes.push(CadInheritedHole {
                            x: r2(fx),
                            y: r2(fy),
                            dia: r2(*dia),
                        });
                        continue;
                    }
                }
                through_pockets.push(CadInheritedPocket {
                    boundary: xform_bnd,
                    islands: xform_isls,
                    z_bottom: zb2,
                    z_top: zt2,
                    open_sides: xform_open,
                });
            } else {
                blind_pockets.push(CadInheritedPocket {
                    boundary: xform_bnd,
                    islands: xform_isls,
                    z_bottom: zb2,
                    z_top: zt2,
                    open_sides: xform_open,
                });
            }
        }
        for h in &pg.holes {
            if h.depth <= 0.05 {
                continue;
            }
            let (fx, fy) = flip_xy_shifted(h.x, h.y, pg.datum_shift, flip_mode, datum_shift);
            let is_through = h.is_through || h.depth >= part_h - 0.1 || h.z_bottom <= pg.stock_min[2] + 0.1;
            if is_through {
                let dup = through_holes
                    .iter()
                    .any(|th| (th.x - fx).abs() < 0.2 && (th.y - fy).abs() < 0.2);
                if !dup {
                    through_holes.push(CadInheritedHole {
                        x: r2(fx),
                        y: r2(fy),
                        dia: r2(h.dia),
                    });
                }
            } else if !h.on_bottom {
                let zt2 = r2((h.z_top + z_offset).clamp(stock_min[2], stock_max[2]));
                let dup = blind_holes.iter().any(|bh| {
                    (bh.x - fx).abs() < 0.2
                        && (bh.y - fy).abs() < 0.2
                        && (bh.dia - h.dia).abs() < 0.1
                });
                if !dup {
                    blind_holes.push(CadInheritedBlindHole {
                        x: r2(fx),
                        y: r2(fy),
                        dia: r2(h.dia),
                        z_top: zt2,
                        depth: r2(h.depth),
                        tip_angle_deg: Some(r2(h.tip_angle_deg)),
                    });
                }
            }
        }
        (
            inh_outer,
            inh_outers,
            inh_z_split,
            true,
            blind_pockets,
            through_holes,
            blind_holes,
            through_pockets,
            Vec::new(),
            Vec::new(),
            false,
            None,
        )
    } else {
        (
            None,
            Vec::new(),
            None,
            false,
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            false,
            None,
        )
    };

    let mut heights = vec![stock_max[2]; nx * ny];
    let mut bottom_z = vec![stock_min[2]; nx * ny];

    if let Some(pg) = prev_geom.filter(|p| !p.top_z.is_empty() && p.top_z.len() == p.nx * p.ny) {
        let prev_sx = (pg.stock_max[0] - pg.stock_min[0]).max(1e-6);
        let prev_sy = (pg.stock_max[1] - pg.stock_min[1]).max(1e-6);
        let prev_dx = prev_sx / (pg.nx as f64);
        let prev_dy = prev_sy / (pg.ny as f64);
        let sample_prev = |x1: f64, y1: f64| -> Option<(f64, f64)> {
            if x1 < pg.stock_min[0] - 1e-6
                || x1 > pg.stock_max[0] + 1e-6
                || y1 < pg.stock_min[1] - 1e-6
                || y1 > pg.stock_max[1] + 1e-6
            {
                return None;
            }
            let px = (((x1 - pg.stock_min[0]) / prev_dx).floor() as isize)
                .clamp(0, (pg.nx - 1) as isize) as usize;
            let py = (((y1 - pg.stock_min[1]) / prev_dy).floor() as isize)
                .clamp(0, (pg.ny - 1) as isize) as usize;
            let pidx = py * pg.nx + px;
            Some((pg.top_z[pidx], pg.bottom_z[pidx]))
        };

        if is_z_flip {
            // Exact 180-degree Z-flip voxel carryover:
            // Op 1 finished top face (op1_finished_top_z) rests on Op 2 bottom (stock_min[2]),
            // so z2 = z_sum - z1 maps Op 1's carved top -> Op 2's underside (bottom_z)
            // and Op 1's bottom -> Op 2's starting top (heights).
            let op1_finished_top_z = pg.stock_max[2] - pg.removed_top_alw;
            let z_sum = stock_min[2] + op1_finished_top_z;
            for iy in 0..ny {
                let cy2 = stock_min[1] + (iy as f64 + 0.5) * dy;
                let row = iy * nx;
                for ix in 0..nx {
                    let cx2 = stock_min[0] + (ix as f64 + 0.5) * dx;
                    let (ux1, uy1) = crate::motion::inverse_transform_xy_for_flip(
                        cx2 - datum_shift[0],
                        cy2 - datum_shift[1],
                        flip_mode,
                    );
                    let (cx1, cy1) = (ux1 + pg.datum_shift[0], uy1 + pg.datum_shift[1]);
                    let idx = row + ix;
                    if let Some((z_top1, z_bot1)) = sample_prev(cx1, cy1) {
                        if z_top1 <= z_bot1 + 0.04 {
                            // Op 1 cut all the way through -> true void in Op 2 from segment 0
                            heights[idx] = stock_min[2];
                            bottom_z[idx] = stock_min[2];
                        } else {
                            let mut z_bot2 = (z_sum - z_top1).clamp(stock_min[2], stock_max[2]);
                            let z_top2 = (z_sum - z_bot1).clamp(stock_min[2], stock_max[2]);
                            // Eliminate detached billet corner scrap outside parted outer_profile
                            if let (Some(outer_c), Some(oz_cav)) = (inherited_outer.as_ref(), outer_breakthrough_z) {
                                if !point_in_cad_contour(cx2, cy2, outer_c) {
                                    z_bot2 = z_bot2.max(oz_cav.clamp(stock_min[2], stock_max[2]));
                                }
                            }
                            if z_top2 <= z_bot2 + 0.04 {
                                heights[idx] = stock_min[2];
                                bottom_z[idx] = stock_min[2];
                            } else {
                                heights[idx] = z_top2;
                                bottom_z[idx] = z_bot2;
                            }
                        }
                    } else {
                        heights[idx] = stock_min[2];
                        bottom_z[idx] = stock_min[2];
                    }
                }
            }
        } else if is_same_side {
            // Same-side reclamp (+Z -> +Z or -Z -> -Z): carry both top and bottom directly
            let z_offset = stock_min[2] - pg.stock_min[2];
            for iy in 0..ny {
                let cy2 = stock_min[1] + (iy as f64 + 0.5) * dy;
                let row = iy * nx;
                for ix in 0..nx {
                    let cx2 = stock_min[0] + (ix as f64 + 0.5) * dx;
                    let (ux1, uy1) = crate::motion::inverse_transform_xy_for_flip(
                        cx2 - datum_shift[0],
                        cy2 - datum_shift[1],
                        flip_mode,
                    );
                    let (cx1, cy1) = (ux1 + pg.datum_shift[0], uy1 + pg.datum_shift[1]);
                    let idx = row + ix;
                    if let Some((z_top1, z_bot1)) = sample_prev(cx1, cy1) {
                        if z_top1 <= z_bot1 + 0.04 {
                            heights[idx] = stock_min[2];
                            bottom_z[idx] = stock_min[2];
                        } else {
                            let z_bot2 = (z_bot1 + z_offset).clamp(stock_min[2], stock_max[2]);
                            let z_top2 = (z_top1 + z_offset).clamp(stock_min[2], stock_max[2]);
                            if z_top2 <= z_bot2 + 0.04 {
                                heights[idx] = stock_min[2];
                                bottom_z[idx] = stock_min[2];
                            } else {
                                heights[idx] = z_top2;
                                bottom_z[idx] = z_bot2;
                            }
                        }
                    } else {
                        heights[idx] = stock_min[2];
                        bottom_z[idx] = stock_min[2];
                    }
                }
            }
        } else if is_side_rot {
            // 90-degree side rotation (+X/-X/+Y/-Y): project prev dual-heightfield bars into
            // current setup envelope using exact `Mat3i` relative rotation (`setup_rot^T * pg.rot`).
            heights.fill(f64::NEG_INFINITY);
            bottom_z.fill(f64::INFINITY);
            let c1 = pg.raw_stock_center;
            let c2 = raw_stock_center;
            let rel_rot = crate::motion::mat3i_mul(crate::motion::mat3i_transpose(setup_rot), pg.rot);
            let rot_rel = |lx: f64, ly: f64, lz: f64| -> (f64, f64, f64) {
                let v = crate::motion::mat3i_apply_f64(rel_rot, [lx, ly, lz]);
                (v[0], v[1], v[2])
            };
            for py in 0..pg.ny {
                let y1_lo = pg.stock_min[1] + (py as f64) * prev_dy - c1[1];
                let y1_hi = y1_lo + prev_dy;
                let prow = py * pg.nx;
                for px in 0..pg.nx {
                    let pidx = prow + px;
                    let z_top1 = pg.top_z[pidx];
                    let z_bot1 = pg.bottom_z[pidx];
                    if z_top1 <= z_bot1 + 0.04 {
                        continue;
                    }
                    let x1_lo = pg.stock_min[0] + (px as f64) * prev_dx - c1[0];
                    let x1_hi = x1_lo + prev_dx;
                    let z1_lo = z_bot1 - c1[2];
                    let z1_hi = z_top1 - c1[2];
                    let (a_x, a_y, a_z) = rot_rel(x1_lo, y1_lo, z1_lo);
                    let (b_x, b_y, b_z) = rot_rel(x1_hi, y1_hi, z1_hi);
                    let x2_lo = a_x.min(b_x) + c2[0];
                    let x2_hi = a_x.max(b_x) + c2[0];
                    let y2_lo = a_y.min(b_y) + c2[1];
                    let y2_hi = a_y.max(b_y) + c2[1];
                    let z2_lo = (a_z.min(b_z) + c2[2]).clamp(stock_min[2], stock_max[2]);
                    let z2_hi = (a_z.max(b_z) + c2[2]).clamp(stock_min[2], stock_max[2]);
                    let ix0 = (((x2_lo - stock_min[0]) / dx).floor() as isize).max(0) as usize;
                    let ix1 = (((x2_hi - stock_min[0]) / dx).ceil() as isize).min((nx - 1) as isize);
                    let iy0 = (((y2_lo - stock_min[1]) / dy).floor() as isize).max(0) as usize;
                    let iy1 = (((y2_hi - stock_min[1]) / dy).ceil() as isize).min((ny - 1) as isize);
                    if ix1 < ix0 as isize || iy1 < iy0 as isize {
                        continue;
                    }
                    for iy in iy0..=(iy1 as usize) {
                        let row = iy * nx;
                        for ix in ix0..=(ix1 as usize) {
                            let idx = row + ix;
                            if z2_hi > heights[idx] {
                                heights[idx] = z2_hi;
                            }
                            if z2_lo < bottom_z[idx] {
                                bottom_z[idx] = z2_lo;
                            }
                        }
                    }
                }
            }
            for i in 0..heights.len() {
                if !heights[i].is_finite() || !bottom_z[i].is_finite() || heights[i] <= bottom_z[i] + 0.04 {
                    heights[i] = stock_min[2];
                    bottom_z[i] = stock_min[2];
                }
            }
        }
    } else if let Some(rev) = active_revolved {
        // Stepped revolved blank (Turn -> Mill): initialize dual-heightfield [bottom_z, heights]
        // from the exact outer cylindrical profile so air-cut, vise/V-block, and collision checks
        // reflect the real stepped turned shaft diameters.
        let z_mid = 0.5 * (stock_min[2] + stock_max[2]);
        let x_mid = 0.5 * (stock_min[0] + stock_max[0]);
        let y_mid = 0.5 * (stock_min[1] + stock_max[1]);
        for iy in 0..ny {
            let cy = stock_min[1] + (iy as f64 + 0.5) * dy;
            let row = iy * nx;
            for ix in 0..nx {
                let cx = stock_min[0] + (ix as f64 + 0.5) * dx;
                let idx = row + ix;
                match rev.axis {
                    'y' => {
                        let u = cy - stock_min[1];
                        let (od_r, _) = rev.radii_at_u(u);
                        let dx_c = (cx - x_mid).abs();
                        if od_r <= 0.05 || dx_c >= od_r {
                            heights[idx] = stock_min[2];
                            bottom_z[idx] = stock_min[2];
                        } else {
                            let dz = (od_r * od_r - dx_c * dx_c).max(0.0).sqrt();
                            heights[idx] = (z_mid + dz).clamp(stock_min[2], stock_max[2]);
                            bottom_z[idx] = (z_mid - dz).clamp(stock_min[2], stock_max[2]);
                        }
                    }
                    'z' => {
                        let r_xy = (cx - x_mid).hypot(cy - y_mid);
                        let mut z_lo = f64::INFINITY;
                        let mut z_hi = f64::NEG_INFINITY;
                        for (k, &u) in rev.u_bins.iter().enumerate() {
                            if r_xy <= rev.od_r[k] && (rev.id_r[k] <= 0.05 || r_xy >= rev.id_r[k]) {
                                let z_val = stock_min[2] + u;
                                z_lo = z_lo.min(z_val);
                                z_hi = z_hi.max(z_val);
                            }
                        }
                        if z_hi > z_lo + 0.04 {
                            heights[idx] = z_hi.clamp(stock_min[2], stock_max[2]);
                            bottom_z[idx] = z_lo.clamp(stock_min[2], stock_max[2]);
                        } else {
                            heights[idx] = stock_min[2];
                            bottom_z[idx] = stock_min[2];
                        }
                    }
                    _ => {
                        let u = cx - stock_min[0];
                        let (od_r, _) = rev.radii_at_u(u);
                        let dy_c = (cy - y_mid).abs();
                        if od_r <= 0.05 || dy_c >= od_r {
                            heights[idx] = stock_min[2];
                            bottom_z[idx] = stock_min[2];
                        } else {
                            let dz = (od_r * od_r - dy_c * dy_c).max(0.0).sqrt();
                            heights[idx] = (z_mid + dz).clamp(stock_min[2], stock_max[2]);
                            bottom_z[idx] = (z_mid - dz).clamp(stock_min[2], stock_max[2]);
                        }
                    }
                }
            }
        }
    } else if let Some(stock_poly) = extract_stock_polygon(prog) {
        // Optional polygonal stock mask: cells outside polygon start at stock_min[2] (empty air)
        for iy in 0..ny {
            let cy = stock_min[1] + (iy as f64 + 0.5) * dy;
            for ix in 0..nx {
                let cx = stock_min[0] + (ix as f64 + 0.5) * dx;
                if !point_in_polygon(cx - datum_shift[0], cy - datum_shift[1], &stock_poly) {
                    heights[iy * nx + ix] = stock_min[2];
                }
            }
        }
    }
    // Immediately expose any Op 1 through-cuts that already break through the Op 2 top surface
    // (e.g., when there is no carrier tab above z=0, or bores drilled all the way through the tab).
    if has_breakthrough {
        for i in 0..heights.len() {
            if breakthrough_z[i].is_finite() && heights[i] <= breakthrough_z[i] + 0.05 {
                heights[i] = stock_min[2];
                bottom_z[i] = stock_min[2];
            }
        }
    }

    // Seed per-stage initial top Z surface for multi-stage setups with pre-machined (`already_at_z`)
    // or thicker raw stock (`from_z > 0`) regions so voxel collision detection and visualization
    // match the physical workpiece on the table.
    let stage_initial_surface =
        crate::workholding_stages::setup_stage_initial_surface(prog, exp_setup);
    if prev_geom.is_none() {
        if let Some(ref surf) = stage_initial_surface {
            if surf.has_nonuniform_initial_z() {
                for iy in 0..ny {
                    let cy = stock_min[1] + (iy as f64 + 0.5) * dy;
                    let row = iy * nx;
                    for ix in 0..nx {
                        let idx = row + ix;
                        if heights[idx] <= stock_min[2] + 0.04 {
                            continue;
                        }
                        let cx = stock_min[0] + (ix as f64 + 0.5) * dx;
                        let local_z = surf
                            .initial_z_at(cx - datum_shift[0], cy - datum_shift[1])
                            .clamp(stock_min[2], stock_max[2]);
                        heights[idx] = local_z;
                    }
                }
            }
        }
    }

    // Track total full-face allowance removed across ALL full-top `face_mill` ops in this setup
    // (e.g. rough `from_z: 10.0, to_z: 0.80` + finish `from_z: 0.80, to_z: 0.0` = 10.0mm total,
    // NOT max(9.20, 0.80) = 9.20mm!). Ignore selective `boundary:`/`contour:` partial cuts.
    let face_idx = canonical_face_index(crate::motion::mat3i_up_axis_label(setup_rot));
    let mut face_max_fz: Option<f64> =
        q_val(exp_setup.workholding.get("_ms_max_initial_stock_z"), &[Dimension::Length])
            .filter(|&z| z > 0.0);
    let mut face_min_tz: Option<f64> = None;
    for st in &exp_setup.steps {
        for op in &st.ops {
            if op.kind == "face_mill"
                && op.fields.get("boundary").is_none()
                && op.fields.get("contour").is_none()
            {
                let op_fz = q_val(op.fields.get("from_z"), &[Dimension::Length]);
                let op_tz = q_val(op.fields.get("to_z"), &[Dimension::Length]).unwrap_or(0.0);
                if let Some(EvalVal::List(stage_items)) = op.fields.get("stage_z") {
                    for it in stage_items {
                        if let EvalVal::Call { kwargs, .. } = it {
                            if kwargs.get("skip").and_then(EvalVal::as_bool).unwrap_or(false) {
                                if let Some(az) = q_val(kwargs.get("already_at_z"), &[Dimension::Length]) {
                                    face_min_tz = Some(face_min_tz.map_or(az, |p| p.min(az)));
                                }
                            } else {
                                let sfz = q_val(kwargs.get("from_z"), &[Dimension::Length])
                                    .or(op_fz)
                                    .unwrap_or(0.0);
                                let stz = q_val(kwargs.get("to_z"), &[Dimension::Length])
                                    .unwrap_or(op_tz);
                                if sfz > stz + 1e-6 {
                                    face_max_fz = Some(face_max_fz.map_or(sfz, |p| p.max(sfz)));
                                    face_min_tz = Some(face_min_tz.map_or(stz, |p| p.min(stz)));
                                }
                            }
                        }
                    }
                } else if let Some(fz) = op_fz {
                    if fz > op_tz + 1e-6 {
                        face_max_fz = Some(face_max_fz.map_or(fz, |p| p.max(fz)));
                        face_min_tz = Some(face_min_tz.map_or(op_tz, |p| p.min(op_tz)));
                    }
                }
            }
        }
    }
    let face_removed_this_setup = match (face_max_fz, face_min_tz) {
        (Some(hi), Some(lo)) => (hi - lo).max(0.0),
        _ => 0.0,
    };
    let vol_frame: Option<crate::volumetric_mill3::SetupFrame3D> = vol_block.as_deref().map(|vb| {
        let raw_top_z = resolve_setup_volumetric_raw_top_z(prog, exp_setup, setup_rot, stock_max[2]);
        crate::volumetric_mill3::SetupFrame3D::new_with_xy_center(
            vb.raw_dims,
            setup_rot,
            raw_top_z,
            raw_stock_center[0],
            raw_stock_center[1],
        )
    });
    let mut vol_initial_mesh: Option<crate::cad_csg3d::Mill5CadMesh> = None;
    let mut vol_initial_grid: Option<crate::volumetric_mill3::VolumetricGridQuery> = None;
    let mut vol_step_meshes: Vec<crate::cad_csg3d::Mill5CadStepMesh> = Vec::new();
    let mut vol_dirty = false;
    let mut vol_outer_anchors: Vec<[f64; 3]> = Vec::new();
    let mut pending_csg_events: Vec<CadMillEvent> = Vec::new();
    let mut pending_csg_cuts: Vec<crate::cad_csg3d::Mill3SweptCut> = Vec::new();
    let mut step_vol_carved = false;
    let mut step_had_cad_event = false;
    let mut csg_unhandled = false;
    let flush_revolved_csg = |csg_opt: &mut Option<&mut crate::cad_csg3d::CsgSolid>,
                              frame: &crate::volumetric_mill3::SetupFrame3D,
                              pending: &mut Vec<CadMillEvent>,
                              pending_cuts: &mut Vec<crate::cad_csg3d::Mill3SweptCut>,
                              carved_any: &mut bool,
                              had_ev: &mut bool,
                              unhandled: &mut bool,
                              local_top_z: f64| {
        let had_events = *had_ev && !pending.is_empty();
        let did_carve = *carved_any;
        *carved_any = false;
        *had_ev = false;
        if *unhandled {
            pending.clear();
            pending_cuts.clear();
            return;
        }
        if let Some(csg) = csg_opt.as_deref_mut() {
            if had_events {
                let coalesced = crate::cad_csg3d::coalesce_mill3_step_cad_events(pending);
                for ev in &coalesced {
                    let next = crate::cad_csg3d::apply_mill3_cad_event(csg, frame, ev, local_top_z);
                    if next.is_empty() {
                        *unhandled = true;
                        break;
                    }
                    *csg = next;
                }
            } else if did_carve {
                if let Some(next) =
                    crate::cad_csg3d::apply_mill3_swept_cuts(csg, frame, pending_cuts, local_top_z)
                {
                    *csg = next;
                } else {
                    *unhandled = true;
                }
            }
        }
        pending.clear();
        pending_cuts.clear();
    };
    if let (Some(vb), Some(frame)) = (vol_block.as_deref(), vol_frame) {
        vol_initial_mesh = Some(if !csg_unhandled {
            revolved_csg
                .as_deref()
                .map(|csg| csg.to_setup_cad_mesh(&frame))
                .unwrap_or_else(|| vb.extract_greedy_mesh(&frame))
        } else {
            vb.extract_greedy_mesh(&frame)
        });
        vol_initial_grid = Some(vb.snapshot_query(frame));
        if sm.index >= 2 && (has_side_setup || is_side_rot) {
            // Project the exact cumulative 3D solid from ALL earlier setups onto this setup's
            // 2.5D heightfield when 90° side rotations are present, while preserving full high-res
            // 2.5D dual-heightfield accuracy for pure parallel-axis (+Z/-Z, +Z/+Z) programs.
            vb.project_to_heightfield(&frame, stock_min, stock_max, nx, ny, &mut heights, &mut bottom_z);
        }
    }

    let mut initial_z_b64 = encode_heights_b64(&heights);
    let initial_void: Vec<bool> = heights
        .iter()
        .zip(bottom_z.iter())
        .map(|(&h, &b)| h <= b + 0.04)
        .collect();
    let has_sculpted_bottom = prev_geom.is_some()
        && bottom_z.iter().any(|&zb| zb > stock_min[2] + 0.005);
    let bottom_z_b64 = if has_sculpted_bottom {
        Some(encode_heights_b64(&bottom_z))
    } else {
        None
    };
    let breakthrough_z_b64 = if has_breakthrough {
        let encoded_vals: Vec<f64> = breakthrough_z
            .iter()
            .map(|&v| if v.is_finite() { v } else { (i16::MIN as f64) * HEIGHT_SCALE_MM })
            .collect();
        Some(encode_heights_b64(&encoded_vals))
    } else {
        None
    };

    let workholding_type = exp_setup
        .workholding
        .get("type")
        .and_then(EvalVal::as_str)
        .map(str::to_string);

    let wp_bounds = crate::workholding_stages::setup_workpiece_xy_bounds(prog, exp_setup);
    let mut clamps = extract_sim_clamps(&exp_setup.workholding, Some(&wp_bounds));
    if datum_frame.is_shifted() {
        for c in &mut clamps {
            shift_sim_clamp_box(c, datum_shift[0], datum_shift[1]);
        }
    }
    let raw_under_supports =
        crate::workholding_stages::extract_under_supports(prog, exp_setup);
    let mut sim_under_supports: Vec<SimUnderSupportBox> = raw_under_supports
        .iter()
        .map(|sup| {
            let (dx, dy) = if datum_frame.is_shifted() {
                (datum_shift[0], datum_shift[1])
            } else {
                (0.0, 0.0)
            };
            SimUnderSupportBox {
                name: sup.name.clone(),
                x_min: r2(sup.x_min + dx),
                x_max: r2(sup.x_max + dx),
                y_min: r2(sup.y_min + dy),
                y_max: r2(sup.y_max + dy),
                z_top: r2(sup.z_top),
                z_bottom: r2(sup.z_bottom),
                stage_name: sup.stage_name.clone(),
                installed_at_segment: None,
                released_at_segment: None,
            }
        })
        .collect();
    let support_boxes: Vec<(Option<String>, SimClampBox)> = raw_under_supports
        .into_iter()
        .map(|sup| {
            let mut sb = SimClampBox {
                name: sup.name,
                x_min: r2(sup.x_min),
                x_max: r2(sup.x_max),
                y_min: r2(sup.y_min),
                y_max: r2(sup.y_max),
                z_top: r2(sup.z_top),
                installed_at_segment: None,
                released_at_segment: None,
                polygon: None,
                bite_mm: None,
                overhang_mm: None,
                workpiece_bounds: None,
                mount: Some("under_support".into()),
                is_stud: false,
                force_kn: None,
            };
            if datum_frame.is_shifted() {
                shift_sim_clamp_box(&mut sb, datum_shift[0], datum_shift[1]);
            }
            (sup.stage_name, sb)
        })
        .collect();
    let stage_cfg_sim = crate::workholding_stages::extract_stage_config_for_setup(exp_setup);
    let init_stage_idx = exp_setup
        .workholding
        .get("_ms_start_stage")
        .and_then(EvalVal::as_qty)
        .map(|q| q.value.round().max(0.0) as usize)
        .unwrap_or(0);
    let mut current_stage_name: Option<String> = stage_cfg_sim
        .as_ref()
        .and_then(|cfg| cfg.stages.get(init_stage_idx))
        .map(|st| st.name.clone());
    let mut stage_seg_ranges: Vec<(String, usize, Option<usize>)> = Vec::new();
    if let Some(ref sn) = current_stage_name {
        stage_seg_ranges.push((sn.clone(), 0, None));
    }
    let initial_clamps = clamps.clone();
    let mut active_clamps: HashSet<String> = clamps.iter().map(|c| c.name.clone()).collect();

    let mut swap_releases: Vec<(Option<Vec<String>>, Vec<SimClampBox>, Option<String>)> =
        Vec::new();
    for st in &exp_setup.steps {
        for op in &st.ops {
            if op.kind == "clamp_swap" {
                let rel = match op.fields.get("release_clamps") {
                    Some(EvalVal::List(items)) => Some(
                        items
                            .iter()
                            .filter_map(|v| v.as_str().map(str::to_string))
                            .collect(),
                    ),
                    _ => None,
                };
                let inst = match op.fields.get("install_clamps") {
                    Some(EvalVal::List(items)) => {
                        let mut tmp = HashMap::new();
                        tmp.insert("keep_out".into(), EvalVal::List(items.clone()));
                        if let Some(f) = exp_setup.workholding.get("clamp_force_kn") {
                            tmp.insert("clamp_force_kn".into(), f.clone());
                        }
                        let mut v = extract_sim_clamps(&tmp, Some(&wp_bounds));
                        if datum_frame.is_shifted() {
                            for c in &mut v {
                                shift_sim_clamp_box(c, datum_shift[0], datum_shift[1]);
                            }
                        }
                        v
                    }
                    _ => Vec::new(),
                };
                let next_stage = op
                    .fields
                    .get("stage_name")
                    .and_then(EvalVal::as_str)
                    .map(str::to_string);
                swap_releases.push((rel, inst, next_stage));
            }
        }
    }
    let mut swap_cursor = 0usize;

    let retract_z = q_val(exp_setup.safety.get("retract_z"), &[Dimension::Length]).unwrap_or(25.0);
    let mut cur_x = 0.0f64;
    let mut cur_y = 0.0f64;
    let mut cur_z = retract_z;
    let mut cur_tool: Option<String> = None;

    let mut segments: Vec<SimSegment> = Vec::new();
    let mut step_snapshots: Vec<MillStepSnapshot> = Vec::new();
    let mut cad_events: Vec<CadMillEvent> = inherited_top_cad_events;
    let mut handoff_info: Option<SetupHandoffInfo> = None;
    let mut locate_mv_meta: Option<serde_json::Value> = None;
    let mut reseat_at_segment: Option<usize> = None;
    let mut uses_vise_stop = false;
    let mut datum_markers: Vec<SimDatumMarker> = Vec::new();
    let mut seen_collisions: HashSet<(usize, usize, String)> = HashSet::new();
    let mut sim_warnings: Vec<SimCollision> = Vec::new();
    let mut seen_warnings: HashSet<(usize, usize, String)> = HashSet::new();
    // Volumetric / dual-heightfield vise-jaw solid grip-contact audit (`CNC-SIM06`),
    // bottom-plane parallel-support audit (`CNC-SIM09`), and closed vise-jaw / parallel
    // contact plane detection (`front_jaw_y_mm`, `rear_jaw_y_mm`, `front_parallel_y_mm`, `rear_parallel_y_mm`):
    let mut front_jaw_y_mm: Option<f64>;
    let mut rear_jaw_y_mm: Option<f64>;
    let mut front_parallel_y_mm: Option<f64>;
    let mut rear_parallel_y_mm: Option<f64>;
    let mut initial_jaw_had_front;
    let mut initial_jaw_had_rear;
    let is_flat_vise = workholding_type.as_deref() == Some("vise")
        && sm.soft_jaw.is_none()
        && !exp_setup.workholding.contains_key("soft_jaw")
        && !exp_setup.workholding.contains_key("soft_jaws");
    let run_initial_workholding_audit =
        |vol_grid: Option<&crate::volumetric_mill3::VolumetricGridQuery>,
         h: &[f64],
         bz: &[f64],
         collisions_out: &mut Vec<SimCollision>,
         warnings_out: &mut Vec<SimCollision>|
         -> ViseWorkholdingAuditResult {
            // Clear any prior setup-start (step_index == 0) CNC-SIM06 / CNC-SIM09 entries for this setup
            // so a post-precarve re-audit replaces stale pre-precarve diagnostics cleanly.
            collisions_out.retain(|c| {
                !(c.setup_index == sm.index
                    && c.step_index == 0
                    && matches!(c.code.as_str(), "CNC-SIM06" | "CNC-SIM09"))
            });
            warnings_out.retain(|w| {
                !(w.setup_index == sm.index && w.step_index == 0 && w.code == "CNC-SIM06")
            });
            if is_flat_vise && (sm.index >= 2 || prev_geom.is_some()) {
                if let Some(jtz) = jaw_top_z {
                    return audit_vise_jaw_grip_contact(
                        exp_setup,
                        sm,
                        stock_min,
                        stock_max,
                        jtz,
                        parallels_top_z,
                        vol_grid,
                        h,
                        bz,
                        nx,
                        ny,
                        collisions_out,
                        warnings_out,
                    );
                }
            }
            let mut out = ViseWorkholdingAuditResult::default();
            if is_flat_vise && sm.index == 1 && prev_geom.is_none() {
                if let Some(jtz) = jaw_top_z {
                    let z_bot = parallels_top_z
                        .map(|p| p.max(stock_min[2]))
                        .unwrap_or(stock_min[2]);
                    let z_top = jtz.min(stock_max[2]);
                    if z_top - z_bot >= 0.5 {
                        out.had_front_contact = true;
                        out.had_rear_contact = true;
                    }
                }
            }
            if (sm.index >= 2 || prev_geom.is_some()) && parallels_top_z.is_some() {
                if let Some(pz) = parallels_top_z {
                    let (pf, pr) = audit_parallel_support(
                        exp_setup,
                        sm,
                        stock_min,
                        stock_max,
                        pz,
                        is_flat_vise,
                        None,
                        None,
                        vol_grid,
                        h,
                        bz,
                        nx,
                        ny,
                        collisions_out,
                    );
                    out.front_parallel_y_mm = pf;
                    out.rear_parallel_y_mm = pr;
                }
            }
            out
        };
    {
        let init_audit = run_initial_workholding_audit(
            vol_initial_grid.as_ref(),
            &heights,
            &bottom_z,
            all_collisions,
            &mut sim_warnings,
        );
        front_jaw_y_mm = init_audit.front_jaw_y_mm;
        rear_jaw_y_mm = init_audit.rear_jaw_y_mm;
        front_parallel_y_mm = init_audit.front_parallel_y_mm;
        rear_parallel_y_mm = init_audit.rear_parallel_y_mm;
        initial_jaw_had_front = init_audit.had_front_contact;
        initial_jaw_had_rear = init_audit.had_rear_contact;
    }
    let planned_eng_maps = build_planned_engagement_maps(prog, exp_setup);
    let mut z_level_cut_counts: HashMap<(usize, usize, i32), usize> = HashMap::new();
    let mut prev_xy_dir: Option<(f64, f64)> = None;
    let mut last_step: Option<(usize, String, usize)> = None;
    let mut reported_clamping_path_broken = false;
    let mut modals = SimModalTracker::new(&sm.work_offset);
    let mut saw_already_done_precarve = false;
    let mut synced_initial_after_precarve = false;

    for mv in &sm.moves {
        let mv_already_done = mv.meta["already_done"].as_bool() == Some(true);
        if !mv_already_done {
            if saw_already_done_precarve && !synced_initial_after_precarve && segments.is_empty() {
                synced_initial_after_precarve = true;
                initial_z_b64 = encode_heights_b64(&heights);
                if let (Some(vb), Some(frame)) = (vol_block.as_deref_mut(), vol_frame) {
                    if vol_dirty {
                        vb.prune_disconnected_scrap(&frame, &vol_outer_anchors);
                        vol_dirty = false;
                    }
                    flush_revolved_csg(
                        &mut revolved_csg,
                        &frame,
                        &mut pending_csg_events,
                        &mut pending_csg_cuts,
                        &mut step_vol_carved,
                        &mut step_had_cad_event,
                        &mut csg_unhandled,
                        stock_max[2],
                    );
                    vol_initial_mesh = Some(if !csg_unhandled {
                        revolved_csg
                            .as_deref()
                            .map(|csg| csg.to_setup_cad_mesh(&frame))
                            .unwrap_or_else(|| vb.extract_greedy_mesh(&frame))
                    } else {
                        vb.extract_greedy_mesh(&frame)
                    });
                    vol_initial_grid = Some(vb.snapshot_query(frame));
                }
                let re_audit = run_initial_workholding_audit(
                    vol_initial_grid.as_ref(),
                    &heights,
                    &bottom_z,
                    all_collisions,
                    &mut sim_warnings,
                );
                front_jaw_y_mm = re_audit.front_jaw_y_mm;
                rear_jaw_y_mm = re_audit.rear_jaw_y_mm;
                front_parallel_y_mm = re_audit.front_parallel_y_mm;
                rear_parallel_y_mm = re_audit.rear_parallel_y_mm;
                initial_jaw_had_front = re_audit.had_front_contact;
                initial_jaw_had_rear = re_audit.had_rear_contact;
            }
            modals.observe(mv);
        }
        if mv.kind == "tool_change" {
            cur_tool = mv.tool_name.clone();
            continue;
        }
        if mv_already_done && matches!(mv.kind.as_str(), "optional_stop" | "check_tool" | "inprocess_probe_start") {
            continue;
        }
        if mv.kind == "work_offset_switch" {
            if sm.station_order.as_deref() == Some("by_station")
                && (!swap_releases.is_empty()
                    || clamps.iter().any(|c| c.released_at_segment.is_some()))
            {
                let boundary_seg = segments.len();
                for c in &mut clamps {
                    if c.released_at_segment.is_none() {
                        c.released_at_segment = Some(boundary_seg);
                    }
                }
                active_clamps.clear();
                for ic in &initial_clamps {
                    let mut nc = ic.clone();
                    nc.installed_at_segment = Some(boundary_seg);
                    nc.released_at_segment = None;
                    active_clamps.insert(nc.name.clone());
                    clamps.push(nc);
                }
                swap_cursor = 0;
            }
            continue;
        }
        if matches!(
            mv.kind.as_str(),
            "spindle" | "coolant" | "dwell" | "g69_cancel"
        ) {
            continue;
        }

        if mv.op_kind != "setup_end" {
            if let Some((prev_idx, ref prev_title, prev_line)) = last_step {
                if prev_idx != mv.step_index {
                    let after_seg = segments.len().saturating_sub(1);
                    step_snapshots.push(MillStepSnapshot {
                        step_index: prev_idx,
                        step_title: prev_title.clone(),
                        after_segment: after_seg,
                        heights_z_b64: encode_heights_b64(&heights),
                    });
                    if let (Some(vb), Some(frame)) = (vol_block.as_deref_mut(), vol_frame) {
                        if vol_dirty {
                            if !segments.is_empty() {
                                let jaw_spec = build_vise_jaw_clamp_spec(
                                    is_flat_vise,
                                    jaw_top_z,
                                    parallels_top_z,
                                    stock_min,
                                    stock_max,
                                    front_jaw_y_mm,
                                    rear_jaw_y_mm,
                                    initial_jaw_had_front,
                                    initial_jaw_had_rear,
                                );
                                let (_, split_audit) = vb.audit_and_prune_disconnected_scrap(
                                    &frame,
                                    &vol_outer_anchors,
                                    jaw_spec.as_ref(),
                                    true,
                                );
                                emit_workholding_split_diagnostics(
                                    sm,
                                    prev_idx,
                                    prev_title,
                                    prev_line,
                                    after_seg,
                                    cur_tool.as_deref(),
                                    jaw_spec.as_ref(),
                                    &split_audit,
                                    &mut reported_clamping_path_broken,
                                    &mut seen_warnings,
                                    all_collisions,
                                    &mut sim_warnings,
                                );
                            } else {
                                vb.prune_disconnected_scrap(&frame, &vol_outer_anchors);
                            }
                            vol_dirty = false;
                        }
                        flush_revolved_csg(
                            &mut revolved_csg,
                            &frame,
                            &mut pending_csg_events,
                            &mut pending_csg_cuts,
                            &mut step_vol_carved,
                            &mut step_had_cad_event,
                            &mut csg_unhandled,
                            stock_max[2],
                        );
                        let step_mesh = if !csg_unhandled {
                            revolved_csg
                                .as_deref()
                                .map(|csg| csg.to_setup_cad_mesh(&frame))
                                .unwrap_or_else(|| vb.extract_greedy_mesh(&frame))
                        } else {
                            vb.extract_greedy_mesh(&frame)
                        };
                        vol_step_meshes.push(crate::cad_csg3d::Mill5CadStepMesh {
                            step_index: prev_idx,
                            step_title: prev_title.clone(),
                            after_segment: after_seg,
                            mesh: step_mesh,
                        });
                    }
                }
            }
            let next_line = if mv.source_line > 0 {
                mv.source_line
            } else {
                last_step.as_ref().map(|s| s.2).unwrap_or(exp_setup.span.line)
            };
            last_step = Some((mv.step_index, mv.step_title.clone(), next_line));
        }

        let seg_idx = segments.len();

        if mv.kind == "pause" {
            let reason = mv.meta["reason"].as_str().map(str::to_string);
            let checkpoint: Option<SimCheckpoint> = mv
                .meta
                .get("checkpoint")
                .and_then(|v| serde_json::from_value(v.clone()).ok());

            if matches!(mv.op_kind.as_str(), "datum_pickup" | "locate_datum") && handoff_info.is_none() {
                locate_mv_meta = Some(mv.meta.clone());
                let checklist = mv
                    .meta
                    .get("checklist")
                    .and_then(|v| v.as_array())
                    .map(|arr| {
                        arr.iter()
                            .filter_map(|it| it.as_str().map(str::to_string))
                            .collect()
                    })
                    .unwrap_or_default();
                let mode = mv.meta["mode"].as_str().unwrap_or("manual").to_string();
                let wo = mv.meta["work_offset"]
                    .as_str()
                    .unwrap_or(&sm.work_offset)
                    .to_string();
                let from_d = mv.meta["from_datum"].as_str().unwrap_or("").to_string();
                handoff_info = Some(SetupHandoffInfo {
                    mode: mode.clone(),
                    work_offset: wo.clone(),
                    from_datum: from_d.clone(),
                    flip_note: mv.meta["flip_note"].as_str().unwrap_or("").to_string(),
                    manual_method: mv.meta["manual_method"].as_str().unwrap_or("").to_string(),
                    manual_note: mv.meta["manual_note"].as_str().unwrap_or("").to_string(),
                    checklist,
                });

                // Emit 3D datum markers for locate_datum / datum_pickup
                let xy_kind = mv.meta["xy_kind"].as_str().unwrap_or("bore");
                let rot_kind = mv.meta["rot_kind"].as_str().unwrap_or("");
                let dx_m = mv.meta["datum_x"].as_f64().unwrap_or(0.0);
                let dy_m = mv.meta["datum_y"].as_f64().unwrap_or(0.0);
                let ddia_m = mv.meta["datum_dia"].as_f64().unwrap_or(32.0);
                let dx2_m = mv.meta["datum_x2"].as_f64().unwrap_or(dx_m + 40.0);
                let dy2_m = mv.meta["datum_y2"].as_f64().unwrap_or(dy_m);
                let ddia2_m = mv.meta["datum_dia2"].as_f64().unwrap_or(ddia_m);
                let rect_w = mv.meta["rect_w"].as_f64().unwrap_or(40.0);
                let rect_h = mv.meta["rect_h"].as_f64().unwrap_or(30.0);
                let slot_axis = mv.meta["slot_axis"].as_str().unwrap_or("x");
                let datum_b = mv.meta["datum_b"].as_str().unwrap_or("");
                let two_feat = mv.meta["two_feature_mode"].as_bool().unwrap_or(false)
                    || matches!(xy_kind, "two_holes" | "two_bosses")
                    || matches!(rot_kind, "two_bores" | "two_bosses" | "two_features");
                let g68_act = mv.meta["g68_active"].as_bool().unwrap_or(false);

                if two_feat {
                    let lbl = if g68_act {
                        format!(
                            "{wo} G68 · {} -> {}",
                            if from_d.is_empty() { "Hole A" } else { &from_d },
                            if datum_b.is_empty() { "Hole B" } else { datum_b }
                        )
                    } else {
                        format!(
                            "{wo} θ · {} -> {}",
                            if from_d.is_empty() { "Hole A" } else { &from_d },
                            if datum_b.is_empty() { "Hole B" } else { datum_b }
                        )
                    };
                    datum_markers.push(SimDatumMarker {
                        kind: "two_hole_angle".into(),
                        label: lbl,
                        active_from_segment: seg_idx,
                        x: r2(dx_m),
                        y: r2(dy_m),
                        z: 0.0,
                        dia: Some(r2(ddia_m)),
                        dia2: Some(r2(ddia2_m)),
                        w: None,
                        h: None,
                        x2: Some(r2(dx2_m)),
                        y2: Some(r2(dy2_m)),
                        g68_active: g68_act,
                    });
                } else if xy_kind == "bore" {
                    datum_markers.push(SimDatumMarker {
                        kind: "bore".into(),
                        label: if from_d.is_empty() {
                            format!("{wo} XY Bore")
                        } else {
                            format!("{wo} XY · {from_d}")
                        },
                        active_from_segment: seg_idx,
                        x: r2(dx_m),
                        y: r2(dy_m),
                        z: 0.0,
                        dia: Some(r2(ddia_m)),
                        dia2: None,
                        w: None,
                        h: None,
                        x2: None,
                        y2: None,
                        g68_active: false,
                    });
                } else if xy_kind == "boss" {
                    datum_markers.push(SimDatumMarker {
                        kind: "boss".into(),
                        label: if from_d.is_empty() {
                            format!("{wo} XY Boss")
                        } else {
                            format!("{wo} XY · {from_d}")
                        },
                        active_from_segment: seg_idx,
                        x: r2(dx_m),
                        y: r2(dy_m),
                        z: 0.0,
                        dia: Some(r2(ddia_m)),
                        dia2: None,
                        w: None,
                        h: None,
                        x2: None,
                        y2: None,
                        g68_active: false,
                    });
                } else if matches!(xy_kind, "rect_web" | "rect_pocket") {
                    datum_markers.push(SimDatumMarker {
                        kind: xy_kind.into(),
                        label: format!(
                            "{wo} XY · {}",
                            if xy_kind == "rect_web" { "Rect Web" } else { "Rect Pocket" }
                        ),
                        active_from_segment: seg_idx,
                        x: r2(dx_m),
                        y: r2(dy_m),
                        z: 0.0,
                        dia: None,
                        dia2: None,
                        w: Some(r2(rect_w)),
                        h: Some(r2(rect_h)),
                        x2: None,
                        y2: None,
                        g68_active: false,
                    });
                } else if xy_kind == "arc_three_point" {
                    datum_markers.push(SimDatumMarker {
                        kind: "arc_three_point".into(),
                        label: format!("{wo} XY · 3-Pt Arc"),
                        active_from_segment: seg_idx,
                        x: r2(dx_m),
                        y: r2(dy_m),
                        z: 0.0,
                        dia: Some(r2(ddia_m)),
                        dia2: None,
                        w: None,
                        h: None,
                        x2: None,
                        y2: None,
                        g68_active: false,
                    });
                } else if xy_kind == "slot_center" {
                    let (sw, sh) = if slot_axis.eq_ignore_ascii_case("y") {
                        (rect_w, rect_h)
                    } else {
                        (rect_h, rect_w)
                    };
                    datum_markers.push(SimDatumMarker {
                        kind: "slot_center".into(),
                        label: format!("{wo} XY · Slot Center"),
                        active_from_segment: seg_idx,
                        x: r2(dx_m),
                        y: r2(dy_m),
                        z: 0.0,
                        dia: None,
                        dia2: None,
                        w: Some(r2(sw)),
                        h: Some(r2(sh)),
                        x2: None,
                        y2: None,
                        g68_active: false,
                    });
                } else if xy_kind == "corner" {
                    datum_markers.push(SimDatumMarker {
                        kind: "corner".into(),
                        label: format!("{wo} XY · Corner"),
                        active_from_segment: seg_idx,
                        x: r2(dx_m),
                        y: r2(dy_m),
                        z: 0.0,
                        dia: None,
                        dia2: None,
                        w: None,
                        h: None,
                        x2: None,
                        y2: None,
                        g68_active: false,
                    });
                } else if xy_kind == "vise_stop" {
                    uses_vise_stop = true;
                }

                if !two_feat && matches!(rot_kind, "edge_two_point" | "slot_angle") {
                    let edge_y = mv.meta["edge_y"].as_f64().unwrap_or(stock_min[1]);
                    let half_s = mv.meta["edge_span"].as_f64().unwrap_or(120.0) / 2.0;
                    let feat_lbl = if rot_kind == "slot_angle" { "Slot Wall" } else { "Rear Wall" };
                    datum_markers.push(SimDatumMarker {
                        kind: "edge_angle".into(),
                        label: if g68_act {
                            format!("{wo} G68 · 2-Pt {feat_lbl}")
                        } else {
                            format!("{wo} θ · Tram {feat_lbl}")
                        },
                        active_from_segment: seg_idx,
                        x: r2(-half_s),
                        y: r2(if rot_kind == "slot_angle" { dy_m } else { edge_y }),
                        z: 0.0,
                        dia: None,
                        dia2: None,
                        w: None,
                        h: None,
                        x2: Some(r2(half_s)),
                        y2: Some(r2(if rot_kind == "slot_angle" { dy_m } else { edge_y })),
                        g68_active: g68_act,
                    });
                }
            }

            if mv.op_kind == "reclamp" {
                if mv.meta["action"].as_str() == Some("reseat_on_finished_walls") {
                    reseat_at_segment = Some(seg_idx);
                }
                if mv.meta["uses_vise_stop"].as_bool().unwrap_or(false) {
                    uses_vise_stop = true;
                }
            }

            let mut released_names = Vec::new();
            if mv.op_kind == "clamp_swap" {
                let (rel_opt, inst_clamps, next_stage_opt) = swap_releases
                    .get(swap_cursor)
                    .cloned()
                    .unwrap_or((None, Vec::new(), None));
                swap_cursor += 1;
                if let Some(next_st) = next_stage_opt {
                    if let Some(last_rng) = stage_seg_ranges.last_mut() {
                        if last_rng.2.is_none() {
                            last_rng.2 = Some(seg_idx);
                        }
                    }
                    stage_seg_ranges.push((next_st.clone(), seg_idx, None));
                    current_stage_name = Some(next_st);
                }
                // Install new stage clamps FIRST (keeps workpiece locked on G54/G55)
                for mut nc in inst_clamps {
                    nc.installed_at_segment = Some(seg_idx);
                    active_clamps.insert(nc.name.clone());
                    clamps.push(nc);
                }
                match rel_opt {
                    Some(names) => {
                        for n in names {
                            let stud_name = format!("{n}_stud");
                            for target in [n, stud_name] {
                                if active_clamps.remove(&target) {
                                    released_names.push(target.clone());
                                    for c in &mut clamps {
                                        if c.name == target && c.released_at_segment.is_none() {
                                            c.released_at_segment = Some(seg_idx);
                                        }
                                    }
                                }
                            }
                        }
                    }
                    None => {
                        for c in &mut clamps {
                            if c.installed_at_segment == Some(seg_idx) {
                                continue;
                            }
                            if active_clamps.remove(&c.name) {
                                released_names.push(c.name.clone());
                                if c.released_at_segment.is_none() {
                                    c.released_at_segment = Some(seg_idx);
                                }
                            }
                        }
                    }
                }
            } else if mv.op_kind == "reclamp" {
                if let Some(arr) = mv.meta.get("release_clamps").and_then(|v| v.as_array()) {
                    for it in arr {
                        if let Some(n) = it.as_str() {
                            let stud_name = format!("{n}_stud");
                            for target in [n.to_string(), stud_name] {
                                if active_clamps.remove(&target) {
                                    released_names.push(target.clone());
                                    for c in &mut clamps {
                                        if c.name == target && c.released_at_segment.is_none() {
                                            c.released_at_segment = Some(seg_idx);
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
            if mv_already_done {
                continue;
            }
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
                from: [r2(cur_x), r2(cur_y), r2(cur_z)],
                to: [r2(cur_x), r2(cur_y), r2(cur_z)],
                from_dia: None,
                to_dia: None,
                collision: false,
                pause_reason: reason,
                released_clamps: released_names,
                checkpoint,
                tool_axis: None,
                from_tool_axis: None,
                rotary_deg: None,
                work_plane: None,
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

        if mv.kind == "optional_stop" {
            let reason = mv.meta["reason"]
                .as_str()
                .map(str::to_string)
                .or_else(|| Some("M01 optional stop".into()));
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
                from: [r2(cur_x), r2(cur_y), r2(cur_z)],
                to: [r2(cur_x), r2(cur_y), r2(cur_z)],
                from_dia: None,
                to_dia: None,
                collision: false,
                pause_reason: reason,
                released_clamps: Vec::new(),
                checkpoint: None,
                tool_axis: None,
                from_tool_axis: None,
                rotary_deg: None,
                work_plane: None,
                tailstock_state: None,
                tailstock_z: None,
                mode: Some("manual".into()),
                controller_code: Some("M01".into()),
                is_checkpoint: Some(true),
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
                from: [r2(cur_x), r2(cur_y), r2(cur_z)],
                to: [r2(cur_x), r2(cur_y), r2(cur_z)],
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

        if mv.kind == "inprocess_probe" {
            let is_probe = mv.meta["mode"].as_str() == Some("probe");
            let feat = mv.meta["feature"].as_str().unwrap_or("feature").to_ascii_uppercase();
            let contour = mv.meta["contour"].as_str().unwrap_or("").to_ascii_uppercase();
            let nom = mv.meta["nominal_mm"].as_f64().unwrap_or(0.0);
            let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.015);
            let reason = if is_probe {
                None
            } else {
                Some(format!(
                    "IN-PROCESS GAUGE CHECK: {feat} '{contour}' NOM {nom:.3}MM +/-{tol:.3}MM"
                ))
            };
            let (feed_mm_min, spindle_rpm, work_offset, active_g_code, retract_mode) =
                modals.take_for_segment(mv, seg_idx, false);
            segments.push(SimSegment {
                index: seg_idx,
                kind: if is_probe { "probe".into() } else { "pause".into() },
                setup_index: sm.index,
                step_index: mv.step_index,
                step_title: mv.step_title.clone(),
                op_kind: mv.op_kind.clone(),
                tool_name: cur_tool.clone(),
                source_line: mv.source_line,
                gcode_line: mv.gcode_line,
                from: [r2(cur_x), r2(cur_y), r2(cur_z)],
                to: [r2(cur_x), r2(cur_y), r2(cur_z)],
                from_dia: None,
                to_dia: None,
                collision: false,
                pause_reason: reason,
                released_clamps: Vec::new(),
                checkpoint: None,
                tool_axis: None,
                from_tool_axis: None,
                rotary_deg: None,
                work_plane: None,
                tailstock_state: None,
                tailstock_z: None,
                mode: Some(if is_probe { "probe".into() } else { "manual".into() }),
                controller_code: Some(if is_probe { "INPROCESS_PROBE".into() } else { "M00".into() }),
                is_checkpoint: if is_probe { None } else { Some(true) },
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

        if mv.kind == "inprocess_probe_end" {
            continue;
        }

        let tool_fields = cur_tool.as_deref().and_then(|n| prog.tools.get(n));
        let tool_dia = tool_fields
            .and_then(|tf| {
                q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter])
                    .or_else(|| q_val(tf.get("stylus_dia"), &[Dimension::Length, Dimension::Diameter]))
                    .or_else(|| q_val(tf.get("tip_dia"), &[Dimension::Length, Dimension::Diameter]))
                    // A tap given only `spec: "M6x1"` is a 6 mm tool, not the 10 mm fallback.
                    .or_else(|| {
                        tf.get("spec")
                            .and_then(EvalVal::as_str)
                            .and_then(crate::validator::parse_iso_metric)
                            .map(|(d, _)| d)
                    })
            })
            .unwrap_or(10.0);
        let eff_cut_dia = if tool_fields.and_then(|tf| tf.get("type")).and_then(EvalVal::as_str) == Some("center_drill") {
            tool_fields
                .and_then(|tf| q_val(tf.get("body_dia"), &[Dimension::Length, Dimension::Diameter]))
                .unwrap_or_else(|| (tool_dia * 2.5).max(tool_dia + 3.0))
                .max(tool_dia)
        } else {
            tool_dia
        };
        let tool_r = (eff_cut_dia / 2.0).max(0.5);
        let ball_center_shift = if mv.meta["length_ref"].as_str() == Some("ball_center")
            || tool_fields.is_some_and(|tf| {
                crate::validator::resolve_length_ref(tf) == crate::validator::MillLengthRef::BallCenter
            })
        {
            mv.meta["ball_center_shift_mm"].as_f64().unwrap_or_else(|| {
                let tt = tool_fields
                    .and_then(|tf| tf.get("type"))
                    .and_then(EvalVal::as_str)
                    .unwrap_or("");
                if tt == "ball_end_mill" {
                    tool_dia * 0.5
                } else if tt == "bull_nose_end_mill" {
                    tool_fields
                        .and_then(|tf| q_val(tf.get("tip_rad"), &[Dimension::Length]))
                        .unwrap_or(0.0)
                } else {
                    0.0
                }
            })
        } else {
            0.0
        };
        let next_x = mv.x.unwrap_or(cur_x);
        let next_y = mv.y.unwrap_or(cur_y);
        let next_z = mv.z.map(|z| z - ball_center_shift).unwrap_or(cur_z);
        let tip_shape = ToolTipShape::from_tool_fields(tool_fields, tool_r);
        let tool_flute = tool_fields.and_then(|tf| q_val(tf.get("flute_len"), &[Dimension::Length]));
        let tool_reach = tool_fields.and_then(|tf| {
            q_val(tf.get("reach"), &[Dimension::Length])
                .or_else(|| q_val(tf.get("max_depth"), &[Dimension::Length]))
        });

        let seg_kind = match mv.kind.as_str() {
            "rapid" => "rapid",
            "linear" => "cut",
            "arc_cw" => "arc_cw",
            "arc_ccw" => "arc_ccw",
            "cycle_drill" | "cycle_peck" | "cycle_tap" => "drill",
            "probe" => "probe",
            _ => continue,
        };

        let mut seg_hit = false;
        let mut push_collision = |code: &str, kind: &str, msg: String, cx: f64, cy: f64, cz: f64| {
            if mv_already_done {
                return;
            }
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
                    x: r2(cx),
                    y: r2(cy),
                    z: r2(cz),
                    dia: None,
                });
            }
        };

        let dist = ((next_x - cur_x).powi(2) + (next_y - cur_y).powi(2) + (next_z - cur_z).powi(2)).sqrt();
        let check_steps = ((dist / 1.5).ceil() as usize).clamp(1, 120);

        // 1. Check active clamp & vise jaw collisions (CNC-SIM02) — cutter, shank & toolholder
        let shank_r_opt = tool_fields
            .and_then(|tf| q_val(tf.get("shank_dia"), &[Dimension::Length, Dimension::Diameter]))
            .map(|d| d * 0.5);
        let holder_r_opt = tool_fields
            .and_then(|tf| q_val(tf.get("holder_dia"), &[Dimension::Length, Dimension::Diameter]))
            .map(|d| d * 0.5);
        let holder_stages = tool_fields
            .map(|tf| crate::validator::parse_tool_holder_stages(tf, tool_reach))
            .unwrap_or_default();
        let stock_holder_stages = tool_fields
            .map(|tf| extract_stock_holder_stages(tf, tool_reach))
            .unwrap_or_default();

        // Build sample points along the exact move (circular arc for arc_cw/arc_ccw, linear otherwise)
        let mut clamp_samples: Vec<(f64, f64, f64)> = Vec::with_capacity(check_steps + 1);
        if matches!(mv.kind.as_str(), "arc_cw" | "arc_ccw") && (mv.i.is_some() || mv.j.is_some()) {
            let cx_arc = cur_x + mv.i.unwrap_or(0.0);
            let cy_arc = cur_y + mv.j.unwrap_or(0.0);
            let r_arc = (cur_x - cx_arc).hypot(cur_y - cy_arc);
            let a0 = (cur_y - cy_arc).atan2(cur_x - cx_arc);
            let a1 = (next_y - cy_arc).atan2(next_x - cx_arc);
            let ccw = mv.kind == "arc_ccw";
            let tau = std::f64::consts::TAU;
            let mut sweep = a1 - a0;
            if ccw {
                while sweep <= 1e-6 {
                    sweep += tau;
                }
            } else {
                while sweep >= -1e-6 {
                    sweep -= tau;
                }
            }
            let arc_len = r_arc * sweep.abs();
            let arc_steps = ((arc_len / 1.5).ceil() as usize).clamp(4, 120);
            for s in 0..=arc_steps {
                let t = (s as f64) / (arc_steps as f64);
                let ang = a0 + sweep * t;
                clamp_samples.push((
                    cx_arc + r_arc * ang.cos(),
                    cy_arc + r_arc * ang.sin(),
                    cur_z + (next_z - cur_z) * t,
                ));
            }
        } else {
            for s in 0..=check_steps {
                let t = (s as f64) / (check_steps as f64);
                clamp_samples.push((
                    cur_x + (next_x - cur_x) * t,
                    cur_y + (next_y - cur_y) * t,
                    cur_z + (next_z - cur_z) * t,
                ));
            }
        }

        let mut clamp_hit = false;
        for &(sxp, syp, szp) in &clamp_samples {
            for c in &clamps {
                if !active_clamps.contains(&c.name) || c.released_at_segment.is_some() {
                    continue;
                }
                if szp < c.z_top - 0.05 {
                    let mut eff_r = tool_r;
                    let mut hit_part = "Tool";
                    if let (Some(sr), Some(fl)) = (shank_r_opt, tool_flute) {
                        if szp + fl < c.z_top - 0.05 && sr > eff_r {
                            eff_r = sr;
                            hit_part = "Tool shank";
                        }
                    }
                    if let (Some(hr), Some(rch)) = (holder_r_opt, tool_reach) {
                        if szp + rch < c.z_top - 0.05 && hr > eff_r {
                            eff_r = hr;
                            hit_part = "Tool holder";
                        }
                    }
                    for st in &holder_stages {
                        if szp + st.z_from_tip_mm < c.z_top - 0.05 && st.dia_mm * 0.5 > eff_r {
                            eff_r = st.dia_mm * 0.5;
                            hit_part = "Stepped tool holder";
                        }
                    }
                    if disk_hits_box(sxp, syp, (eff_r - 0.05).max(0.0), c) {
                        push_collision(
                            "CNC-SIM02",
                            "workholding_collision",
                            format!(
                                "{hit_part} '{}' at ({:.1}, {:.1}, {:.1})mm collides with active clamp '{}' (top Z={:.1}mm).",
                                cur_tool.as_deref().unwrap_or("tool"),
                                sxp,
                                syp,
                                szp,
                                c.name,
                                c.z_top
                            ),
                            sxp,
                            syp,
                            szp,
                        );
                        clamp_hit = true;
                        break;
                    }
                }
            }
            if !clamp_hit {
                for (sb_stage, sb) in &support_boxes {
                    if let Some(ref st_name) = sb_stage {
                        let active_now = current_stage_name
                            .as_deref()
                            .is_some_and(|cur| cur.trim().eq_ignore_ascii_case(st_name.trim()));
                        if !active_now {
                            continue;
                        }
                    }
                    if szp < sb.z_top - 0.05 && disk_hits_box(sxp, syp, (tool_r - 0.05).max(0.0), sb) {
                        push_collision(
                            "CNC-SIM02",
                            "workholding_collision",
                            format!(
                                "Tool '{}' at ({:.1}, {:.1}, {:.1})mm collides with under-part support '{}' (top Z={:.1}mm).",
                                cur_tool.as_deref().unwrap_or("tool"),
                                sxp,
                                syp,
                                szp,
                                sb.name,
                                sb.z_top
                            ),
                            sxp,
                            syp,
                            szp,
                        );
                        clamp_hit = true;
                        break;
                    }
                }
            }
            if clamp_hit {
                break;
            }
        }
        if matches!(mv.op_kind.as_str(), "profile_outside" | "face_mill")
            && !mv.meta["non_jaw_sides"].as_bool().unwrap_or(false)
        {
            if let Some(jtz) = jaw_top_z {
                if next_z <= jtz + 0.5 - 0.05 {
                    push_collision(
                        "CNC-SIM02",
                        "workholding_collision",
                        format!(
                            "{} with '{}' cuts to Z={:.2}mm, colliding with vise jaws at Z={:.2}mm.",
                            if mv.op_kind == "face_mill" { "Face mill" } else { "Outer profile" },
                            cur_tool.as_deref().unwrap_or("tool"),
                            next_z,
                            jtz
                        ),
                        next_x,
                        next_y,
                        next_z,
                    );
                }
            }
        }
        if is_flat_vise
            && matches!(
                mv.op_kind.as_str(),
                "pocket" | "rest_pocket" | "slot" | "profile_inside"
            )
        {
            if let Some(jtz) = jaw_top_z {
                let eff_front_y = front_jaw_y_mm.unwrap_or(stock_min[1]);
                let eff_rear_y = rear_jaw_y_mm.unwrap_or(stock_max[1]);
                let jaw_x_min = stock_min[0] - 5.0;
                let jaw_x_max = stock_max[0] + 5.0;
                let jaw_margin = 0.15;
                for &(sxp, syp, szp) in &clamp_samples {
                    if szp >= jtz - 0.05 {
                        continue;
                    }
                    let mut eff_r = tool_r;
                    let mut hit_part = "Tool";
                    if let (Some(sr), Some(fl)) = (shank_r_opt, tool_flute) {
                        if szp + fl < jtz - 0.05 && sr > eff_r {
                            eff_r = sr;
                            hit_part = "Tool shank";
                        }
                    }
                    if let (Some(hr), Some(rch)) = (holder_r_opt, tool_reach) {
                        if szp + rch < jtz - 0.05 && hr > eff_r {
                            eff_r = hr;
                            hit_part = "Tool holder";
                        }
                    }
                    for st in &holder_stages {
                        if szp + st.z_from_tip_mm < jtz - 0.05 && st.dia_mm * 0.5 > eff_r {
                            eff_r = st.dia_mm * 0.5;
                            hit_part = "Stepped tool holder";
                        }
                    }
                    let check_r = eff_r + jaw_margin;
                    if sxp + check_r <= jaw_x_min || sxp - check_r >= jaw_x_max {
                        continue;
                    }
                    let hits_front = syp - check_r < eff_front_y;
                    let hits_rear = syp + check_r > eff_rear_y;
                    if hits_front || hits_rear {
                        let jaw_side = if hits_front {
                            format!("front (-Y) vise jaw (Y={:.2}mm)", eff_front_y)
                        } else {
                            format!("rear (+Y) vise jaw (Y={:.2}mm)", eff_rear_y)
                        };
                        push_collision(
                            "CNC-SIM02",
                            "workholding_collision",
                            format!(
                                "{hit_part} '{}' ({}) at ({:.1}, {:.1}, {:.2})mm drops below jaw_top_z={:.2}mm and collides with {jaw_side}.",
                                cur_tool.as_deref().unwrap_or("tool"),
                                mv.op_kind,
                                sxp,
                                syp,
                                szp,
                                jtz
                            ),
                            sxp,
                            syp,
                            szp,
                        );
                        break;
                    }
                }
            }
        }

        // 2. Rapid into uncut stock (CNC-SIM01)
        if mv.kind == "rapid" {
            let xy_dist = ((next_x - cur_x).powi(2) + (next_y - cur_y).powi(2)).sqrt();
            let pure_upward_retract = xy_dist < 1e-4 && next_z > cur_z;
            if !pure_upward_retract {
                let check_r = (tool_r - cell_diag.max(0.75)).max(0.0);
                for s in 1..=check_steps {
                    let t = (s as f64) / (check_steps as f64);
                    let sxp = cur_x + (next_x - cur_x) * t;
                    let syp = cur_y + (next_y - cur_y) * t;
                    let szp = cur_z + (next_z - cur_z) * t;
                    if let Some(max_h) = max_height_under_disk(&heights, &bottom_z, stock_min, dx, dy, nx, ny, sxp, syp, check_r) {
                        if szp < max_h - 0.35 {
                            push_collision(
                                "CNC-SIM01",
                                "rapid_into_stock",
                                format!(
                                    "Rapid G00 move with '{}' collides with uncut stock at ({:.1}, {:.1}, {:.2})mm (stock top Z={:.2}mm).",
                                    cur_tool.as_deref().unwrap_or("tool"),
                                    sxp,
                                    syp,
                                    szp,
                                    max_h
                                ),
                                sxp,
                                syp,
                                szp,
                            );
                            break;
                        }
                    }
                    // Also verify stepped holder stages against live uncut stock walls on rapids
                    let mut rapid_holder_hit = false;
                    for st in &stock_holder_stages {
                        let stage_r = (st.dia_mm * 0.5 - 0.15).max(0.0);
                        if stage_r <= tool_r + 0.15 {
                            continue;
                        }
                        let stage_bot_z = szp + st.z_from_tip_mm;
                        if let Some(wall_top) = max_height_under_disk(
                            &heights,
                            &bottom_z,
                            stock_min,
                            dx,
                            dy,
                            nx,
                            ny,
                            sxp,
                            syp,
                            stage_r,
                        ) {
                            if wall_top > stage_bot_z + 0.35 {
                                push_collision(
                                    "CNC-SIM03",
                                    "shank_or_clearance_collision",
                                    format!(
                                        "Stepped tool holder collision during rapid: '{}' holder stage Ø{:.1}mm (Z+{:.1}mm from tip, bottom Z={:.2}mm) collides with uncut stock wall (top Z={:.2}mm) at ({:.1}, {:.1})mm.",
                                        cur_tool.as_deref().unwrap_or("tool"),
                                        st.dia_mm,
                                        st.z_from_tip_mm,
                                        stage_bot_z,
                                        wall_top,
                                        sxp,
                                        syp
                                    ),
                                    sxp,
                                    syp,
                                    szp,
                                );
                                rapid_holder_hit = true;
                                break;
                            }
                        }
                    }
                    if rapid_holder_hit {
                        break;
                    }
                }
            }
        } else if matches!(mv.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap") {
            let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(cur_z);
            let check_r = (tool_r - cell_diag.max(0.75)).max(0.0);
            if let Some(max_h) = max_height_under_disk(&heights, &bottom_z, stock_min, dx, dy, nx, ny, next_x, next_y, check_r) {
                if r_plane < max_h - 0.35 {
                    push_collision(
                        "CNC-SIM01",
                        "rapid_into_stock",
                        format!(
                            "Drill cycle R-plane (Z={:.2}mm) rapids into uncut stock (Z={:.2}mm) at ({:.1}, {:.1})mm.",
                            r_plane, max_h, next_x, next_y
                        ),
                        next_x,
                        next_y,
                        r_plane,
                    );
                }
            }
        }

        // 3. Cutting moves: check shank/reach (CNC-SIM03) and carve with true tool-tip shape
        if matches!(
            mv.kind.as_str(),
            "linear" | "arc_cw" | "arc_ccw" | "cycle_drill" | "cycle_peck" | "cycle_tap"
        ) {
            let tool_type_str = tool_fields
                .and_then(|tf| tf.get("type"))
                .and_then(EvalVal::as_str)
                .unwrap_or("");
            let is_tslot_tool = matches!(
                tool_type_str,
                "t_slot_cutter" | "keyseat_cutter" | "t_slot"
            );
            let is_indexable_face_tool = matches!(
                tool_type_str,
                "face_mill" | "shell_mill" | "fly_cutter"
            );
            let is_engrave_cut = mv.op_kind == "engrave" || tool_type_str == "engraver";
            let is_wall_mill = !is_tslot_tool
                && matches!(
                    mv.op_kind.as_str(),
                    "pocket" | "rest_pocket" | "profile_outside" | "profile_inside" | "slot" | "level_rough"
                );

            let check_points: [(f64, f64, f64); 2] = [
                (next_x, next_y, next_z),
                (0.5 * (cur_x + next_x), 0.5 * (cur_y + next_y), 0.5 * (cur_z + next_z)),
            ];
            let n_check = if matches!(mv.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap") {
                1
            } else {
                2
            };

            let neck_r_opt = tool_fields
                .and_then(|tf| q_val(tf.get("neck_dia"), &[Dimension::Length, Dimension::Diameter]))
                .map(|d| d * 0.5);
            // A physically relieved neck or reduced shank (`neck_dia` or `shank_dia <= dia - 0.1mm`)
            // clears vertical walls above `flute_len`; only `tool_reach` / holder stages limit depth.
            let has_relieved_neck = neck_r_opt
                .or(shank_r_opt)
                .is_some_and(|nr| nr > 0.0 && nr <= tool_r - 0.05);

            for &(cx, cy, cz) in &check_points[..n_check] {
                let flute_probe_r = if is_indexable_face_tool {
                    (tool_r - 1.0).max(1.0)
                } else {
                    tool_r + cell_diag
                };
                if let Some(local_top) = max_height_under_disk(&heights, &bottom_z, stock_min, dx, dy, nx, ny, cx, cy, flute_probe_r) {
                    let immersion = local_top - cz;
                    if is_wall_mill && !has_relieved_neck {
                        if let Some(fl) = tool_flute {
                            if immersion > fl + 0.25 {
                                push_collision(
                                    "CNC-SIM03",
                                    "shank_or_clearance_collision",
                                    format!(
                                        "Non-cutting shank collision: '{}' cut depth ({:.2}mm below local stock Z={:.2}mm) exceeds flute_len ({:.2}mm).",
                                        cur_tool.as_deref().unwrap_or("tool"),
                                        immersion,
                                        local_top,
                                        fl
                                    ),
                                    cx,
                                    cy,
                                    cz,
                                );
                                break;
                            }
                        }
                    }
                    if let Some(rc) = tool_reach {
                        if immersion > rc + 0.25 {
                            push_collision(
                                "CNC-SIM03",
                                "shank_or_clearance_collision",
                                format!(
                                    "Tool holder collision: '{}' cut depth ({:.2}mm) exceeds tool reach ({:.2}mm).",
                                    cur_tool.as_deref().unwrap_or("tool"),
                                    immersion,
                                    rc
                                ),
                                cx,
                                cy,
                                cz,
                            );
                            break;
                        }
                    }
                }
                // Check every stepped holder stage `(dia, z_from_tip)` against the live uncut stock walls
                let mut stepped_holder_hit = false;
                for st in &stock_holder_stages {
                    let stage_r = (st.dia_mm * 0.5 - 0.15).max(0.0);
                    if stage_r <= tool_r + 0.15 {
                        continue;
                    }
                    let stage_bot_z = cz + st.z_from_tip_mm;
                    if let Some(wall_top) = max_height_under_disk(
                        &heights,
                        &bottom_z,
                        stock_min,
                        dx,
                        dy,
                        nx,
                        ny,
                        cx,
                        cy,
                        stage_r,
                    ) {
                        if wall_top > stage_bot_z + 0.25 {
                            push_collision(
                                "CNC-SIM03",
                                "shank_or_clearance_collision",
                                format!(
                                    "Stepped tool holder collision: '{}' holder stage Ø{:.1}mm (Z+{:.1}mm from tip, bottom Z={:.2}mm) collides with uncut stock wall (top Z={:.2}mm) at ({:.1}, {:.1})mm.",
                                    cur_tool.as_deref().unwrap_or("tool"),
                                    st.dia_mm,
                                    st.z_from_tip_mm,
                                    stage_bot_z,
                                    wall_top,
                                    cx,
                                    cy
                                ),
                                cx,
                                cy,
                                cz,
                            );
                            stepped_holder_hit = true;
                            break;
                        }
                    }
                }
                if stepped_holder_hit {
                    break;
                }
            }

            // Analytical capsule/disk carving with true tool-tip profile
            let z_floor = stock_min[2];
            let vol_cut_tag =
                crate::volumetric_mill3::move_cut_tag(&mv.kind, &mv.op_kind, tool_type_str);
            let vol_cut_height = if is_tslot_tool || tool_type_str == "dovetail" {
                tool_fields
                    .and_then(|tf| {
                        q_val(tf.get("cut_width"), &[Dimension::Length])
                            .or_else(|| q_val(tf.get("thickness"), &[Dimension::Length]))
                            .or_else(|| q_val(tf.get("flute_len"), &[Dimension::Length]))
                    })
                    .or(tool_flute)
                    .unwrap_or(5.0)
            } else {
                let top_span = (stock_max[2] - cur_z.min(next_z) + 5.0).max(20.0);
                tool_reach.unwrap_or(top_span).max(top_span)
            };
            // For T-slot cutters, carve only the slim neck radius in the 2.5D heightfield so the
            // overhanging upper T-lips stay intact in 2.5D while `vol_block` carves the full
            // wide lower undercut cavity (`tool_r` x `vol_cut_height`) in 3D!
            let heightfield_r = if is_tslot_tool {
                tool_fields
                    .and_then(|tf| {
                        q_val(tf.get("neck_dia"), &[Dimension::Length, Dimension::Diameter])
                            .or_else(|| q_val(tf.get("shank_dia"), &[Dimension::Length, Dimension::Diameter]))
                    })
                    .map(|d| (d * 0.5).min(tool_r))
                    .unwrap_or(tool_r * 0.55)
            } else {
                tool_r
            };
            // For thin shallow engraving strokes, ensure heightfield tip radius covers at least
            // half a grid cell so continuous engraved letter grooves never alias/break up on coarse grids.
            let heightfield_tip_shape = if is_engrave_cut {
                let min_engrave_r = 0.5 * dx.max(dy);
                match tip_shape {
                    ToolTipShape::Cone { half_tan, tip_rad } => ToolTipShape::Cone {
                        half_tan,
                        tip_rad: tip_rad.max(min_engrave_r),
                    },
                    other => other,
                }
            } else {
                tip_shape
            };
            let mut move_carve_stats = CarveStats::default();
            let mut move_peak_ae = 0.0f64;
            let mut move_peak_ap = 0.0f64;
            let mut move_peak_one_sided = true;
            let mut move_peak_swept_area = f64::INFINITY;
            if matches!(mv.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap") {
                move_carve_stats = carve_shaped_disk(
                    &mut heights,
                    &bottom_z,
                    stock_min,
                    dx,
                    dy,
                    nx,
                    ny,
                    next_x,
                    next_y,
                    tool_r,
                    tip_shape,
                    next_z,
                    z_floor,
                );
                if let (Some(vb), Some(frame)) = (vol_block.as_deref_mut(), vol_frame) {
                    let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(cur_z);
                    vb.carve_disk(
                        &frame,
                        next_x,
                        next_y,
                        tool_r,
                        tip_shape,
                        next_z,
                        r_plane.max(stock_max[2] + 1.0),
                        vol_cut_tag,
                    );
                    vol_dirty = true;
                    step_vol_carved = true;
                    if revolved_csg.is_some() {
                        pending_csg_cuts.push(crate::cad_csg3d::Mill3SweptCut {
                            from_xy: [next_x, next_y],
                            to_xy: [next_x, next_y],
                            z_bottom: next_z,
                            tool_r,
                            tag: vol_cut_tag,
                        });
                    }
                }
            } else if matches!(mv.kind.as_str(), "arc_cw" | "arc_ccw") && (mv.i.is_some() || mv.j.is_some() || mv.r.is_some()) {
                let cw = mv.kind == "arc_cw";
                let same_xy = ((next_x - cur_x).powi(2) + (next_y - cur_y).powi(2)).sqrt() < 1e-4;
                let (acx, acy, hr, a0, sweep) = if mv.i.is_some() || mv.j.is_some() {
                    let cx_a = cur_x + mv.i.unwrap_or(0.0);
                    let cy_a = cur_y + mv.j.unwrap_or(0.0);
                    let r_a = ((cur_x - cx_a).powi(2) + (cur_y - cy_a).powi(2)).sqrt();
                    let s0 = (cur_y - cy_a).atan2(cur_x - cx_a);
                    let sw = if same_xy {
                        if cw { -2.0 * std::f64::consts::PI } else { 2.0 * std::f64::consts::PI }
                    } else {
                        let s1 = (next_y - cy_a).atan2(next_x - cx_a);
                        let mut d = s1 - s0;
                        if cw {
                            while d >= 0.0 { d -= 2.0 * std::f64::consts::PI; }
                        } else {
                            while d <= 0.0 { d += 2.0 * std::f64::consts::PI; }
                        }
                        d
                    };
                    (cx_a, cy_a, r_a, s0, sw)
                } else {
                    let r_raw = mv.r.unwrap_or(1.0);
                    let r_abs = r_raw.abs();
                    let dx_a = next_x - cur_x;
                    let dy_a = next_y - cur_y;
                    let chord = (dx_a * dx_a + dy_a * dy_a).sqrt().max(1e-6);
                    let r_eff = r_abs.max(chord * 0.5);
                    let h = (r_eff * r_eff - 0.25 * chord * chord).max(0.0).sqrt();
                    let left_c = (!cw && r_raw > 0.0) || (cw && r_raw < 0.0);
                    let sign = if left_c { 1.0 } else { -1.0 };
                    let cx_a = 0.5 * (cur_x + next_x) - sign * (dy_a / chord) * h;
                    let cy_a = 0.5 * (cur_y + next_y) + sign * (dx_a / chord) * h;
                    let s0 = (cur_y - cy_a).atan2(cur_x - cx_a);
                    let s1 = (next_y - cy_a).atan2(next_x - cx_a);
                    let mut d = s1 - s0;
                    if cw {
                        while d >= 0.0 { d -= 2.0 * std::f64::consts::PI; }
                    } else {
                        while d <= 0.0 { d += 2.0 * std::f64::consts::PI; }
                    }
                    (cx_a, cy_a, r_eff, s0, d)
                };
                let segs = ((sweep.abs() * hr / 1.5).ceil() as usize).clamp(6, 32);
                let mut px = cur_x;
                let mut py = cur_y;
                let mut pz = cur_z;
                let mut arc_peak_ae_ap = 0.0f64;
                for k in 1..=segs {
                    let frac = (k as f64) / (segs as f64);
                    let (nx_p, ny_p, nz_p) = if k == segs && !same_xy {
                        (next_x, next_y, next_z)
                    } else {
                        let ang = a0 + sweep * frac;
                        (acx + hr * ang.cos(), acy + hr * ang.sin(), cur_z + (next_z - cur_z) * frac)
                    };
                    let sub_st = carve_shaped_capsule(
                        &mut heights,
                        &bottom_z,
                        stock_min,
                        dx,
                        dy,
                        nx,
                        ny,
                        px,
                        py,
                        pz,
                        nx_p,
                        ny_p,
                        nz_p,
                        heightfield_r,
                        heightfield_tip_shape,
                        z_floor,
                    );
                    let sub_ae = sub_st.actual_ae_mm(heightfield_r);
                    let sub_ap = sub_st.max_ap_mm;
                    let sub_len = (nx_p - px).hypot(ny_p - py);
                    let outer_scale = ((hr + heightfield_r) / hr.max(0.5)).clamp(1.0, 4.0);
                    let sub_swept_area = if sub_len > 0.15 {
                        sub_st.removed_vol_mm3 / (sub_len * outer_scale)
                    } else {
                        sub_ae * sub_ap
                    };
                    let sub_prod = (sub_ae * sub_ap).min(sub_swept_area);
                    if sub_prod > arc_peak_ae_ap {
                        arc_peak_ae_ap = sub_prod;
                        move_peak_ae = sub_ae;
                        move_peak_ap = sub_ap;
                        move_peak_one_sided =
                            sub_st.is_one_sided_crescent(heightfield_r, dx.max(dy));
                        move_peak_swept_area = sub_swept_area;
                    }
                    move_carve_stats.merge(&sub_st);
                    if let (Some(vb), Some(frame)) = (vol_block.as_deref_mut(), vol_frame) {
                        vb.carve_capsule(
                            &frame,
                            px,
                            py,
                            pz,
                            nx_p,
                            ny_p,
                            nz_p,
                            tool_r,
                            tip_shape,
                            vol_cut_height,
                            vol_cut_tag,
                        );
                        vol_dirty = true;
                        if sub_ap > 0.05 {
                            step_vol_carved = true;
                            if revolved_csg.is_some() {
                                pending_csg_cuts.push(crate::cad_csg3d::Mill3SweptCut {
                                    from_xy: [px, py],
                                    to_xy: [nx_p, ny_p],
                                    z_bottom: pz.min(nz_p),
                                    tool_r,
                                    tag: vol_cut_tag,
                                });
                            }
                        }
                    }
                    px = nx_p;
                    py = ny_p;
                    pz = nz_p;
                }
                if has_breakthrough {
                    apply_breakthrough_bbox(
                        &mut heights,
                        &breakthrough_z,
                        stock_min,
                        dx,
                        dy,
                        nx,
                        ny,
                        acx - hr - tool_r,
                        acx + hr + tool_r,
                        acy - hr - tool_r,
                        acy + hr + tool_r,
                        z_floor,
                    );
                }
            } else {
                let st = carve_shaped_capsule(
                    &mut heights,
                    &bottom_z,
                    stock_min,
                    dx,
                    dy,
                    nx,
                    ny,
                    cur_x,
                    cur_y,
                    cur_z,
                    next_x,
                    next_y,
                    next_z,
                    heightfield_r,
                    heightfield_tip_shape,
                    z_floor,
                );
                move_peak_ae = st.actual_ae_mm(heightfield_r);
                move_peak_ap = st.max_ap_mm;
                move_peak_one_sided = st.is_one_sided_crescent(heightfield_r, dx.max(dy));
                let lin_dx = next_x - cur_x;
                let lin_dy = next_y - cur_y;
                let lin_xy = lin_dx.hypot(lin_dy);
                if lin_xy > 0.15 {
                    let ux = lin_dx / lin_xy;
                    let uy = lin_dy / lin_xy;
                    let dtheta = prev_xy_dir
                        .map(|(px_u, py_u)| (px_u * ux + py_u * uy).clamp(-1.0, 1.0).acos())
                        .unwrap_or(0.0);
                    let ds_outer = lin_xy + heightfield_r * dtheta.min(1.2) + 0.25 * dx.max(dy);
                    move_peak_swept_area = st.removed_vol_mm3 / ds_outer;
                }
                move_carve_stats = st;
                if let (Some(vb), Some(frame)) = (vol_block.as_deref_mut(), vol_frame) {
                    vb.carve_capsule(
                        &frame,
                        cur_x,
                        cur_y,
                        cur_z,
                        next_x,
                        next_y,
                        next_z,
                        tool_r,
                        tip_shape,
                        vol_cut_height,
                        vol_cut_tag,
                    );
                    vol_dirty = true;
                    if move_peak_ap > 0.05 {
                        step_vol_carved = true;
                        if revolved_csg.is_some() {
                            pending_csg_cuts.push(crate::cad_csg3d::Mill3SweptCut {
                                from_xy: [cur_x, cur_y],
                                to_xy: [next_x, next_y],
                                z_bottom: cur_z.min(next_z),
                                tool_r,
                                tag: vol_cut_tag,
                            });
                        }
                    }
                }
                if has_breakthrough {
                    apply_breakthrough_bbox(
                        &mut heights,
                        &breakthrough_z,
                        stock_min,
                        dx,
                        dy,
                        nx,
                        ny,
                        cur_x.min(next_x) - tool_r,
                        cur_x.max(next_x) + tool_r,
                        cur_y.min(next_y) - tool_r,
                        cur_y.max(next_y) + tool_r,
                        z_floor,
                    );
                }
            }
            if has_breakthrough && matches!(mv.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap") {
                apply_breakthrough_bbox(
                    &mut heights,
                    &breakthrough_z,
                    stock_min,
                    dx,
                    dy,
                    nx,
                    ny,
                    next_x - tool_r,
                    next_x + tool_r,
                    next_y - tool_r,
                    next_y + tool_r,
                    z_floor,
                );
            }

            // 3b. Inline Voxel Cutting Physics (CNC-SIM04: Illegal Axial Plunge)
            if mv.kind == "linear"
                && !matches!(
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
                let xy_d2 = (next_x - cur_x).powi(2) + (next_y - cur_y).powi(2);
                let dz_mv = next_z - cur_z;
                if xy_d2 < 0.05 * 0.05 && dz_mv < -0.15 {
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
                                "face_mill"
                                    | "t_slot_cutter"
                                    | "keyseat_cutter"
                                    | "t_slot"
                                    | "chamfer_mill"
                            ),
                        };
                    if is_non_cc {
                        let min_plunge_depth = if tool_type_str == "chamfer_mill" {
                            0.50
                        } else {
                            0.15
                        };
                        let requires_core_solid = !matches!(
                            tool_type_str,
                            "face_mill" | "t_slot_cutter" | "keyseat_cutter" | "t_slot"
                        );
                        let min_vol = if tool_type_str == "chamfer_mill" {
                            1.0
                        } else {
                            0.05
                        };
                        // Edge-break chamfer lead-in plunges in open air beside the edge, only grazing the bevel flank;
                        // for chamfer_mill require solid material directly under the exact tool-center axis cell.
                        let is_edge_break_chamfer =
                            mv.op_kind == "edge_break" && tool_type_str == "chamfer_mill";
                        let core_ok = if tool_type_str == "chamfer_mill" {
                            move_carve_stats.center_cell_solid
                        } else {
                            !requires_core_solid || move_carve_stats.plunge_core_solid_cells > 0
                        };
                        if !is_edge_break_chamfer
                            && core_ok
                            && move_carve_stats.plunge_solid_cells > 0
                            && move_carve_stats.removed_vol_mm3 > min_vol
                            && move_carve_stats.max_plunge_overcut_mm > min_plunge_depth
                        {
                            push_collision(
                                "CNC-SIM04",
                                "illegal_axial_plunge",
                                format!(
                                    "Illegal vertical axial plunge into uncut solid stock: non-center-cutting {} '{}' plunged {:.2}mm into solid material (removed {:.1}mm³) at ({:.1}, {:.1}, {:.2})mm.",
                                    if tool_type_str.is_empty() { "tool" } else { tool_type_str },
                                    cur_tool.as_deref().unwrap_or("tool"),
                                    move_carve_stats.max_plunge_overcut_mm,
                                    move_carve_stats.removed_vol_mm3,
                                    next_x,
                                    next_y,
                                    next_z
                                ),
                                next_x,
                                next_y,
                                next_z,
                            );
                        }
                    }
                }
            }

            // 3c. Inline Voxel Cutting Physics (CNC-SIM05: Unplanned Engagement Spike)
            if matches!(mv.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
                && move_carve_stats.cells_cut >= 3
                && (next_z - cur_z).abs() <= 0.05
                && !matches!(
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
                let xy_len = (next_x - cur_x).hypot(next_y - cur_y);
                let is_arc_mv = matches!(mv.kind.as_str(), "arc_cw" | "arc_ccw");
                if is_arc_mv || xy_len > 0.5 {
                    let z_key = (next_z * 10.0).round() as i32;
                    let cut_cnt = z_level_cut_counts
                        .entry((mv.step_index, mv.source_line, z_key))
                        .or_insert(0);
                    let prior_cuts_at_z = *cut_cnt;
                    *cut_cnt += 1;

                    let planned_opt = planned_eng_maps.lookup(
                        mv.step_index,
                        mv.source_line,
                        cur_tool.as_deref().or(mv.tool_name.as_deref()),
                        &mv.op_kind,
                    );

                    if let Some(planned) = planned_opt {
                        let actual_ap = move_peak_ap.max(move_carve_stats.max_ap_mm);
                        let actual_ae = move_peak_ae;
                        let cell_xy = dx.max(dy);
                        // Heightfield `actual_ae` (`max_perp - min_perp`) is quantized to discrete
                        // cell centers spaced `cell_xy` apart, and on low-ae trochoidal peel arcs
                        // (`planned.ae <= 25% D`) the thin outer crescent chord projects up to ~32% D
                        // perpendicular to the chord without crossing the cutter centerline apex.
                        let is_nominal_z = actual_ap <= planned.ap_mm * 1.20 + 0.15;
                        let low_ae_troch_chord_cap = if is_nominal_z
                            && !planned.allows_opening_slot
                            && move_peak_one_sided
                            && matches!(mv.op_kind.as_str(), "pocket" | "adaptive")
                            && planned.ae_mm <= tool_r * 0.50 + 1e-6
                        {
                            tool_r + cell_xy // strictly one-sided peripheral crescent (<= R + 1 voxel quantization cell; never 2-sided slotting)
                        } else {
                            0.0
                        };
                        let ae_tol_ceiling = (planned.ae_mm + cell_xy * 0.85).max(low_ae_troch_chord_cap);
                        let ae_for_spike = if actual_ae <= ae_tol_ceiling {
                            actual_ae.min(planned.ae_mm)
                        } else {
                            (actual_ae - cell_xy * 0.5).max(0.0)
                        };
                        let planned_area = (planned.ae_mm * planned.ap_mm).max(0.1);
                        let actual_area = (actual_ae * actual_ap).min(move_peak_swept_area);
                        let spike_area = (ae_for_spike * actual_ap).min(move_peak_swept_area);

                        // Roughing ops (pocket/face_mill/adaptive/level_rough/rest_pocket) intentionally take
                        // full-width opening slots or pass-1 entries at nominal axial depth (`ap <= 1.2 * planned_ap`).
                        // Skip those nominal-depth opening slots while catching ANY unplanned axial/step/ridge
                        // overload (`ap > 1.2 * planned_ap + 0.15`) or radial overload on non-slot finish passes.
                        let is_nominal_opening_slot = planned.allows_opening_slot
                            && actual_ap <= planned.ap_mm * 1.20 + 0.15;
                        let _ = prior_cuts_at_z;

                        // Short nominal-Z concentric step-over transitions (`xy_len <= step_over`,
                        // `<= 0.45 * tool_r`, starting from an already-cleared `cur_z == next_z` disk,
                        // e.g. `emit_spiral_circle_opening` stepping outward by `ae` at derated feed)
                        // penetrate at most `xy_len <= planned.ae_mm` radially into the bore wall even
                        // though the curved crescent chord projects wider perpendicular to the step.
                        let is_radial_stepover_link = !is_arc_mv
                            && is_nominal_z
                            && xy_len <= (planned.ae_mm * 1.15 + 0.10).min(tool_r * 0.45);

                        let area_spike = !is_nominal_opening_slot
                            && !is_radial_stepover_link
                            && actual_ap > 0.35
                            && actual_ae > 0.5
                            && spike_area > 1.6 * planned_area;

                        if area_spike && !mv_already_done {
                            let warn_key = (
                                mv.step_index,
                                mv.source_line,
                                format!(
                                    "CNC-SIM05:{}:{}",
                                    cur_tool.as_deref().unwrap_or(""),
                                    mv.op_kind
                                ),
                            );
                            if seen_warnings.insert(warn_key) {
                                let ratio = actual_area / planned_area;
                                sim_warnings.push(SimCollision {
                                    code: "CNC-SIM05".into(),
                                    kind: "unplanned_engagement_spike".into(),
                                    message: format!(
                                        "Unplanned cutting engagement spike ({:.2}× planned): '{}' saw actual ae={:.2}mm × ap={:.2}mm ({:.2}mm²) vs planned ae={:.2}mm × ap={:.2}mm ({:.2}mm²) at ({:.1}, {:.1}, {:.2})mm.",
                                        ratio,
                                        cur_tool.as_deref().unwrap_or("tool"),
                                        actual_ae,
                                        actual_ap,
                                        actual_area,
                                        planned.ae_mm,
                                        planned.ap_mm,
                                        planned_area,
                                        next_x,
                                        next_y,
                                        next_z
                                    ),
                                    setup_index: sm.index,
                                    setup_title: sm.title.clone(),
                                    step_index: mv.step_index,
                                    step_title: mv.step_title.clone(),
                                    move_index: seg_idx,
                                    source_line: mv.source_line,
                                    tool_name: cur_tool.clone(),
                                    x: r2(next_x),
                                    y: r2(next_y),
                                    z: r2(next_z),
                                    dia: None,
                                });
                            }
                        }
                    }
                }
            }
        }

        let (from_pt, to_pt) = if matches!(mv.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap") {
            let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(cur_z);
            ([r2(next_x), r2(next_y), r2(r_plane)], [r2(next_x), r2(next_y), r2(next_z)])
        } else {
            ([r2(cur_x), r2(cur_y), r2(cur_z)], [r2(next_x), r2(next_y), r2(next_z)])
        };

        if let Some(raw_ev) = mv.meta.get("cad_event") {
            let ev_seg_idx = if mv_already_done { 0 } else { seg_idx };
            if let Some(ev) = decode_cad_event(raw_ev, ev_seg_idx, tool_r) {
                if let CadMillEvent::OuterProfile {
                    ref contour,
                    z_top,
                    z_bottom,
                    wall_alw,
                    ..
                } = ev
                {
                    if let (Some(vb), Some(frame)) = (vol_block.as_deref_mut(), vol_frame) {
                        let z_hi = if z_top >= stock_max[2] - 0.1 {
                            stock_max[2] + 1.0
                        } else {
                            z_top
                        };
                        let cleared = vb.clip_outer_profile(
                            &frame,
                            contour,
                            wall_alw,
                            z_bottom,
                            z_hi,
                            crate::cad_csg3d::TAG_MACHINED,
                        );
                        if cleared > 0 {
                            vol_dirty = true;
                        }
                        if let Some((ax, ay)) = cad_contour_interior_point(contour) {
                            let z_mid = 0.5 * (z_bottom.max(stock_min[2]) + z_top.min(stock_max[2]));
                            vol_outer_anchors.push([ax, ay, z_mid]);
                            let z_low = (z_bottom.max(stock_min[2]) + 1.0).min(z_top.min(stock_max[2]));
                            vol_outer_anchors.push([ax, ay, z_low]);
                        }
                    }
                }
                if revolved_csg.is_some() {
                    step_had_cad_event = true;
                    pending_csg_events.push(ev.clone());
                }
                cad_events.push(ev);
            }
        }

        if mv_already_done {
            saw_already_done_precarve = true;
        } else {
            let mill_arc = compute_mill3_arc_geom(mv, cur_x, cur_y, cur_z, next_x, next_y);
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
                from: from_pt,
                to: to_pt,
                from_dia: None,
                to_dia: None,
                collision: seg_hit,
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
        }

        let step_dx = next_x - cur_x;
        let step_dy = next_y - cur_y;
        let step_xy = step_dx.hypot(step_dy);
        if mv.kind == "rapid" {
            prev_xy_dir = None;
        } else if step_xy > 0.05 {
            if matches!(mv.kind.as_str(), "arc_cw" | "arc_ccw")
                && (mv.i.is_some() || mv.j.is_some())
            {
                let cx_a = cur_x + mv.i.unwrap_or(0.0);
                let cy_a = cur_y + mv.j.unwrap_or(0.0);
                let rx = next_x - cx_a;
                let ry = next_y - cy_a;
                let rl = rx.hypot(ry);
                if rl > 1e-4 {
                    prev_xy_dir = if mv.kind == "arc_cw" {
                        Some((ry / rl, -rx / rl))
                    } else {
                        Some((-ry / rl, rx / rl))
                    };
                }
            } else {
                prev_xy_dir = Some((step_dx / step_xy, step_dy / step_xy));
            }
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

    let final_z_b64 = encode_heights_b64(&heights);
    if saw_already_done_precarve && !synced_initial_after_precarve {
        initial_z_b64 = final_z_b64.clone();
        if let (Some(vb), Some(frame)) = (vol_block.as_deref_mut(), vol_frame) {
            if vol_dirty {
                vb.prune_disconnected_scrap(&frame, &vol_outer_anchors);
                vol_dirty = false;
            }
            flush_revolved_csg(
                &mut revolved_csg,
                &frame,
                &mut pending_csg_events,
                &mut pending_csg_cuts,
                &mut step_vol_carved,
                &mut step_had_cad_event,
                &mut csg_unhandled,
                stock_max[2],
            );
            vol_initial_mesh = Some(if !csg_unhandled {
                revolved_csg
                    .as_deref()
                    .map(|csg| csg.to_setup_cad_mesh(&frame))
                    .unwrap_or_else(|| vb.extract_greedy_mesh(&frame))
            } else {
                vb.extract_greedy_mesh(&frame)
            });
            vol_initial_grid = Some(vb.snapshot_query(frame));
        }
        let re_audit = run_initial_workholding_audit(
            vol_initial_grid.as_ref(),
            &heights,
            &bottom_z,
            all_collisions,
            &mut sim_warnings,
        );
        front_jaw_y_mm = re_audit.front_jaw_y_mm;
        rear_jaw_y_mm = re_audit.rear_jaw_y_mm;
        front_parallel_y_mm = re_audit.front_parallel_y_mm;
        rear_parallel_y_mm = re_audit.rear_parallel_y_mm;
        initial_jaw_had_front = re_audit.had_front_contact;
        initial_jaw_had_rear = re_audit.had_rear_contact;
    }
    let final_step_info = last_step.clone();
    if let Some((prev_idx, prev_title, _)) = last_step {
        step_snapshots.push(MillStepSnapshot {
            step_index: prev_idx,
            step_title: prev_title,
            after_segment: segments.len().saturating_sub(1),
            heights_z_b64: final_z_b64.clone(),
        });
    }

    faced_by_face[face_idx] += face_removed_this_setup;
    let volumetric_mesh = if let (Some(vb), Some(frame), Some(init_mesh)) =
        (vol_block.as_deref_mut(), vol_frame, vol_initial_mesh)
    {
        if vol_dirty {
            if !segments.is_empty() {
                let (step_idx, step_title, step_line) = final_step_info
                    .unwrap_or_else(|| (0, "Final Step".to_string(), exp_setup.span.line));
                let jaw_spec = build_vise_jaw_clamp_spec(
                    is_flat_vise,
                    jaw_top_z,
                    parallels_top_z,
                    stock_min,
                    stock_max,
                    front_jaw_y_mm,
                    rear_jaw_y_mm,
                    initial_jaw_had_front,
                    initial_jaw_had_rear,
                );
                let (_, split_audit) = vb.audit_and_prune_disconnected_scrap(
                    &frame,
                    &vol_outer_anchors,
                    jaw_spec.as_ref(),
                    true,
                );
                emit_workholding_split_diagnostics(
                    sm,
                    step_idx,
                    &step_title,
                    step_line,
                    segments.len().saturating_sub(1),
                    cur_tool.as_deref(),
                    jaw_spec.as_ref(),
                    &split_audit,
                    &mut reported_clamping_path_broken,
                    &mut seen_warnings,
                    all_collisions,
                    &mut sim_warnings,
                );
            } else {
                vb.prune_disconnected_scrap(&frame, &vol_outer_anchors);
            }
        }
        flush_revolved_csg(
            &mut revolved_csg,
            &frame,
            &mut pending_csg_events,
            &mut pending_csg_cuts,
            &mut step_vol_carved,
            &mut step_had_cad_event,
            &mut csg_unhandled,
            stock_max[2],
        );
        let final_mesh = if !csg_unhandled {
            revolved_csg
                .as_deref()
                .map(|csg| csg.to_setup_cad_mesh(&frame))
                .unwrap_or_else(|| vb.extract_greedy_mesh(&frame))
        } else {
            vb.extract_greedy_mesh(&frame)
        };
        let final_grid = vb.snapshot_query(frame);
        Some(crate::volumetric_mill3::MillVolumetricMesh {
            nx: vb.dims[frame.canon_axis[0]],
            ny: vb.dims[frame.canon_axis[1]],
            nz: vb.dims[frame.canon_axis[2]],
            stock_min: [
                r2(frame.sx_center - frame.local_raw_dims[0] * 0.5),
                r2(frame.sy_center - frame.local_raw_dims[1] * 0.5),
                r2(frame.sz_center - frame.local_raw_dims[2] * 0.5),
            ],
            stock_max: [
                r2(frame.sx_center + frame.local_raw_dims[0] * 0.5),
                r2(frame.sy_center + frame.local_raw_dims[1] * 0.5),
                r2(frame.sz_center + frame.local_raw_dims[2] * 0.5),
            ],
            initial_mesh: init_mesh,
            step_meshes: vol_step_meshes,
            final_mesh,
            initial_grid: vol_initial_grid,
            final_grid: Some(final_grid),
        })
    } else {
        None
    };

    let is_cyl_x = prog
        .stock
        .get("orientation")
        .and_then(EvalVal::as_str)
        .is_some_and(|o| o == "spindle_axis_along_x");
    let mut inherited_outer = inherited_outer;
    let stock_poly_for_cad = if active_revolved.is_none() {
        extract_stock_polygon(prog)
    } else {
        None
    };
    let (cad_stock_form, cad_stock_dia) = if let Some(rev) = active_revolved {
        ("revolved".to_string(), Some(r2(rev.max_od_mm)))
    } else if is_cyl_x {
        let dia = q_val(
            exp_setup.workholding.get("clamp_on_dia"),
            &[Dimension::Length, Dimension::Diameter],
        )
        .unwrap_or_else(|| (stock_max[1] - stock_min[1]).abs());
        ("cylinder_x".to_string(), Some(r2(dia)))
    } else if let Some(ref spoly) = stock_poly_for_cad {
        if inherited_outer.is_none() && spoly.len() >= 3 {
            let pts: Vec<[f64; 2]> = spoly
                .iter()
                .map(|&(px, py)| [r2(px + datum_shift[0]), r2(py + datum_shift[1])])
                .collect();
            inherited_outer = Some(CadContour2D::Polygon { pts });
        }
        ("polygon".to_string(), None)
    } else {
        ("block".to_string(), None)
    };

    // Single-pass part-vs-target dimensional audit over the final simulated mill heightfield
    let dimensional_audit = run_mill_dimensional_audit(
        prog,
        exp_setup,
        sm,
        &heights,
        &bottom_z,
        &initial_void,
        stock_min,
        stock_max,
        dx,
        dy,
        nx,
        ny,
        datum_shift,
        &clamps,
        &segments,
        stage_initial_surface.as_ref(),
        inherited_outer.as_ref(),
        &inherited_through_holes,
        &inherited_through_pockets,
        &inherited_bottom_pockets,
    );

    // Summarize finished geometry of this setup for downstream setups (merging inherited features
    // cumulatively so 3+ setup chains Op 1 -> Op 2 -> Op 3 preserve Op 1 features!)
    let fin_geom = summarize_finished_mill_geom(
        stock_max[2],
        &cad_events,
        &inherited_outers,
        inherited_same_side,
        &inherited_bottom_pockets,
        &inherited_through_pockets,
        &inherited_through_holes,
        &inherited_blind_holes,
        exp_setup.orientation.clone(),
        setup_rot,
        stock_min,
        stock_max,
        raw_stock_center,
        nx,
        ny,
        heights,
        bottom_z,
        datum_shift,
    );

    // Derive 3D fixture geometry (Plan 1 vise stop, Plan 2 toe clamps, Plan 4 subplate + pins, Plan 5 soft jaws)
    let vise_stop_x_mm = if let Some(vsx) = q_val(exp_setup.workholding.get("vise_stop_x"), &[Dimension::Length]) {
        Some(r2(vsx + datum_shift[0]))
    } else if uses_vise_stop || reseat_at_segment.is_some() {
        let left_x = match inherited_outer.as_ref() {
            Some(CadContour2D::Rect { cx, w, .. }) => cx - w / 2.0,
            _ => stock_min[0],
        };
        Some(r2(left_x))
    } else {
        None
    };

    if datum_frame.is_corner() || datum_frame.is_rough_visual() {
        let lbl = if datum_frame.is_rough_visual() {
            format!(
                "{} Rough Visual {} (±{:.1}mm)",
                sm.work_offset,
                datum_frame.short_corner_label(),
                datum_frame.visual_margin_mm
            )
        } else {
            format!("{} Corner · {}", sm.work_offset, datum_frame.short_corner_label())
        };
        datum_markers.push(SimDatumMarker {
            kind: if datum_frame.is_rough_visual() {
                "rough_visual_corner".into()
            } else {
                "corner_datum".into()
            },
            label: lbl,
            active_from_segment: 0,
            x: 0.0,
            y: 0.0,
            z: r2(stock_max[2]),
            dia: if datum_frame.is_rough_visual() {
                Some(r2(datum_frame.visual_margin_mm * 2.0))
            } else {
                None
            },
            dia2: None,
            w: None,
            h: None,
            x2: None,
            y2: None,
            g68_active: false,
        });
    }

    if let Some(vsx) = vise_stop_x_mm {
        let active_from = reseat_at_segment.unwrap_or(0);
        datum_markers.push(SimDatumMarker {
            kind: "vise_stop".into(),
            label: format!("{} X · Vise Stop", sm.work_offset),
            active_from_segment: active_from,
            x: vsx,
            y: r2((stock_min[1] + stock_max[1]) * 0.5),
            z: r2(stock_min[2] * 0.5),
            dia: None,
            dia2: None,
            w: None,
            h: None,
            x2: None,
            y2: None,
            g68_active: false,
        });
    }

    let (out_clamps, toe_clamps) = if workholding_type.as_deref() == Some("toe_clamps") {
        (Vec::new(), clamps)
    } else {
        (clamps, Vec::new())
    };

    let subplate = if workholding_type.as_deref() == Some("dowel_subplate") {
        let sp_z_top = r2(stock_min[2]);
        let sp_z_bot = r2(stock_min[2] - 16.0);
        let mut pins = extract_sim_pins(&exp_setup.workholding, sp_z_top);
        if datum_frame.is_shifted() {
            for pin in &mut pins {
                pin.x = r2(pin.x + datum_shift[0]);
                pin.y = r2(pin.y + datum_shift[1]);
            }
        }
        for pin in &pins {
            datum_markers.push(SimDatumMarker {
                kind: "dowel_pin".into(),
                label: format!("{} · {}", sm.work_offset, pin.name),
                active_from_segment: 0,
                x: pin.x,
                y: pin.y,
                z: pin.z_top,
                dia: Some(pin.dia),
                dia2: None,
                w: None,
                h: None,
                x2: None,
                y2: None,
                g68_active: false,
            });
        }
        Some(SimSubplate {
            x_min: r2(stock_min[0] - 20.0),
            x_max: r2(stock_max[0] + 20.0),
            y_min: r2(stock_min[1] - 20.0),
            y_max: r2(stock_max[1] + 20.0),
            z_bottom: sp_z_bot,
            z_top: sp_z_top,
            pins,
        })
    } else {
        None
    };

    let (soft_jaw_contour, soft_jaw_depth_mm) = if workholding_type.as_deref() == Some("soft_jaws") {
        let contour_opt = exp_setup
            .workholding
            .get("pocket_shape")
            .and_then(EvalVal::as_str)
            .and_then(|n| prog.contours.get(n))
            .and_then(eval_contour_to_cad)
            .map(|c| {
                if datum_frame.is_shifted() {
                    shift_cad_contour(&c, datum_shift[0], datum_shift[1])
                } else {
                    c
                }
            })
            .or_else(|| inherited_outer.clone());
        let depth_opt = q_val(exp_setup.workholding.get("pocket_depth"), &[Dimension::Length])
            .map(r2)
            .or(Some(10.0));
        if contour_opt.is_some() {
            datum_markers.push(SimDatumMarker {
                kind: "soft_jaw".into(),
                label: format!("{} · Soft Jaw Pocket", sm.work_offset),
                active_from_segment: 0,
                x: r2((stock_min[0] + stock_max[0]) * 0.5),
                y: r2((stock_min[1] + stock_max[1]) * 0.5),
                z: 0.0,
                dia: None,
                dia2: None,
                w: None,
                h: None,
                x2: None,
                y2: None,
                g68_active: false,
            });
        }
        (contour_opt, depth_opt)
    } else {
        (None, None)
    };

    let referencing = Some(build_mill_referencing_plan(
        prog,
        exp_setup,
        sm,
        &segments,
        stock_min,
        stock_max,
        jaw_top_z,
        parallels_top_z,
        workholding_type.as_deref(),
        inherited_outer.as_ref(),
        vise_stop_x_mm,
        subplate.as_ref(),
        soft_jaw_contour.as_ref(),
        soft_jaw_depth_mm,
        handoff_info.as_ref(),
        locate_mv_meta.as_ref(),
        published_datums,
        setup_rot,
    ));

    if let Some(ref surf) = stage_initial_surface {
        let all_face_skipped = !surf.stage_skipped.is_empty()
            && surf.stage_skipped.iter().all(|&s| s);
        let has_face_cad = cad_events
            .iter()
            .any(|ev| matches!(ev, CadMillEvent::Face { .. }));
        if all_face_skipped && !has_face_cad && surf.min_initial_z < stock_max[2] - 1e-4 {
            cad_events.insert(
                0,
                CadMillEvent::Face {
                    at_segment: 0,
                    z_new: r2(surf.min_initial_z),
                },
            );
        }
    }

    let cad_model = CadMillModel {
        stock_form: cad_stock_form,
        stock_dia_mm: cad_stock_dia,
        stock_min: [r2(stock_min[0]), r2(stock_min[1]), r2(stock_min[2])],
        stock_max: [r2(stock_max[0]), r2(stock_max[1]), r2(stock_max[2])],
        events: cad_events,
        inherited_outer,
        inherited_outers,
        inherited_z_split,
        inherited_same_side,
        inherited_bottom_pockets,
        inherited_through_holes,
        inherited_blind_holes,
        inherited_through_pockets,
    };

    if !stage_seg_ranges.is_empty() {
        sim_under_supports.retain_mut(|sup| {
            let Some(ref sn) = sup.stage_name else {
                return true;
            };
            if let Some((_, start_seg, end_seg)) = stage_seg_ranges
                .iter()
                .find(|(rname, _, _)| rname.trim().eq_ignore_ascii_case(sn.trim()))
            {
                sup.installed_at_segment = (*start_seg > 0).then_some(*start_seg);
                sup.released_at_segment = *end_seg;
                true
            } else {
                false
            }
        });
    }

    let sim_out = SetupSimulation {
        setup_index: sm.index,
        title: sm.title.clone(),
        orientation: sm.orientation.clone(),
        gcode_program_key: None,
        tools: tools.clone(),
        segments,
        profiles: extract_setup_profiles(prog, exp_setup),
        lathe: None,
        mill: Some(MillSimData {
            resolution: res.as_str().into(),
            work_offset: sm.work_offset.clone(),
            stock_min: [r2(stock_min[0]), r2(stock_min[1]), r2(stock_min[2])],
            stock_max: [r2(stock_max[0]), r2(stock_max[1]), r2(stock_max[2])],
            nx,
            ny,
            height_scale: HEIGHT_SCALE_MM,
            initial_z_b64,
            final_z_b64,
            bottom_z_b64,
            breakthrough_z_b64,
            jaw_top_z_mm: jaw_top_z.map(r2),
            front_jaw_y_mm: front_jaw_y_mm.map(r2),
            rear_jaw_y_mm: rear_jaw_y_mm.map(r2),
            parallels_top_z_mm: parallels_top_z.map(r2),
            front_parallel_y_mm: front_parallel_y_mm.map(r2),
            rear_parallel_y_mm: rear_parallel_y_mm.map(r2),
            workholding_type,
            clamp_force_kn: q_val(exp_setup.workholding.get("clamp_force_kn"), &[Dimension::Count])
                .filter(|v| v.is_finite() && *v > 0.0),
            clamps: out_clamps,
            step_snapshots,
            cad: Some(cad_model),
            handoff: handoff_info,
            reseat_at_segment,
            vise_stop_x_mm,
            toe_clamps,
            under_supports: sim_under_supports.clone(),
            subplate,
            soft_jaw_contour,
            soft_jaw_depth_mm,
            datum_markers,
            flip: raw_flip_opt
                .and_then(crate::motion::normalize_flip_mode)
                .map(str::to_string)
                .or_else(|| if from_setup_idx.is_some() { Some(flip_mode.to_string()) } else { None }),
            from_setup: from_setup_idx,
            volumetric_mesh,
            warnings: sim_warnings,
            dimensional_audit,
        }),
        mill5: None,
        referencing,
        under_supports: sim_under_supports,
    };
    (sim_out, fin_geom)
}

fn eval_contour_to_cad(cont: &crate::expander::EvaluatedContour) -> Option<CadContour2D> {
    for it in &cont.items {
        if it.kind == "rect" {
            let (cx, cy) = match it.fields.get("center") {
                Some(EvalVal::Tuple(t)) if t.len() == 2 => (
                    t[0].as_qty().map(|q| q.value).unwrap_or(0.0),
                    t[1].as_qty().map(|q| q.value).unwrap_or(0.0),
                ),
                _ => (0.0, 0.0),
            };
            let (w, h) = match it.fields.get("size") {
                Some(EvalVal::Tuple(t)) if t.len() == 2 => (
                    t[0].as_qty().map(|q| q.value).unwrap_or(40.0),
                    t[1].as_qty().map(|q| q.value).unwrap_or(40.0),
                ),
                _ => return None,
            };
            let cr = q_val(it.fields.get("corner_rad"), &[Dimension::Length]).unwrap_or(0.0);
            return Some(CadContour2D::Rect {
                cx: r2(cx),
                cy: r2(cy),
                w: r2(w),
                h: r2(h),
                corner_rad: r2(cr),
            });
        } else if it.kind == "circle" {
            let (cx, cy) = match it.fields.get("center") {
                Some(EvalVal::Tuple(t)) if t.len() == 2 => (
                    t[0].as_qty().map(|q| q.value).unwrap_or(0.0),
                    t[1].as_qty().map(|q| q.value).unwrap_or(0.0),
                ),
                _ => (0.0, 0.0),
            };
            let dia = q_val(it.fields.get("dia"), &[Dimension::Length, Dimension::Diameter])?;
            return Some(CadContour2D::Circle {
                cx: r2(cx),
                cy: r2(cy),
                dia: r2(dia),
            });
        }
    }
    // Canonical fallback for slot, polygon, polyline, and start/line/arc path contours
    if let Some(poly) = crate::geom2d::contour_to_polygon(cont) {
        if poly.len() >= 3 {
            return Some(CadContour2D::Polygon {
                pts: poly.into_iter().map(|(x, y)| [r2(x), r2(y)]).collect(),
            });
        }
    }
    None
}

fn extract_sim_pins(wh: &HashMap<String, EvalVal>, subplate_z_top: f64) -> Vec<SimSubplatePin> {
    let mut out = Vec::new();
    let Some(EvalVal::List(items)) = wh.get("pins") else {
        return out;
    };
    for (idx, it) in items.iter().enumerate() {
        if let EvalVal::Call { name, kwargs, .. } = it {
            if name != "pin" {
                continue;
            }
            let pname = kwargs
                .get("name")
                .and_then(EvalVal::as_str)
                .map(str::to_string)
                .unwrap_or_else(|| format!("pin_{}", idx + 1));
            let (px, py) = match kwargs.get("at") {
                Some(EvalVal::Tuple(t)) if t.len() == 2 => (
                    t[0].as_qty().map(|q| q.value).unwrap_or(0.0),
                    t[1].as_qty().map(|q| q.value).unwrap_or(0.0),
                ),
                _ => (0.0, 0.0),
            };
            let dia = q_val(kwargs.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(8.0);
            let height = q_val(kwargs.get("height"), &[Dimension::Length]).unwrap_or(14.0);
            out.push(SimSubplatePin {
                name: pname,
                x: r2(px),
                y: r2(py),
                dia: r2(dia),
                z_bottom: r2(subplate_z_top),
                z_top: r2(subplate_z_top + height),
            });
        }
    }
    out
}

fn flip_xy(x: f64, y: f64, flip: &str) -> (f64, f64) {
    let (fx, fy) = crate::motion::transform_xy_for_flip(x, y, flip);
    (r2(fx), r2(fy))
}

fn flip_cad_contour(c: &CadContour2D, flip: &str) -> CadContour2D {
    let norm = crate::motion::normalize_flip_mode(flip).unwrap_or("flip_front_to_back");
    let swap_wh = matches!(norm, "turn_90_cw" | "turn_90_ccw");
    let is_reflection = matches!(norm, "flip_front_to_back" | "flip_left_to_right");
    match c {
        CadContour2D::Rect { cx, cy, w, h, corner_rad } => {
            let (fx, fy) = flip_xy(*cx, *cy, norm);
            CadContour2D::Rect {
                cx: fx,
                cy: fy,
                w: if swap_wh { *h } else { *w },
                h: if swap_wh { *w } else { *h },
                corner_rad: *corner_rad,
            }
        }
        CadContour2D::Circle { cx, cy, dia } => {
            let (fx, fy) = flip_xy(*cx, *cy, norm);
            CadContour2D::Circle {
                cx: fx,
                cy: fy,
                dia: *dia,
            }
        }
        CadContour2D::Polygon { pts } => {
            let iter_pts: Vec<[f64; 2]> = if is_reflection {
                pts.iter()
                    .rev()
                    .map(|p| {
                        let (fx, fy) = flip_xy(p[0], p[1], norm);
                        [fx, fy]
                    })
                    .collect()
            } else {
                pts.iter()
                    .map(|p| {
                        let (fx, fy) = flip_xy(p[0], p[1], norm);
                        [fx, fy]
                    })
                    .collect()
            };
            CadContour2D::Polygon { pts: iter_pts }
        }
    }
}

fn shift_cad_contour(c: &CadContour2D, dx: f64, dy: f64) -> CadContour2D {
    if dx.abs() <= 1e-9 && dy.abs() <= 1e-9 {
        return c.clone();
    }
    match c {
        CadContour2D::Rect { cx, cy, w, h, corner_rad } => CadContour2D::Rect {
            cx: r2(cx + dx),
            cy: r2(cy + dy),
            w: *w,
            h: *h,
            corner_rad: *corner_rad,
        },
        CadContour2D::Circle { cx, cy, dia } => CadContour2D::Circle {
            cx: r2(cx + dx),
            cy: r2(cy + dy),
            dia: *dia,
        },
        CadContour2D::Polygon { pts } => CadContour2D::Polygon {
            pts: pts.iter().map(|p| [r2(p[0] + dx), r2(p[1] + dy)]).collect(),
        },
    }
}

fn flip_xy_shifted(x: f64, y: f64, src_shift: [f64; 2], flip: &str, dst_shift: [f64; 2]) -> (f64, f64) {
    let (fx, fy) = flip_xy(x - src_shift[0], y - src_shift[1], flip);
    (fx + dst_shift[0], fy + dst_shift[1])
}

fn flip_open_sides(sides: &[String], flip: &str) -> Vec<String> {
    sides
        .iter()
        .map(|s| {
            let (nx, ny) = match s.as_str() {
                "-x" => (-1.0, 0.0),
                "+x" => (1.0, 0.0),
                "-y" => (0.0, -1.0),
                "+y" => (0.0, 1.0),
                _ => return s.clone(),
            };
            let (fx, fy) = flip_xy(nx, ny, flip);
            if fx.abs() > fy.abs() {
                if fx < 0.0 {
                    "-x".to_string()
                } else {
                    "+x".to_string()
                }
            } else if fy < 0.0 {
                "-y".to_string()
            } else {
                "+y".to_string()
            }
        })
        .collect()
}

fn flip_cad_contour_shifted(
    c: &CadContour2D,
    src_shift: [f64; 2],
    flip: &str,
    dst_shift: [f64; 2],
) -> CadContour2D {
    let unshifted = shift_cad_contour(c, -src_shift[0], -src_shift[1]);
    let flipped = flip_cad_contour(&unshifted, flip);
    shift_cad_contour(&flipped, dst_shift[0], dst_shift[1])
}

fn shift_sim_clamp_box(c: &mut SimClampBox, dx: f64, dy: f64) {
    c.x_min = r2(c.x_min + dx);
    c.x_max = r2(c.x_max + dx);
    c.y_min = r2(c.y_min + dy);
    c.y_max = r2(c.y_max + dy);
    if let Some(ref mut poly) = c.polygon {
        for p in poly {
            p[0] = r2(p[0] + dx);
            p[1] = r2(p[1] + dy);
        }
    }
    if let Some(ref mut wb) = c.workpiece_bounds {
        wb[0] = r2(wb[0] + dx);
        wb[1] = r2(wb[1] + dx);
        wb[2] = r2(wb[2] + dy);
        wb[3] = r2(wb[3] + dy);
    }
}

fn point_in_cad_contour(x: f64, y: f64, c: &CadContour2D) -> bool {
    match c {
        CadContour2D::Circle { cx, cy, dia } => {
            let r = dia * 0.5;
            let dx = x - cx;
            let dy = y - cy;
            dx * dx + dy * dy <= r * r + 1e-6
        }
        CadContour2D::Rect {
            cx,
            cy,
            w,
            h,
            corner_rad,
        } => {
            let hx = (w * 0.5).max(0.0);
            let hy = (h * 0.5).max(0.0);
            let r = corner_rad.clamp(0.0, hx.min(hy));
            let ax = (x - cx).abs();
            let ay = (y - cy).abs();
            if ax > hx + 1e-6 || ay > hy + 1e-6 {
                return false;
            }
            if r <= 1e-6 {
                return true;
            }
            let ix = (ax - (hx - r)).max(0.0);
            let iy = (ay - (hy - r)).max(0.0);
            ix * ix + iy * iy <= r * r + 1e-6
        }
        CadContour2D::Polygon { pts } => {
            let n = pts.len();
            if n < 3 {
                return false;
            }
            let mut inside = false;
            let mut j = n - 1;
            for i in 0..n {
                let xi = pts[i][0];
                let yi = pts[i][1];
                let xj = pts[j][0];
                let yj = pts[j][1];
                if ((yi > y) != (yj > y))
                    && (x < (xj - xi) * (y - yi) / (yj - yi + 1e-18) + xi)
                {
                    inside = !inside;
                }
                j = i;
            }
            inside
        }
    }
}

fn cad_contour_signed_dist(x: f64, y: f64, c: &CadContour2D) -> f64 {
    match c {
        CadContour2D::Circle { cx, cy, dia } => (x - cx).hypot(y - cy) - dia * 0.5,
        CadContour2D::Rect {
            cx,
            cy,
            w,
            h,
            corner_rad,
        } => {
            let hx = (w * 0.5).max(0.0);
            let hy = (h * 0.5).max(0.0);
            let r = corner_rad.clamp(0.0, hx.min(hy));
            let qx = (x - cx).abs() - (hx - r);
            let qy = (y - cy).abs() - (hy - r);
            qx.max(0.0).hypot(qy.max(0.0)) + qx.max(qy).min(0.0) - r
        }
        CadContour2D::Polygon { pts } => {
            let n = pts.len();
            if n < 3 {
                return f64::INFINITY;
            }
            let mut min_d2 = f64::INFINITY;
            let mut inside = false;
            let mut j = n - 1;
            for i in 0..n {
                let xi = pts[i][0];
                let yi = pts[i][1];
                let xj = pts[j][0];
                let yj = pts[j][1];
                if ((yi > y) != (yj > y))
                    && (x < (xj - xi) * (y - yi) / (yj - yi + 1e-18) + xi)
                {
                    inside = !inside;
                }
                let ex = xi - xj;
                let ey = yi - yj;
                let el2 = ex * ex + ey * ey;
                let d2 = if el2 < 1e-18 {
                    (x - xj).powi(2) + (y - yj).powi(2)
                } else {
                    let t = (((x - xj) * ex + (y - yj) * ey) / el2).clamp(0.0, 1.0);
                    let px = xj + t * ex;
                    let py = yj + t * ey;
                    (x - px).powi(2) + (y - py).powi(2)
                };
                if d2 < min_d2 {
                    min_d2 = d2;
                }
                j = i;
            }
            let d = min_d2.sqrt();
            if inside { -d } else { d }
        }
    }
}

fn transform_and_shift_cad_contour(
    c: &CadContour2D,
    tr: &crate::expander::Transform2D,
    datum_shift: [f64; 2],
) -> CadContour2D {
    let is_identity = (tr.a - 1.0).abs() < 1e-9
        && tr.b.abs() < 1e-9
        && tr.tx.abs() < 1e-9
        && tr.c.abs() < 1e-9
        && (tr.d - 1.0).abs() < 1e-9
        && tr.ty.abs() < 1e-9;
    if is_identity {
        return shift_cad_contour(c, datum_shift[0], datum_shift[1]);
    }
    let axis_aligned = tr.b.abs() < 1e-9
        && tr.c.abs() < 1e-9
        && (tr.a.abs() - 1.0).abs() < 1e-9
        && (tr.d.abs() - 1.0).abs() < 1e-9;
    match c {
        CadContour2D::Circle { cx, cy, dia } => {
            let (nx, ny) = tr.apply_xy(*cx, *cy);
            CadContour2D::Circle {
                cx: nx + datum_shift[0],
                cy: ny + datum_shift[1],
                dia: *dia,
            }
        }
        CadContour2D::Rect {
            cx,
            cy,
            w,
            h,
            corner_rad,
        } if axis_aligned => {
            let (nx, ny) = tr.apply_xy(*cx, *cy);
            CadContour2D::Rect {
                cx: nx + datum_shift[0],
                cy: ny + datum_shift[1],
                w: *w,
                h: *h,
                corner_rad: *corner_rad,
            }
        }
        CadContour2D::Rect {
            cx,
            cy,
            w,
            h,
            corner_rad,
        } => {
            let hx = w * 0.5;
            let hy = h * 0.5;
            let r = corner_rad.clamp(0.0, hx.min(hy));
            let mut pts = Vec::new();
            if r <= 1e-4 {
                for &(px, py) in &[
                    (cx - hx, cy - hy),
                    (cx + hx, cy - hy),
                    (cx + hx, cy + hy),
                    (cx - hx, cy + hy),
                ] {
                    let (nx, ny) = tr.apply_xy(px, py);
                    pts.push([nx + datum_shift[0], ny + datum_shift[1]]);
                }
            } else {
                let corners = [
                    (cx + hx - r, cy - hy + r, -std::f64::consts::FRAC_PI_2, 0.0),
                    (cx + hx - r, cy + hy - r, 0.0, std::f64::consts::FRAC_PI_2),
                    (cx - hx + r, cy + hy - r, std::f64::consts::FRAC_PI_2, std::f64::consts::PI),
                    (cx - hx + r, cy - hy + r, std::f64::consts::PI, 1.5 * std::f64::consts::PI),
                ];
                for &(ccx, ccy, a0, a1) in &corners {
                    for s in 0..=4 {
                        let a = a0 + (a1 - a0) * (s as f64) / 4.0;
                        let (nx, ny) = tr.apply_xy(ccx + r * a.cos(), ccy + r * a.sin());
                        pts.push([nx + datum_shift[0], ny + datum_shift[1]]);
                    }
                }
            }
            CadContour2D::Polygon { pts }
        }
        CadContour2D::Polygon { pts } => {
            let mut out = Vec::with_capacity(pts.len());
            for p in pts {
                let (nx, ny) = tr.apply_xy(p[0], p[1]);
                out.push([nx + datum_shift[0], ny + datum_shift[1]]);
            }
            CadContour2D::Polygon { pts: out }
        }
    }
}

fn contour_edge_distance_open(x: f64, y: f64, pts: &[[f64; 2]]) -> f64 {
    if pts.is_empty() {
        return f64::INFINITY;
    }
    if pts.len() == 1 {
        return (x - pts[0][0]).hypot(y - pts[0][1]);
    }
    let mut min_d2 = f64::INFINITY;
    for w in pts.windows(2) {
        let (x0, y0) = (w[0][0], w[0][1]);
        let (x1, y1) = (w[1][0], w[1][1]);
        let ex = x1 - x0;
        let ey = y1 - y0;
        let el2 = ex * ex + ey * ey;
        let d2 = if el2 < 1e-18 {
            (x - x0).powi(2) + (y - y0).powi(2)
        } else {
            let t = (((x - x0) * ex + (y - y0) * ey) / el2).clamp(0.0, 1.0);
            let px = x0 + t * ex;
            let py = y0 + t * ey;
            (x - px).powi(2) + (y - py).powi(2)
        };
        if d2 < min_d2 {
            min_d2 = d2;
        }
    }
    min_d2.sqrt()
}

struct AuditTargetMeta {
    feature_kind: String,
    step_index: usize,
    step_title: String,
    source_line: usize,
}

#[derive(Default)]
struct AuditFeatureAcc {
    area_mm2: f64,
    worst_dev: f64,
    worst_x: f64,
    worst_y: f64,
    worst_actual_z: f64,
    worst_target_z: f64,
}

/// Single-pass O(N) part-vs-target dimensional audit over the final simulated mill heightfield.
/// Checks declared `face_mill` top planes, `pocket`/`slot` floors, and `drill`/`bore` target depths:
/// - `unmachined_ridges`: cells > 0.05 mm above target inside an expected machinable region.
/// - `floor_gouges`: cells > 0.025 mm below target floor where no deeper declared feature overlaps.
#[allow(clippy::too_many_arguments)]
fn run_mill_dimensional_audit(
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
    sm: &SetupMotion,
    heights: &[f64],
    bottom_z: &[f64],
    initial_void: &[bool],
    stock_min: [f64; 3],
    stock_max: [f64; 3],
    dx: f64,
    dy: f64,
    nx: usize,
    ny: usize,
    datum_shift: [f64; 2],
    clamps: &[SimClampBox],
    segments: &[SimSegment],
    stage_initial_surface: Option<&crate::workholding_stages::StageInitialSurface>,
    inherited_outer: Option<&CadContour2D>,
    inherited_through_holes: &[CadInheritedHole],
    inherited_through_pockets: &[CadInheritedPocket],
    inherited_bottom_pockets: &[CadInheritedPocket],
) -> MillDimensionalAudit {
    let n = nx * ny;
    if n == 0 || heights.len() < n {
        return MillDimensionalAudit::default();
    }

    let cell_diag = (dx * dx + dy * dy).sqrt();
    let cell_area = dx * dy;
    let clamp_clear = q_val(exp_setup.safety.get("clamp_clearance"), &[Dimension::Length])
        .unwrap_or(5.0)
        .max(2.0);

    // Map each step_index -> segment index range so we know which clamps were active during each step
    let mut step_seg_ranges: HashMap<usize, (usize, usize)> = HashMap::new();
    for seg in segments {
        step_seg_ranges
            .entry(seg.step_index)
            .and_modify(|(lo, hi)| {
                *lo = (*lo).min(seg.index);
                *hi = (*hi).max(seg.index);
            })
            .or_insert((seg.index, seg.index));
    }

    let clamps_active_during_step = |step_index: usize| -> Vec<&SimClampBox> {
        let Some(&(s_lo, s_hi)) = step_seg_ranges.get(&step_index) else {
            return clamps
                .iter()
                .filter(|c| c.installed_at_segment.unwrap_or(0) == 0 && c.released_at_segment.is_none())
                .collect();
        };
        clamps
            .iter()
            .filter(|c| {
                let inst = c.installed_at_segment.unwrap_or(0);
                let rel = c.released_at_segment.unwrap_or(usize::MAX);
                inst <= s_hi && rel > s_lo
            })
            .collect()
    };

    // Determine outer finished part envelope if a closed profile_outside exists in this setup
    // (profile-aware face milling only guarantees facing inside the finished part envelope).
    let mut setup_outer_env: Option<CadContour2D> = inherited_outer.cloned();
    for st in &exp_setup.steps {
        for op in &st.ops {
            if op.kind == "profile_outside" {
                let sides_all = op
                    .fields
                    .get("sides")
                    .and_then(EvalVal::as_str)
                    .is_none_or(|s| s == "all");
                if sides_all {
                    if let Some(cname) = op
                        .fields
                        .get("contour")
                        .or_else(|| op.fields.get("boundary"))
                        .and_then(EvalVal::as_str)
                    {
                        if let Some(cont) = prog.contours.get(cname) {
                            if let Some(cad) = eval_contour_to_cad(cont) {
                                setup_outer_env =
                                    Some(transform_and_shift_cad_contour(&cad, &op.transform, datum_shift));
                            }
                        }
                    }
                }
            }
        }
    }

    // Collect active clamp snapshots across all executed face_mill steps so a cell blocked
    // in Stage 1A but uncovered in Stage 1B is STILL audited for complete stage blending!
    let mut face_mill_clamp_sets: Vec<(Vec<&SimClampBox>, f64)> = Vec::new();
    for st in &exp_setup.steps {
        for op in &st.ops {
            if op.kind == "face_mill" {
                let stage_idx = op
                    .fields
                    .get("_ms_stage_index")
                    .and_then(EvalVal::as_qty)
                    .map(|q| q.value.round() as usize);
                let skipped = stage_idx.is_some_and(|si| {
                    stage_initial_surface
                        .and_then(|s| s.stage_skipped.get(si))
                        .copied()
                        .unwrap_or(false)
                });
                if !skipped && step_seg_ranges.contains_key(&st.index) {
                    let tdia = op
                        .fields
                        .get("tool")
                        .and_then(EvalVal::as_str)
                        .and_then(|tn| prog.tools.get(tn))
                        .and_then(|tf| q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter]))
                        .unwrap_or(50.0);
                    face_mill_clamp_sets.push((clamps_active_during_step(st.index), tdia * 0.5));
                }
            }
        }
    }

    let mut target_max_z = vec![f64::INFINITY; n];
    let mut target_feat_idx = vec![u16::MAX; n];
    let mut min_allowed_z = vec![f64::INFINITY; n];
    let mut features: Vec<AuditTargetMeta> = Vec::new();

    let mut register_feature = |kind: &str, step_index: usize, step_title: &str, source_line: usize| -> Option<u16> {
        if features.len() >= (u16::MAX as usize) {
            return None;
        }
        let idx = features.len() as u16;
        features.push(AuditTargetMeta {
            feature_kind: kind.to_string(),
            step_index,
            step_title: step_title.to_string(),
            source_line,
        });
        Some(idx)
    };

    let bbox_to_grid = |x0: f64, x1: f64, y0: f64, y1: f64| -> Option<(usize, usize, usize, usize)> {
        let ix0 = (((x0 - stock_min[0]) / dx).floor() as isize).max(0) as usize;
        let ix1 = (((x1 - stock_min[0]) / dx).ceil() as isize).min((nx - 1) as isize);
        let iy0 = (((y0 - stock_min[1]) / dy).floor() as isize).max(0) as usize;
        let iy1 = (((y1 - stock_min[1]) / dy).ceil() as isize).min((ny - 1) as isize);
        if ix1 < ix0 as isize || iy1 < iy0 as isize {
            None
        } else {
            Some((ix0, ix1 as usize, iy0, iy1 as usize))
        }
    };

    // Lower min_allowed_z for inherited Op 1 through-holes, through-pockets, and bottom pockets
    for h in inherited_through_holes {
        let r = h.dia * 0.5 + 1.5 * cell_diag;
        if let Some((ix0, ix1, iy0, iy1)) = bbox_to_grid(h.x - r, h.x + r, h.y - r, h.y + r) {
            let r2 = r * r;
            for iy in iy0..=iy1 {
                let cy = stock_min[1] + (iy as f64 + 0.5) * dy;
                let row = iy * nx;
                for ix in ix0..=ix1 {
                    let cx = stock_min[0] + (ix as f64 + 0.5) * dx;
                    if (cx - h.x).powi(2) + (cy - h.y).powi(2) <= r2 {
                        min_allowed_z[row + ix] = stock_min[2];
                    }
                }
            }
        }
    }
    for p in inherited_through_pockets.iter().chain(inherited_bottom_pockets.iter()) {
        let z_allow = if p.z_bottom <= stock_min[2] + 0.15 {
            stock_min[2]
        } else {
            p.z_bottom
        };
        if let Some((bx0, bx1, by0, by1)) = cad_contour_bounds(&p.boundary) {
            let m = 1.5 * cell_diag;
            if let Some((ix0, ix1, iy0, iy1)) = bbox_to_grid(bx0 - m, bx1 + m, by0 - m, by1 + m) {
                for iy in iy0..=iy1 {
                    let cy = stock_min[1] + (iy as f64 + 0.5) * dy;
                    let row = iy * nx;
                    for ix in ix0..=ix1 {
                        let cx = stock_min[0] + (ix as f64 + 0.5) * dx;
                        if cad_contour_signed_dist(cx, cy, &p.boundary) <= m
                            && !p.islands.iter().any(|isl| cad_contour_signed_dist(cx, cy, isl) < -m)
                        {
                            min_allowed_z[row + ix] = min_allowed_z[row + ix].min(z_allow);
                        }
                    }
                }
            }
        }
    }

    // Check if the MotionPlan has any cutting moves at all (skip auditing empty plans)
    let has_any_cut = sm.moves.iter().any(|m| {
        matches!(
            m.kind.as_str(),
            "linear" | "arc_cw" | "arc_ccw" | "cycle_drill" | "cycle_peck" | "cycle_tap"
        )
    });
    if !has_any_cut {
        return MillDimensionalAudit::default();
    }

    // Track whether this setup has explicit multi-stage workholding
    let has_stage_skip = stage_initial_surface.is_some_and(|s| s.stage_skipped.iter().any(|&v| v));

    // Populate target_max_z and min_allowed_z from every declared op in exp_setup
    for st in &exp_setup.steps {
        let step_clamps = clamps_active_during_step(st.index);
        for op in &st.ops {
            let tool_fields = op
                .fields
                .get("tool")
                .and_then(EvalVal::as_str)
                .and_then(|tn| prog.tools.get(tn));
            let tool_dia = tool_fields
                .and_then(|tf| {
                    q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter])
                        .or_else(|| {
                            tf.get("spec")
                                .and_then(EvalVal::as_str)
                                .and_then(crate::validator::parse_iso_metric)
                                .map(|(d, _)| d)
                        })
                })
                .unwrap_or(10.0)
                .max(0.5);
            let tool_r = tool_dia * 0.5;
            let tool_type = tool_fields
                .and_then(|tf| tf.get("type"))
                .and_then(EvalVal::as_str)
                .unwrap_or("");

            match op.kind.as_str() {
                "face_mill" => {
                    let stage_idx = op
                        .fields
                        .get("_ms_stage_index")
                        .and_then(EvalVal::as_qty)
                        .map(|q| q.value.round() as usize);
                    let skipped = stage_idx.is_some_and(|si| {
                        stage_initial_surface
                            .and_then(|s| s.stage_skipped.get(si))
                            .copied()
                            .unwrap_or(false)
                    });
                    if skipped {
                        continue;
                    }
                    let from_z = q_val(op.fields.get("from_z"), &[Dimension::Length]).unwrap_or(stock_max[2]);
                    let to_z = q_val(op.fields.get("to_z"), &[Dimension::Length]).unwrap_or(0.0);
                    if from_z < to_z - 1e-4 {
                        continue;
                    }
                    let Some(fidx) = register_feature("face_mill", st.index, &st.title, op.span.line) else {
                        continue;
                    };
                    let fm_bounds = crate::workholding_stages::face_mill_boundary_bounds(prog, op, "climb")
                        .map(|(x0, x1, y0, y1)| {
                            (
                                x0 + datum_shift[0],
                                x1 + datum_shift[0],
                                y0 + datum_shift[1],
                                y1 + datum_shift[1],
                            )
                        });
                    let (bx0, bx1, by0, by1) = fm_bounds.unwrap_or((
                        stock_min[0],
                        stock_max[0],
                        stock_min[1],
                        stock_max[1],
                    ));
                    let edge_m = 1.5 * cell_diag;
                    if let Some((ix0, ix1, iy0, iy1)) = bbox_to_grid(bx0, bx1, by0, by1) {
                        for iy in iy0..=iy1 {
                            let cy = stock_min[1] + (iy as f64 + 0.5) * dy;
                            let row = iy * nx;
                            for ix in ix0..=ix1 {
                                let cx = stock_min[0] + (ix as f64 + 0.5) * dx;
                                let idx = row + ix;
                                // Lower min_allowed_z across entire faced area
                                min_allowed_z[idx] = min_allowed_z[idx].min(to_z);

                                // Skip cells outside explicit boundary or stock edge quantization band
                                if cx < bx0 + edge_m
                                    || cx > bx1 - edge_m
                                    || cy < by0 + edge_m
                                    || cy > by1 - edge_m
                                {
                                    continue;
                                }
                                // Skip cells outside finished outer_profile envelope (profile-aware facing)
                                if let Some(ref outer_c) = setup_outer_env {
                                    if cad_contour_signed_dist(cx, cy, outer_c) > -edge_m {
                                        continue;
                                    }
                                }
                                // If any stage was skipped via recovery override, avoid flagging skipped zone
                                if has_stage_skip {
                                    if let Some(ref surf) = stage_initial_surface {
                                        if surf.min_initial_z < stock_max[2] - 1e-4 {
                                            continue;
                                        }
                                    }
                                }
                                // Check if at least one face_mill pass was clear of clamps at (cx, cy)
                                let reachable_by_facing = if face_mill_clamp_sets.is_empty() {
                                    true
                                } else {
                                    face_mill_clamp_sets.iter().any(|(cset, _fr)| {
                                        !cset.iter().any(|c| {
                                            disk_hits_box(cx, cy, clamp_clear + edge_m, c)
                                        })
                                    })
                                };
                                if !reachable_by_facing {
                                    continue;
                                }
                                if to_z < target_max_z[idx] {
                                    target_max_z[idx] = to_z;
                                    target_feat_idx[idx] = fidx;
                                }
                            }
                        }
                    }
                }
                "pocket" | "rest_pocket" => {
                    let Some(bname) = op
                        .fields
                        .get("boundary")
                        .or_else(|| op.fields.get("contour"))
                        .and_then(EvalVal::as_str)
                    else {
                        continue;
                    };
                    let Some(cont) = prog.contours.get(bname) else {
                        continue;
                    };
                    let Some(cad_raw) = eval_contour_to_cad(cont) else {
                        continue;
                    };
                    let boundary = transform_and_shift_cad_contour(&cad_raw, &op.transform, datum_shift);
                    let mut islands: Vec<CadContour2D> = Vec::new();
                    if let Some(EvalVal::List(items)) = op.fields.get("islands") {
                        for it in items {
                            if let Some(iname) = it.as_str() {
                                if let Some(ic) = prog.contours.get(iname).and_then(eval_contour_to_cad) {
                                    islands.push(transform_and_shift_cad_contour(&ic, &op.transform, datum_shift));
                                }
                            }
                        }
                    }
                    let z_top = q_val(op.fields.get("z_top"), &[Dimension::Length]).unwrap_or(0.0);
                    let Some(z_bot) = q_val(op.fields.get("z_bottom"), &[Dimension::Length])
                        .or_else(|| q_val(op.fields.get("depth"), &[Dimension::Length]).map(|d| z_top - d.abs()))
                    else {
                        continue;
                    };
                    let leave_floor = q_val(op.fields.get("leave_floor"), &[Dimension::Length])
                        .unwrap_or(0.0)
                        .max(0.0);
                    let leave_wall = q_val(op.fields.get("leave_wall"), &[Dimension::Length])
                        .unwrap_or(0.0)
                        .max(0.0);
                    let target_z = z_bot + leave_floor;
                    let is_through = target_z <= stock_min[2] + 0.15;
                    let z_allow = if is_through { stock_min[2] } else { target_z };

                    let fidx_opt = if op.kind == "pocket" {
                        register_feature("pocket", st.index, &st.title, op.span.line)
                    } else {
                        None
                    };

                    // Corner margin: circular or well-filleted pockets reach right to leave_wall;
                    // sharp corners cannot be reached closer than ~0.45*tool_r by a circular cutter.
                    let corner_extra = match &boundary {
                        CadContour2D::Circle { .. } => 0.0,
                        CadContour2D::Rect { corner_rad, .. } if *corner_rad >= tool_r - 0.15 => 0.0,
                        _ => 0.55 * tool_r,
                    };
                    let ridge_margin = leave_wall + corner_extra + 1.5 * cell_diag;
                    let gouge_expand = tool_r + 1.5 * cell_diag;

                    if let Some((bx0, bx1, by0, by1)) = cad_contour_bounds(&boundary) {
                        if let Some((ix0, ix1, iy0, iy1)) = bbox_to_grid(
                            bx0 - gouge_expand,
                            bx1 + gouge_expand,
                            by0 - gouge_expand,
                            by1 + gouge_expand,
                        ) {
                            for iy in iy0..=iy1 {
                                let cy = stock_min[1] + (iy as f64 + 0.5) * dy;
                                let row = iy * nx;
                                for ix in ix0..=ix1 {
                                    let cx = stock_min[0] + (ix as f64 + 0.5) * dx;
                                    let idx = row + ix;
                                    let sd = cad_contour_signed_dist(cx, cy, &boundary);
                                    if sd <= gouge_expand {
                                        let deep_inside_island = islands
                                            .iter()
                                            .any(|isl| cad_contour_signed_dist(cx, cy, isl) < -gouge_expand);
                                        if !deep_inside_island {
                                            min_allowed_z[idx] = min_allowed_z[idx].min(z_allow);
                                        }
                                    }
                                    if let Some(fidx) = fidx_opt {
                                        if sd <= -ridge_margin
                                            && !islands
                                                .iter()
                                                .any(|isl| cad_contour_signed_dist(cx, cy, isl) < ridge_margin)
                                            && !step_clamps
                                                .iter()
                                                .any(|c| disk_hits_box(cx, cy, clamp_clear + cell_diag, c))
                                        {
                                            if target_z < target_max_z[idx] {
                                                target_max_z[idx] = target_z;
                                                target_feat_idx[idx] = fidx;
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                "slot" => {
                    let Some(sname) = op
                        .fields
                        .get("contour")
                        .or_else(|| op.fields.get("path"))
                        .or_else(|| op.fields.get("boundary"))
                        .and_then(EvalVal::as_str)
                    else {
                        continue;
                    };
                    let Some(cont) = prog.contours.get(sname) else {
                        continue;
                    };
                    let z_top = q_val(op.fields.get("z_top"), &[Dimension::Length]).unwrap_or(0.0);
                    let Some(z_bot) = q_val(op.fields.get("z_bottom"), &[Dimension::Length])
                        .or_else(|| q_val(op.fields.get("depth"), &[Dimension::Length]).map(|d| z_top - d.abs()))
                    else {
                        continue;
                    };
                    let leave_floor = q_val(op.fields.get("leave_floor"), &[Dimension::Length])
                        .unwrap_or(0.0)
                        .max(0.0);
                    let target_z = z_bot + leave_floor;
                    let is_through = target_z <= stock_min[2] + 0.15;
                    let z_allow = if is_through { stock_min[2] } else { target_z };
                    let fidx_opt = register_feature("slot", st.index, &st.title, op.span.line);

                    if let Some(cad_raw) = eval_contour_to_cad(cont) {
                        let cad = transform_and_shift_cad_contour(&cad_raw, &op.transform, datum_shift);
                        if let Some((bx0, bx1, by0, by1)) = cad_contour_bounds(&cad) {
                            let gouge_expand = tool_r + 1.5 * cell_diag;
                            let ridge_r = (tool_r - 1.5 * cell_diag).max(0.0);
                            if let Some((ix0, ix1, iy0, iy1)) = bbox_to_grid(
                                bx0 - gouge_expand,
                                bx1 + gouge_expand,
                                by0 - gouge_expand,
                                by1 + gouge_expand,
                            ) {
                                let is_open_path = cont.items.iter().any(|it| {
                                    matches!(it.kind.as_str(), "line" | "segment" | "polyline" | "path")
                                        && it.fields.get("closed").and_then(EvalVal::as_bool) != Some(true)
                                });
                                let open_pts: Option<Vec<[f64; 2]>> = match &cad {
                                    CadContour2D::Polygon { pts } => Some(pts.clone()),
                                    _ => None,
                                };
                                for iy in iy0..=iy1 {
                                    let cy = stock_min[1] + (iy as f64 + 0.5) * dy;
                                    let row = iy * nx;
                                    for ix in ix0..=ix1 {
                                        let cx = stock_min[0] + (ix as f64 + 0.5) * dx;
                                        let idx = row + ix;
                                        let dist_to_path = if let Some(ref pts) = open_pts {
                                            if is_open_path {
                                                contour_edge_distance_open(cx, cy, pts)
                                            } else {
                                                cad_contour_signed_dist(cx, cy, &cad).max(0.0)
                                            }
                                        } else {
                                            cad_contour_signed_dist(cx, cy, &cad).max(0.0)
                                        };
                                        if dist_to_path <= gouge_expand {
                                            min_allowed_z[idx] = min_allowed_z[idx].min(z_allow);
                                        }
                                        if let Some(fidx) = fidx_opt {
                                            let inside_slot = if is_open_path {
                                                dist_to_path <= ridge_r
                                            } else {
                                                cad_contour_signed_dist(cx, cy, &cad)
                                                    <= -(0.55 * tool_r + 1.5 * cell_diag)
                                            };
                                            if inside_slot
                                                && !step_clamps
                                                    .iter()
                                                    .any(|c| disk_hits_box(cx, cy, clamp_clear + cell_diag, c))
                                            {
                                                if target_z < target_max_z[idx] {
                                                    target_max_z[idx] = target_z;
                                                    target_feat_idx[idx] = fidx;
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                "drill" | "peck_drill" | "bore" | "spot_drill" | "center_drill" | "tap" | "ream" | "countersink" => {
                    let pts = crate::validator::resolve_op_points(op, prog);
                    if pts.is_empty() {
                        continue;
                    }
                    let z_top = q_val(op.fields.get("z_top"), &[Dimension::Length]).unwrap_or(0.0);
                    let depth = q_val(op.fields.get("depth"), &[Dimension::Length]).unwrap_or(10.0);
                    let tip_angle_deg = if matches!(tool_type, "u_drill" | "indexable_drill") {
                        180.0
                    } else {
                        tool_fields
                            .and_then(|tf| q_val(tf.get("angle"), &[Dimension::Angle]))
                            .unwrap_or(match op.kind.as_str() {
                                "spot_drill" | "countersink" => 90.0,
                                "center_drill" => 60.0,
                                "bore" | "tap" | "ream" => 180.0,
                                _ => 118.0,
                            })
                    };
                    let explicit_dref = if op.kind == "drill" && tool_type == "twist_drill" {
                        tool_fields.and_then(|tf| crate::validator::resolve_explicit_depth_ref(op, tf))
                    } else {
                        None
                    };
                    let tip_cone_h = if explicit_dref == Some(crate::validator::LatheDepthRef::FullDia) {
                        let half_rad = (tip_angle_deg * 0.5).to_radians();
                        (tool_dia * 0.5) / half_rad.tan().max(1e-4)
                    } else {
                        0.0
                    };
                    let z_bot = z_top - (depth + tip_cone_h);
                    let is_through = z_bot <= stock_min[2] + 0.15;
                    let z_allow = if is_through { stock_min[2] } else { z_bot };
                    let hole_r = q_val(op.fields.get("dia"), &[Dimension::Length, Dimension::Diameter])
                        .map(|d| d * 0.5)
                        .unwrap_or(tool_r)
                        .max(tool_r);
                    let tip_shape = ToolTipShape::from_tool_fields(tool_fields, tool_r);

                    let fidx_opt = if matches!(op.kind.as_str(), "drill" | "peck_drill" | "bore") {
                        register_feature(&op.kind, st.index, &st.title, op.span.line)
                    } else {
                        None
                    };

                    let gouge_r = hole_r + 1.5 * cell_diag;
                    let gouge_r2 = gouge_r * gouge_r;
                    for (px_raw, py_raw) in pts {
                        let hx = px_raw + datum_shift[0];
                        let hy = py_raw + datum_shift[1];
                        if let Some((ix0, ix1, iy0, iy1)) = bbox_to_grid(
                            hx - gouge_r,
                            hx + gouge_r,
                            hy - gouge_r,
                            hy + gouge_r,
                        ) {
                            for iy in iy0..=iy1 {
                                let cy = stock_min[1] + (iy as f64 + 0.5) * dy;
                                let row = iy * nx;
                                for ix in ix0..=ix1 {
                                    let cx = stock_min[0] + (ix as f64 + 0.5) * dx;
                                    if (cx - hx).powi(2) + (cy - hy).powi(2) <= gouge_r2 {
                                        min_allowed_z[row + ix] = min_allowed_z[row + ix].min(z_allow);
                                    }
                                }
                            }
                        }
                        // Check center cell of each declared drill/bore hole for target depth attainment
                        if let Some(fidx) = fidx_opt {
                            if !step_clamps
                                .iter()
                                .any(|c| disk_hits_box(hx, hy, clamp_clear + cell_diag, c))
                            {
                                let ix = ((hx - stock_min[0]) / dx).floor() as isize;
                                let iy = ((hy - stock_min[1]) / dy).floor() as isize;
                                if ix >= 0 && ix < nx as isize && iy >= 0 && iy < ny as isize {
                                    let idx = (iy as usize) * nx + (ix as usize);
                                    let cx = stock_min[0] + (ix as f64 + 0.5) * dx;
                                    let cy = stock_min[1] + (iy as f64 + 0.5) * dy;
                                    let dist_c = (cx - hx).hypot(cy - hy);
                                    let expected_cell_z = if tool_r < 0.5 * cell_diag {
                                        z_bot.max(stock_min[2])
                                    } else {
                                        tip_shape
                                            .z_at_radius(z_bot, dist_c.min(tool_r))
                                            .max(stock_min[2])
                                    };
                                    if expected_cell_z < target_max_z[idx] {
                                        target_max_z[idx] = expected_cell_z;
                                        target_feat_idx[idx] = fidx;
                                    }
                                }
                            }
                        }
                    }
                }
                "profile_outside" => {
                    let z_top = q_val(op.fields.get("z_top"), &[Dimension::Length]).unwrap_or(0.0);
                    let z_bot = q_val(op.fields.get("z_bottom"), &[Dimension::Length])
                        .or_else(|| q_val(op.fields.get("depth"), &[Dimension::Length]).map(|d| z_top - d.abs()))
                        .unwrap_or(stock_min[2]);
                    let z_allow = if z_bot <= stock_min[2] + 0.15 {
                        stock_min[2]
                    } else {
                        z_bot
                    };
                    if let Some(cname) = op
                        .fields
                        .get("contour")
                        .or_else(|| op.fields.get("boundary"))
                        .and_then(EvalVal::as_str)
                    {
                        if let Some(cont) = prog.contours.get(cname).and_then(eval_contour_to_cad) {
                            let cad = transform_and_shift_cad_contour(&cont, &op.transform, datum_shift);
                            let m = 1.5 * cell_diag;
                            for iy in 0..ny {
                                let cy = stock_min[1] + (iy as f64 + 0.5) * dy;
                                let row = iy * nx;
                                for ix in 0..nx {
                                    let cx = stock_min[0] + (ix as f64 + 0.5) * dx;
                                    if cad_contour_signed_dist(cx, cy, &cad) >= -m {
                                        min_allowed_z[row + ix] = min_allowed_z[row + ix].min(z_allow);
                                    }
                                }
                            }
                        }
                    } else if let Some(path_val) = op.fields.get("path") {
                        // Inline open path (`EvalVal::LinePath` or list/call):
                        // relax min_allowed_z along the tool sweep band around the path (and outer trim strip).
                        let mut pts: Vec<[f64; 2]> = Vec::new();
                        match path_val {
                            EvalVal::LinePath { start, end } => {
                                let (sx, sy) = op.transform.apply_xy(start.0, start.1);
                                let (ex, ey) = op.transform.apply_xy(end.0, end.1);
                                pts.push([sx + datum_shift[0], sy + datum_shift[1]]);
                                pts.push([ex + datum_shift[0], ey + datum_shift[1]]);
                            }
                            EvalVal::Call { kwargs, .. } => {
                                for key in ["from", "to", "start", "end"] {
                                    if let Some(EvalVal::Tuple(t)) = kwargs.get(key) {
                                        if t.len() >= 2 {
                                            if let (Some(px), Some(py)) = (
                                                q_val(Some(&t[0]), &[Dimension::Length]),
                                                q_val(Some(&t[1]), &[Dimension::Length]),
                                            ) {
                                                let (tx, ty) = op.transform.apply_xy(px, py);
                                                pts.push([tx + datum_shift[0], ty + datum_shift[1]]);
                                            }
                                        }
                                    }
                                }
                            }
                            EvalVal::List(items) => {
                                for it in items {
                                    if let EvalVal::Tuple(t) = it {
                                        if t.len() >= 2 {
                                            if let (Some(px), Some(py)) = (
                                                q_val(Some(&t[0]), &[Dimension::Length]),
                                                q_val(Some(&t[1]), &[Dimension::Length]),
                                            ) {
                                                let (tx, ty) = op.transform.apply_xy(px, py);
                                                pts.push([tx + datum_shift[0], ty + datum_shift[1]]);
                                            }
                                        }
                                    }
                                }
                            }
                            _ => {}
                        }
                        if pts.len() >= 2 {
                            let band = tool_dia + 2.0 * cell_diag;
                            // For an inline outer wall trim (e.g. Y = ±35mm or X = ±58mm), also extend
                            // to the outer stock edge on the side of the line facing away from the stock center.
                            let stock_cx = 0.5 * (stock_min[0] + stock_max[0]);
                            let stock_cy = 0.5 * (stock_min[1] + stock_max[1]);
                            let mut bx0 = f64::INFINITY;
                            let mut bx1 = f64::NEG_INFINITY;
                            let mut by0 = f64::INFINITY;
                            let mut by1 = f64::NEG_INFINITY;
                            for p in &pts {
                                bx0 = bx0.min(p[0]);
                                bx1 = bx1.max(p[0]);
                                by0 = by0.min(p[1]);
                                by1 = by1.max(p[1]);
                            }
                            let is_horiz = pts.len() == 2 && (pts[0][1] - pts[1][1]).abs() < 1e-3;
                            let is_vert = pts.len() == 2 && (pts[0][0] - pts[1][0]).abs() < 1e-3;
                            let (gx0, gx1, gy0, gy1) = if is_horiz {
                                let yline = pts[0][1];
                                if yline >= stock_cy {
                                    (stock_min[0], stock_max[0], yline - band, stock_max[1])
                                } else {
                                    (stock_min[0], stock_max[0], stock_min[1], yline + band)
                                }
                            } else if is_vert {
                                let xline = pts[0][0];
                                if xline >= stock_cx {
                                    (xline - band, stock_max[0], stock_min[1], stock_max[1])
                                } else {
                                    (stock_min[0], xline + band, stock_min[1], stock_max[1])
                                }
                            } else {
                                (bx0 - band, bx1 + band, by0 - band, by1 + band)
                            };
                            if let Some((ix0, ix1, iy0, iy1)) = bbox_to_grid(gx0, gx1, gy0, gy1) {
                                for iy in iy0..=iy1 {
                                    let cy = stock_min[1] + (iy as f64 + 0.5) * dy;
                                    let row = iy * nx;
                                    for ix in ix0..=ix1 {
                                        let cx = stock_min[0] + (ix as f64 + 0.5) * dx;
                                        let in_outer_trim = is_horiz || is_vert
                                            || contour_edge_distance_open(cx, cy, &pts) <= band;
                                        if in_outer_trim {
                                            min_allowed_z[row + ix] = min_allowed_z[row + ix].min(z_allow);
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                "profile_inside" | "edge_break" | "t_slot" | "engrave" | "thread_mill" | "adaptive" | "level_rough" | "flat" => {
                    let z_top = q_val(op.fields.get("z_top"), &[Dimension::Length])
                        .or_else(|| q_val(op.fields.get("z_face"), &[Dimension::Length]))
                        .unwrap_or(0.0);
                    let z_bot = if op.kind == "edge_break" {
                        let sz = q_val(op.fields.get("size"), &[Dimension::Length]).unwrap_or(0.5);
                        z_top - sz - tool_r - 1.0
                    } else {
                        q_val(op.fields.get("z_bottom"), &[Dimension::Length])
                            .or_else(|| q_val(op.fields.get("depth"), &[Dimension::Length]).map(|d| z_top - d.abs()))
                            .unwrap_or(stock_min[2])
                    };
                    let z_allow = if z_bot <= stock_min[2] + 0.15 {
                        stock_min[2]
                    } else {
                        z_bot
                    };
                    if let Some(cname) = op
                        .fields
                        .get("contour")
                        .or_else(|| op.fields.get("boundary"))
                        .or_else(|| op.fields.get("path"))
                        .and_then(EvalVal::as_str)
                    {
                        if let Some(cont) = prog.contours.get(cname).and_then(eval_contour_to_cad) {
                            let cad = transform_and_shift_cad_contour(&cont, &op.transform, datum_shift);
                            let expand = tool_dia + 2.0 * cell_diag;
                            if let Some((bx0, bx1, by0, by1)) = cad_contour_bounds(&cad) {
                                if let Some((ix0, ix1, iy0, iy1)) = bbox_to_grid(
                                    bx0 - expand,
                                    bx1 + expand,
                                    by0 - expand,
                                    by1 + expand,
                                ) {
                                    for iy in iy0..=iy1 {
                                        let cy = stock_min[1] + (iy as f64 + 0.5) * dy;
                                        let row = iy * nx;
                                        for ix in ix0..=ix1 {
                                            let cx = stock_min[0] + (ix as f64 + 0.5) * dx;
                                            let sd = cad_contour_signed_dist(cx, cy, &cad);
                                            let in_band = if op.kind == "edge_break" {
                                                sd.abs() <= expand
                                            } else {
                                                sd <= expand
                                            };
                                            if in_band {
                                                min_allowed_z[row + ix] = min_allowed_z[row + ix].min(z_allow);
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    } else {
                        // Ops without a named contour (e.g. engrave text, thread_mill at points, flat):
                        // relax min_allowed_z around their point locations or full stock
                        let pts = crate::validator::resolve_op_points(op, prog);
                        if !pts.is_empty() {
                            let expand = tool_dia + 2.0 * cell_diag;
                            let e2 = expand * expand;
                            for (px_raw, py_raw) in pts {
                                let hx = px_raw + datum_shift[0];
                                let hy = py_raw + datum_shift[1];
                                if let Some((ix0, ix1, iy0, iy1)) =
                                    bbox_to_grid(hx - expand, hx + expand, hy - expand, hy + expand)
                                {
                                    for iy in iy0..=iy1 {
                                        let cy = stock_min[1] + (iy as f64 + 0.5) * dy;
                                        let row = iy * nx;
                                        for ix in ix0..=ix1 {
                                            let cx = stock_min[0] + (ix as f64 + 0.5) * dx;
                                            if (cx - hx).powi(2) + (cy - hy).powi(2) <= e2 {
                                                min_allowed_z[row + ix] = min_allowed_z[row + ix].min(z_allow);
                                            }
                                        }
                                    }
                                }
                            }
                        } else {
                            for v in &mut min_allowed_z {
                                *v = v.min(z_allow);
                            }
                        }
                    }
                }
                _ => {}
            }
        }
    }

    if features.is_empty() {
        return MillDimensionalAudit::default();
    }

    let mut ridge_accs: Vec<AuditFeatureAcc> = (0..features.len()).map(|_| AuditFeatureAcc::default()).collect();
    let mut gouge_accs: Vec<AuditFeatureAcc> = (0..features.len()).map(|_| AuditFeatureAcc::default()).collect();

    // Single fast O(N) pass over the final heightfield
    for iy in 0..ny {
        let cy = stock_min[1] + (iy as f64 + 0.5) * dy;
        let row = iy * nx;
        for ix in 0..nx {
            let idx = row + ix;
            let fidx = target_feat_idx[idx];
            if fidx == u16::MAX || initial_void.get(idx).copied().unwrap_or(false) {
                continue;
            }
            let h = heights[idx];
            let bot = bottom_z[idx];
            let tgt = target_max_z[idx];
            let fi = fidx as usize;

            // Unmachined ridge check (> 0.05 mm above target inside machinable region)
            if h > bot + 0.04 && h > tgt + 0.05 {
                let dev = h - tgt;
                let acc = &mut ridge_accs[fi];
                acc.area_mm2 += cell_area;
                if dev > acc.worst_dev {
                    acc.worst_dev = dev;
                    acc.worst_x = stock_min[0] + (ix as f64 + 0.5) * dx;
                    acc.worst_y = cy;
                    acc.worst_actual_z = h;
                    acc.worst_target_z = tgt;
                }
            }

            // Floor gouge check (> 0.025 mm below deepest allowed feature floor)
            let min_ok = min_allowed_z[idx];
            if min_ok.is_finite()
                && min_ok > stock_min[2] + 0.15
                && min_ok > bot + 0.15
                && h < min_ok - 0.025
            {
                let dev = min_ok - h;
                let acc = &mut gouge_accs[fi];
                acc.area_mm2 += cell_area;
                if dev > acc.worst_dev {
                    acc.worst_dev = dev;
                    acc.worst_x = stock_min[0] + (ix as f64 + 0.5) * dx;
                    acc.worst_y = cy;
                    acc.worst_actual_z = h;
                    acc.worst_target_z = min_ok;
                }
            }
        }
    }

    let mut unmachined_ridges = Vec::new();
    let mut floor_gouges = Vec::new();

    for (fi, meta) in features.into_iter().enumerate() {
        let ra = &ridge_accs[fi];
        if ra.worst_dev > 0.05 {
            unmachined_ridges.push(DimensionalAuditFinding {
                kind: "unmachined_ridge".into(),
                feature_kind: meta.feature_kind.clone(),
                step_index: meta.step_index,
                step_title: meta.step_title.clone(),
                source_line: meta.source_line,
                x: r2(ra.worst_x),
                y: r2(ra.worst_y),
                actual_z_mm: r3(ra.worst_actual_z),
                target_z_mm: r3(ra.worst_target_z),
                deviation_mm: r3(ra.worst_dev),
                area_mm2: r2(ra.area_mm2),
                message: format!(
                    "Unmachined ridge on {} floor: final Z={:.3}mm is +{:.3}mm above target Z={:.3}mm at ({:.1}, {:.1})mm ({:.1}mm²).",
                    meta.feature_kind,
                    ra.worst_actual_z,
                    ra.worst_dev,
                    ra.worst_target_z,
                    ra.worst_x,
                    ra.worst_y,
                    ra.area_mm2
                ),
            });
        }
        let ga = &gouge_accs[fi];
        if ga.worst_dev > 0.025 {
            floor_gouges.push(DimensionalAuditFinding {
                kind: "floor_gouge".into(),
                feature_kind: meta.feature_kind.clone(),
                step_index: meta.step_index,
                step_title: meta.step_title.clone(),
                source_line: meta.source_line,
                x: r2(ga.worst_x),
                y: r2(ga.worst_y),
                actual_z_mm: r3(ga.worst_actual_z),
                target_z_mm: r3(ga.worst_target_z),
                deviation_mm: r3(ga.worst_dev),
                area_mm2: r2(ga.area_mm2),
                message: format!(
                    "Floor gouge on {}: final Z={:.3}mm is -{:.3}mm below target floor Z={:.3}mm at ({:.1}, {:.1})mm ({:.1}mm²).",
                    meta.feature_kind,
                    ga.worst_actual_z,
                    ga.worst_dev,
                    ga.worst_target_z,
                    ga.worst_x,
                    ga.worst_y,
                    ga.area_mm2
                ),
            });
        }
    }

    MillDimensionalAudit {
        unmachined_ridges,
        floor_gouges,
    }
}

fn cad_contour_area(c: &CadContour2D) -> f64 {
    match c {
        CadContour2D::Circle { dia, .. } => std::f64::consts::PI * (dia * 0.5).powi(2),
        CadContour2D::Rect { w, h, .. } => (w * h).abs(),
        CadContour2D::Polygon { pts } => {
            if pts.len() < 3 {
                return 0.0;
            }
            let mut sum = 0.0;
            let n = pts.len();
            for i in 0..n {
                let j = (i + 1) % n;
                sum += pts[i][0] * pts[j][1] - pts[j][0] * pts[i][1];
            }
            0.5 * sum.abs()
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn apply_breakthrough_bbox(
    heights: &mut [f64],
    breakthrough_z: &[f64],
    stock_min: [f64; 3],
    dx: f64,
    dy: f64,
    nx: usize,
    ny: usize,
    x_lo: f64,
    x_hi: f64,
    y_lo: f64,
    y_hi: f64,
    z_floor: f64,
) {
    let ix0 = (((x_lo - stock_min[0]) / dx).floor() as isize).clamp(0, (nx - 1) as isize) as usize;
    let ix1 = (((x_hi - stock_min[0]) / dx).ceil() as isize).clamp(0, (nx - 1) as isize) as usize;
    let iy0 = (((y_lo - stock_min[1]) / dy).floor() as isize).clamp(0, (ny - 1) as isize) as usize;
    let iy1 = (((y_hi - stock_min[1]) / dy).ceil() as isize).clamp(0, (ny - 1) as isize) as usize;
    for iy in iy0..=iy1 {
        let row = iy * nx;
        for ix in ix0..=ix1 {
            let idx = row + ix;
            let bt = breakthrough_z[idx];
            if bt.is_finite() && heights[idx] <= bt + 0.05 {
                heights[idx] = z_floor;
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn summarize_finished_mill_geom(
    initial_z_top: f64,
    events: &[CadMillEvent],
    inherited_outers: &[CadInheritedOuter],
    inherited_same_side: bool,
    inherited_bottom_pockets: &[CadInheritedPocket],
    inherited_through_pockets: &[CadInheritedPocket],
    inherited_through_holes: &[CadInheritedHole],
    inherited_blind_holes: &[CadInheritedBlindHole],
    orientation: String,
    rot: crate::motion::Mat3i,
    stock_min: [f64; 3],
    stock_max: [f64; 3],
    raw_stock_center: [f64; 3],
    nx: usize,
    ny: usize,
    top_z: Vec<f64>,
    bottom_z: Vec<f64>,
    datum_shift: [f64; 2],
) -> FinishedMillSetupGeom {
    let mut final_top_z = initial_z_top;
    for ev in events {
        if let CadMillEvent::Face { z_new, .. } = ev {
            if *z_new < final_top_z {
                final_top_z = *z_new;
            }
        }
    }

    // Preserve ALL distinct outer_profile contours in insertion order (merging inherited + current)
    let mut outer_order: Vec<String> = Vec::new();
    let mut outer_map: HashMap<String, (CadContour2D, f64, f64)> = HashMap::new();
    let mut upsert_outer = |contour: &CadContour2D, z_top: f64, z_bottom: f64| {
        let key = serde_json::to_string(contour).unwrap_or_default();
        if let Some(entry) = outer_map.get_mut(&key) {
            entry.1 = entry.1.max(z_top);
            entry.2 = entry.2.min(z_bottom);
        } else {
            outer_order.push(key.clone());
            outer_map.insert(key, (contour.clone(), z_top, z_bottom));
        }
    };
    for io in inherited_outers {
        upsert_outer(&io.contour, io.z_top, io.z_bottom);
    }

    // Preserve pocket insertion order while deduplicating by (boundary JSON, on_bottom)
    let mut pocket_order: Vec<(String, bool)> = Vec::new();
    let mut pocket_map: HashMap<(String, bool), (CadContour2D, Vec<CadContour2D>, f64, f64, bool, Vec<String>)> =
        HashMap::new();
    let mut upsert_pocket = |boundary: &CadContour2D,
                             islands: &[CadContour2D],
                             z_top: f64,
                             z_bottom: f64,
                             on_bottom: bool,
                             open_sides: &[String]| {
        let key = (serde_json::to_string(boundary).unwrap_or_default(), on_bottom);
        if let Some(entry) = pocket_map.get_mut(&key) {
            entry.2 = entry.2.max(z_top);
            entry.3 = entry.3.min(z_bottom);
            if !islands.is_empty() {
                entry.1 = islands.to_vec();
            }
            if !open_sides.is_empty() {
                entry.5 = open_sides.to_vec();
            }
        } else {
            pocket_order.push(key.clone());
            pocket_map.insert(
                key,
                (
                    boundary.clone(),
                    islands.to_vec(),
                    z_top,
                    z_bottom,
                    on_bottom,
                    open_sides.to_vec(),
                ),
            );
        }
    };
    for tp in inherited_through_pockets {
        upsert_pocket(&tp.boundary, &tp.islands, final_top_z, stock_min[2], false, &tp.open_sides);
    }
    for bp in inherited_bottom_pockets {
        let on_bottom = !inherited_same_side
            || (bp.z_bottom <= stock_min[2] + 0.1 && bp.z_top < final_top_z - 0.5);
        upsert_pocket(&bp.boundary, &bp.islands, bp.z_top, bp.z_bottom, on_bottom, &bp.open_sides);
    }

    let mut raw_holes: Vec<FinishedMillHole> = Vec::new();
    let full_depth = (final_top_z - stock_min[2]).max(1.0);
    for th in inherited_through_holes {
        raw_holes.push(FinishedMillHole {
            x: th.x,
            y: th.y,
            dia: th.dia,
            z_top: final_top_z,
            depth: full_depth,
            z_bottom: stock_min[2],
            is_through: true,
            on_bottom: false,
            tip_angle_deg: 180.0,
        });
    }
    for bh in inherited_blind_holes {
        let z_bot = bh.z_top - bh.depth;
        raw_holes.push(FinishedMillHole {
            x: bh.x,
            y: bh.y,
            dia: bh.dia,
            z_top: bh.z_top,
            depth: bh.depth,
            z_bottom: z_bot,
            is_through: false,
            on_bottom: !inherited_same_side,
            tip_angle_deg: bh.tip_angle_deg.unwrap_or(180.0),
        });
    }

    for ev in events {
        match ev {
            CadMillEvent::OuterProfile {
                contour,
                z_top,
                z_bottom,
                ..
            } => {
                upsert_outer(contour, *z_top, *z_bottom);
            }
            CadMillEvent::Pocket {
                boundary,
                islands,
                z_top,
                z_bottom,
                open_sides,
                ..
            } => {
                upsert_pocket(boundary, islands, *z_top, *z_bottom, false, open_sides);
            }
            CadMillEvent::Hole {
                x,
                y,
                z_top,
                depth,
                dia,
                hole_kind,
                tip_angle_deg,
                ..
            } => {
                if matches!(hole_kind.as_str(), "drill" | "bore" | "ream" | "tap" | "thread_mill") {
                    let z_bot = *z_top - *depth;
                    raw_holes.push(FinishedMillHole {
                        x: *x,
                        y: *y,
                        dia: *dia,
                        z_top: *z_top,
                        depth: *depth,
                        z_bottom: z_bot,
                        is_through: false,
                        on_bottom: false,
                        tip_angle_deg: *tip_angle_deg,
                    });
                }
            }
            _ => {}
        }
    }

    // Deduplicate coaxial holes on the same side while preserving distinct stepped diameters
    // (e.g. wider counterbore + narrower deeper shaft) and pruning strictly enveloped steps.
    let mut holes: Vec<FinishedMillHole> = Vec::new();
    for h in raw_holes {
        if let Some(existing) = holes.iter_mut().find(|e| {
            (e.x - h.x).abs() < 0.15
                && (e.y - h.y).abs() < 0.15
                && e.on_bottom == h.on_bottom
                && (e.dia - h.dia).abs() < 0.1
        }) {
            existing.dia = existing.dia.max(h.dia);
            existing.z_top = existing.z_top.max(h.z_top);
            existing.z_bottom = existing.z_bottom.min(h.z_bottom);
            existing.depth = (existing.z_top - existing.z_bottom).max(existing.depth.max(h.depth));
            existing.is_through = existing.is_through || h.is_through;
            if h.tip_angle_deg > existing.tip_angle_deg {
                existing.tip_angle_deg = h.tip_angle_deg;
            }
        } else {
            holes.push(h);
        }
    }
    let snapshot = holes.clone();
    holes.retain(|h| {
        !snapshot.iter().any(|o| {
            !std::ptr::eq(h, o)
                && (o.x - h.x).abs() < 0.15
                && (o.y - h.y).abs() < 0.15
                && o.on_bottom == h.on_bottom
                && o.dia > h.dia + 0.05
                && o.z_top >= h.z_top - 0.05
                && o.z_bottom <= h.z_bottom + 0.05
        })
    });
    holes.sort_by(|a, b| {
        a.x.total_cmp(&b.x)
            .then_with(|| a.y.total_cmp(&b.y))
            .then_with(|| b.dia.total_cmp(&a.dia))
    });

    let outers: Vec<(CadContour2D, f64, f64)> = outer_order
        .into_iter()
        .filter_map(|k| outer_map.remove(&k))
        .collect();
    let mut outer: Option<CadContour2D> = None;
    let mut outer_area: f64 = -1.0;
    let mut outer_z_bottom: Option<f64> = None;
    for (c, _, zb) in &outers {
        let area = cad_contour_area(c);
        if area >= outer_area - 1e-3 {
            outer = Some(c.clone());
            outer_area = area;
            outer_z_bottom = Some(*zb);
        }
    }

    let pockets = pocket_order
        .into_iter()
        .filter_map(|k| pocket_map.remove(&k))
        .collect();

    // When replaying raw G-code (`events` empty), derive faced top Z directly from the
    // simulated heightfield so 180° flip carryover matches compiler simulation 1:1.
    if events.is_empty() && !top_z.is_empty() && top_z.len() == bottom_z.len() {
        let mut max_solid_top = f64::NEG_INFINITY;
        for (&tz, &bz) in top_z.iter().zip(bottom_z.iter()) {
            if tz > bz + 0.04 && tz > max_solid_top {
                max_solid_top = tz;
            }
        }
        if max_solid_top.is_finite() {
            final_top_z = final_top_z.min(max_solid_top);
        }
    }

    FinishedMillSetupGeom {
        outer,
        outer_z_bottom,
        outers,
        pockets,
        holes,
        removed_top_alw: (initial_z_top - final_top_z).max(0.0),
        orientation,
        rot,
        stock_min,
        stock_max,
        raw_stock_center,
        nx,
        ny,
        top_z,
        bottom_z,
        datum_shift,
    }
}

/// Find a guaranteed interior 2D point for any `CadContour2D` (including concave L-bracket polygons)
/// used to anchor the main part body during 3D connected-component scrap pruning.
fn cad_contour_interior_point(c: &CadContour2D) -> Option<(f64, f64)> {
    match c {
        CadContour2D::Rect { cx, cy, .. } | CadContour2D::Circle { cx, cy, .. } => Some((*cx, *cy)),
        CadContour2D::Polygon { pts } => {
            if pts.len() < 3 {
                return None;
            }
            let n = pts.len() as f64;
            let cx = pts.iter().map(|p| p[0]).sum::<f64>() / n;
            let cy = pts.iter().map(|p| p[1]).sum::<f64>() / n;
            if point_in_cad_contour(cx, cy, c) {
                return Some((cx, cy));
            }
            let y_min = pts.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
            let y_max = pts.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max);
            if !y_min.is_finite() || !y_max.is_finite() || y_max - y_min <= 1e-6 {
                return Some((pts[0][0], pts[0][1]));
            }
            for &frac in &[0.5, 0.25, 0.75, 0.15, 0.85] {
                let y = y_min + frac * (y_max - y_min);
                let mut xs: Vec<f64> = Vec::new();
                let m = pts.len();
                for i in 0..m {
                    let a = pts[i];
                    let b = pts[(i + 1) % m];
                    if (a[1] > y) != (b[1] > y) {
                        let t = (y - a[1]) / (b[1] - a[1]);
                        xs.push(a[0] + t * (b[0] - a[0]));
                    }
                }
                xs.sort_by(|a, b| a.total_cmp(b));
                for pair in xs.chunks_exact(2) {
                    if pair[1] - pair[0] > 1e-4 {
                        let xm = 0.5 * (pair[0] + pair[1]);
                        if point_in_cad_contour(xm, y, c) {
                            return Some((xm, y));
                        }
                    }
                }
            }
            Some((pts[0][0], pts[0][1]))
        }
    }
}

/// Derive `SetupFrame3D`'s `raw_top_z` using unified canonical machined planes (matching
/// `datum_frame.rs`'s `CanonicalMachinedPlanes` and `compiler_mill3.rs`'s `ipw_vol_frame`):
/// accounts for both prior full-face `face_mill` AND prior perpendicular `profile_outside`
/// trimming on the setup's up-face, while respecting `z_zero: stock_top` vs `finished_top_face`.
pub(crate) fn resolve_setup_volumetric_raw_top_z(
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
    setup_rot: crate::motion::Mat3i,
    stock_max_z: f64,
) -> f64 {
    let setup_z_top = stock_max_z.max(0.0);

    let raw_bounds: Option<([f64; 3], [f64; 3])> = if let Some(EvalVal::Tuple(t)) = prog.stock.get("size") {
        if t.len() >= 2 {
            let sx = q_val(t.first(), &[Dimension::Length]).unwrap_or(100.0).abs().max(1.0);
            let sy = q_val(t.get(1), &[Dimension::Length]).unwrap_or(100.0).abs().max(1.0);
            let sz = if t.len() >= 3 {
                q_val(t.get(2), &[Dimension::Length]).unwrap_or(20.0).abs().max(1.0)
            } else {
                20.0
            };
            Some(([-sx * 0.5, -sy * 0.5, -sz * 0.5], [sx * 0.5, sy * 0.5, sz * 0.5]))
        } else {
            None
        }
    } else if let Some(poly) = extract_stock_polygon(prog) {
        polygon_bounds(&poly).map(|(x0, x1, y0, y1)| {
            let sz = q_val(
                prog.stock.get("thickness").or_else(|| prog.stock.get("height")),
                &[Dimension::Length],
            )
            .unwrap_or(25.0)
            .abs()
            .max(1.0);
            ([x0, y0, -sz * 0.5], [x1, y1, sz * 0.5])
        })
    } else {
        None
    };

    let Some((raw_min, raw_max)) = raw_bounds else {
        return setup_z_top;
    };

    let rot_axes = |rot: crate::motion::Mat3i| -> ([usize; 3], [i8; 3]) {
        let mut ax = [0usize; 3];
        let mut sgn = [1i8; 3];
        for k in 0..3 {
            for r in 0..3 {
                if rot[r][k] != 0 {
                    ax[k] = r;
                    sgn[k] = rot[r][k];
                    break;
                }
            }
        }
        (ax, sgn)
    };

    let resolved_oris = crate::motion::resolve_setup_orientations(&prog.setups);
    let rot_for = |s: &ExpandedSetup| -> crate::motion::Mat3i {
        resolved_oris
            .iter()
            .find(|o| o.setup_index == s.index)
            .map(|o| o.rot)
            .unwrap_or_else(|| crate::motion::default_rotation_for_axis(&s.orientation))
    };

    let mut cur_min = raw_min;
    let mut cur_max = raw_max;
    let mut min_machined = [false; 3];
    let mut max_machined = [false; 3];
    let mut min_face_milled = [false; 3];
    let mut max_face_milled = [false; 3];

    let mut prior_setups: Vec<&ExpandedSetup> = prog
        .setups
        .iter()
        .filter(|s| s.index < exp_setup.index)
        .collect();
    prior_setups.sort_by_key(|s| s.index);

    for prev in prior_setups {
        let prev_rot = rot_for(prev);
        let (ax, sgn) = rot_axes(prev_rot);
        let proj_bounds = |mn: [f64; 3], mx: [f64; 3]| -> [f64; 4] {
            let p = |k: usize| {
                let a = ax[k];
                if sgn[k] > 0 { (mn[a], mx[a]) } else { (-mx[a], -mn[a]) }
            };
            let (x0, x1) = p(0);
            let (y0, y1) = p(1);
            [x0, x1, y0, y1]
        };
        let raw_xy = proj_bounds(raw_min, raw_max);
        let cur_xy = proj_bounds(cur_min, cur_max);

        // 1. Collect island contour names in `prev`
        let mut prev_islands: HashSet<String> = HashSet::new();
        for st in &prev.steps {
            for op in &st.ops {
                if matches!(op.kind.as_str(), "pocket" | "rest_pocket") {
                    if let Some(EvalVal::List(isls)) = op.fields.get("islands") {
                        for it in isls {
                            if let Some(s) = it.as_str() {
                                prev_islands.insert(s.to_string());
                            }
                        }
                    }
                }
            }
        }

        // 2. Scan `profile_outside` ops in `prev`
        let mut by_contour: HashMap<String, (f64, [Option<(f64, f64)>; 4])> = HashMap::new();
        for st in &prev.steps {
            for op in &st.ops {
                if op.kind != "profile_outside" {
                    continue;
                }
                let Some(cname) = op.fields.get("contour").and_then(EvalVal::as_str) else {
                    continue;
                };
                if prev_islands.contains(cname) {
                    continue;
                }
                let Some(cont) = prog.contours.get(cname) else {
                    continue;
                };
                let Some(poly) = crate::geom2d::contour_to_polygon(cont) else {
                    continue;
                };
                let pts: Vec<(f64, f64)> = poly
                    .into_iter()
                    .map(|(x, y)| op.transform.apply_xy(x, y))
                    .collect();
                let Some((x0, x1, y0, y1)) = polygon_bounds(&pts) else {
                    continue;
                };
                let area = (x1 - x0).max(0.0) * (y1 - y0).max(0.0);
                if area <= 1e-6 {
                    continue;
                }
                let leave_w = q_val(op.fields.get("leave_wall"), &[Dimension::Length])
                    .unwrap_or(0.0)
                    .max(0.0);
                let (cut_l, cut_r, cut_f, cut_b) = match op.fields.get("sides") {
                    Some(EvalVal::List(items)) if !items.is_empty() => {
                        let (mut l, mut r, mut f, mut b) = (false, false, false, false);
                        for it in items {
                            if let Some(s) = it.as_str() {
                                match s.trim().to_ascii_lowercase().as_str() {
                                    "all" => { l = true; r = true; f = true; b = true; }
                                    "x_ends" => { l = true; r = true; }
                                    "left" | "-x" => { l = true; }
                                    "right" | "+x" => { r = true; }
                                    "y_ends" => { f = true; b = true; }
                                    "front" | "-y" => { f = true; }
                                    "rear" | "back" | "+y" => { b = true; }
                                    _ => {}
                                }
                            }
                        }
                        if !(l || r || f || b) { (true, true, true, true) } else { (l, r, f, b) }
                    }
                    Some(v) => match v.as_str().map(|s| s.trim().to_ascii_lowercase()).as_deref() {
                        Some("x_ends") => (true, true, false, false),
                        Some("left" | "-x") => (true, false, false, false),
                        Some("right" | "+x") => (false, true, false, false),
                        Some("y_ends") => (false, false, true, true),
                        Some("front" | "-y") => (false, false, true, false),
                        Some("rear" | "back" | "+y") => (false, false, false, true),
                        _ => (true, true, true, true),
                    },
                    None => (true, true, true, true),
                };
                let entry = by_contour.entry(cname.to_string()).or_insert((area, [None; 4]));
                if area > entry.0 {
                    entry.0 = area;
                }
                let side_updates = [
                    (cut_l, 0usize, x0 - leave_w),
                    (cut_r, 1usize, x1 + leave_w),
                    (cut_f, 2usize, y0 - leave_w),
                    (cut_b, 3usize, y1 + leave_w),
                ];
                for (enabled, idx, coord) in side_updates {
                    if !enabled {
                        continue;
                    }
                    let replace = match entry.1[idx] {
                        None => true,
                        Some((prev_lw, _)) => leave_w < prev_lw - 1e-9,
                    };
                    if replace {
                        entry.1[idx] = Some((leave_w, coord));
                    }
                }
            }
        }
        let best_profile_sides: Option<[Option<(f64, f64)>; 4]> = by_contour
            .into_values()
            .max_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, sides)| sides);

        let mut eff_face_xy = cur_xy;
        if let Some(sides) = best_profile_sides {
            if let Some((_, lx)) = sides[0] { eff_face_xy[0] = eff_face_xy[0].max(lx); }
            if let Some((_, rx)) = sides[1] { eff_face_xy[1] = eff_face_xy[1].min(rx); }
            if let Some((_, fy)) = sides[2] { eff_face_xy[2] = eff_face_xy[2].max(fy); }
            if let Some((_, ry)) = sides[3] { eff_face_xy[3] = eff_face_xy[3].min(ry); }
        }

        // 3. Scan full-face `face_mill` ops in `prev`
        let mut fm_max_from_z: Option<f64> =
            q_val(prev.workholding.get("_ms_max_initial_stock_z"), &[Dimension::Length])
                .filter(|&z| z > 0.0);
        let mut fm_min_to_z: Option<f64> = None;
        let mut has_full_face_mill = false;
        for st in &prev.steps {
            for op in &st.ops {
                if op.kind != "face_mill" {
                    continue;
                }
                if op.fields.contains_key("boundary") || op.fields.contains_key("contour") {
                    let Some((bx0, bx1, by0, by1)) =
                        crate::workholding_stages::face_mill_boundary_bounds(prog, op, "climb")
                    else {
                        continue;
                    };
                    let covers_full = bx0 <= eff_face_xy[0] + 0.5
                        && bx1 >= eff_face_xy[1] - 0.5
                        && by0 <= eff_face_xy[2] + 0.5
                        && by1 >= eff_face_xy[3] - 0.5;
                    if !covers_full {
                        continue;
                    }
                }
                let op_fz = q_val(op.fields.get("from_z"), &[Dimension::Length]).unwrap_or(0.0);
                let op_tz = q_val(op.fields.get("to_z"), &[Dimension::Length]).unwrap_or(0.0);
                if let Some(EvalVal::List(stage_items)) = op.fields.get("stage_z") {
                    for it in stage_items {
                        if let EvalVal::Call { kwargs, .. } = it {
                            if kwargs.get("skip").and_then(EvalVal::as_bool).unwrap_or(false) {
                                if let Some(az) = q_val(kwargs.get("already_at_z"), &[Dimension::Length]) {
                                    fm_min_to_z = Some(fm_min_to_z.map_or(az, |m| m.min(az)));
                                    has_full_face_mill = true;
                                }
                            } else {
                                let sfz = q_val(kwargs.get("from_z"), &[Dimension::Length]).unwrap_or(op_fz);
                                let stz = q_val(kwargs.get("to_z"), &[Dimension::Length]).unwrap_or(op_tz);
                                if sfz >= stz - 1e-6 {
                                    fm_max_from_z = Some(fm_max_from_z.map_or(sfz, |m| m.max(sfz)));
                                    fm_min_to_z = Some(fm_min_to_z.map_or(stz, |m| m.min(stz)));
                                    has_full_face_mill = true;
                                }
                            }
                        }
                    }
                } else if op_fz >= op_tz - 1e-6 {
                    fm_max_from_z = Some(fm_max_from_z.map_or(op_fz, |m| m.max(op_fz)));
                    fm_min_to_z = Some(fm_min_to_z.map_or(op_tz, |m| m.min(op_tz)));
                    has_full_face_mill = true;
                }
            }
        }
        if has_full_face_mill {
            if let Some(tz) = fm_min_to_z {
                let initial_top_z = fm_max_from_z.unwrap_or(0.0).max(0.0);
                let removed = (initial_top_z - tz).max(0.0);
                let up_axis = ax[2];
                if sgn[2] > 0 {
                    let base = if max_face_milled[up_axis] { cur_max[up_axis] } else { raw_max[up_axis] };
                    cur_max[up_axis] = (base - removed).min(cur_max[up_axis]).max(cur_min[up_axis]);
                    max_machined[up_axis] = true;
                    max_face_milled[up_axis] = true;
                } else {
                    let base = if min_face_milled[up_axis] { cur_min[up_axis] } else { raw_min[up_axis] };
                    cur_min[up_axis] = (base + removed).max(cur_min[up_axis]).min(cur_max[up_axis]);
                    min_machined[up_axis] = true;
                    min_face_milled[up_axis] = true;
                }
            }
        }

        // 4. Project `prev`'s outer `profile_outside` walls into canonical planes
        if let Some(sides) = best_profile_sides {
            if let Some((_, lx)) = sides[0] {
                if lx >= raw_xy[0] - 0.5 && lx < raw_xy[1] {
                    let a = ax[0];
                    if sgn[0] > 0 {
                        cur_min[a] = cur_min[a].max(lx).min(cur_max[a]);
                        min_machined[a] = true;
                    } else {
                        cur_max[a] = cur_max[a].min(-lx).max(cur_min[a]);
                        max_machined[a] = true;
                    }
                }
            }
            if let Some((_, rx)) = sides[1] {
                if rx <= raw_xy[1] + 0.5 && rx > raw_xy[0] {
                    let a = ax[0];
                    if sgn[0] > 0 {
                        cur_max[a] = cur_max[a].min(rx).max(cur_min[a]);
                        max_machined[a] = true;
                    } else {
                        cur_min[a] = cur_min[a].max(-rx).min(cur_max[a]);
                        min_machined[a] = true;
                    }
                }
            }
            if let Some((_, fy)) = sides[2] {
                if fy >= raw_xy[2] - 0.5 && fy < raw_xy[3] {
                    let a = ax[1];
                    if sgn[1] > 0 {
                        cur_min[a] = cur_min[a].max(fy).min(cur_max[a]);
                        min_machined[a] = true;
                    } else {
                        cur_max[a] = cur_max[a].min(-fy).max(cur_min[a]);
                        max_machined[a] = true;
                    }
                }
            }
            if let Some((_, ry)) = sides[3] {
                if ry <= raw_xy[3] + 0.5 && ry > raw_xy[2] {
                    let a = ax[1];
                    if sgn[1] > 0 {
                        cur_max[a] = cur_max[a].min(ry).max(cur_min[a]);
                        max_machined[a] = true;
                    } else {
                        cur_min[a] = cur_min[a].max(-ry).min(cur_max[a]);
                        min_machined[a] = true;
                    }
                }
            }
        }
    }

    let (cur_ax, cur_sgn) = rot_axes(setup_rot);
    let up_axis = cur_ax[2];
    let (prior_up_removed, prior_up_machined, prior_up_face_milled) = if cur_sgn[2] > 0 {
        (
            (raw_max[up_axis] - cur_max[up_axis]).max(0.0),
            max_machined[up_axis],
            max_face_milled[up_axis],
        )
    } else {
        (
            (cur_min[up_axis] - raw_min[up_axis]).max(0.0),
            min_machined[up_axis],
            min_face_milled[up_axis],
        )
    };

    let mut cur_face_top: Option<f64> =
        q_val(exp_setup.workholding.get("_ms_max_initial_stock_z"), &[Dimension::Length])
            .filter(|&z| z > 0.0);
    let mut cur_op_z_top: Option<f64> = None;
    for st in &exp_setup.steps {
        for op in &st.ops {
            if op.kind == "face_mill" {
                if let Some(fz) = q_val(op.fields.get("from_z"), &[Dimension::Length]) {
                    cur_face_top = Some(cur_face_top.map_or(fz, |p| p.max(fz)));
                }
                if let Some(EvalVal::List(items)) = op.fields.get("stage_z") {
                    for it in items {
                        if let EvalVal::Call { kwargs, .. } = it {
                            if !kwargs.get("skip").and_then(EvalVal::as_bool).unwrap_or(false) {
                                if let Some(fz) = q_val(kwargs.get("from_z"), &[Dimension::Length]) {
                                    cur_face_top = Some(cur_face_top.map_or(fz, |p| p.max(fz)));
                                }
                            }
                        }
                    }
                }
            }
            if let Some(zt) = q_val(op.fields.get("z_top"), &[Dimension::Length]) {
                cur_op_z_top = Some(cur_op_z_top.map_or(zt, |p| p.max(zt)));
            }
        }
    }

    let z_zero_str = exp_setup
        .datum
        .get("z_zero")
        .or_else(|| exp_setup.datum.get("z0"))
        .and_then(EvalVal::as_str)
        .unwrap_or("")
        .trim()
        .to_ascii_lowercase();
    let is_stock_top_z0 = matches!(
        z_zero_str.as_str(),
        "stock_top" | "top_of_stock" | "raw_top" | "raw_stock_top"
    );

    if prior_up_face_milled {
        if is_stock_top_z0
            && cur_face_top
                .or(cur_op_z_top)
                .is_some_and(|zt| zt <= -prior_up_removed + 0.05)
        {
            0.0
        } else {
            setup_z_top + prior_up_removed
        }
    } else if prior_up_machined && !is_stock_top_z0 {
        setup_z_top.max(prior_up_removed)
    } else {
        setup_z_top
    }
}

fn decode_cad_event(raw: &serde_json::Value, at_segment: usize, tool_r: f64) -> Option<CadMillEvent> {
    let mut obj = raw.as_object()?.clone();
    obj.insert("at_segment".to_string(), serde_json::json!(at_segment));
    if obj.get("kind").and_then(|v| v.as_str()) == Some("pocket")
        && !obj.contains_key("tool_rad")
        && tool_r > 0.0
    {
        obj.insert("tool_rad".to_string(), serde_json::json!(r2(tool_r)));
    }
    serde_json::from_value::<CadMillEvent>(serde_json::Value::Object(obj)).ok()
}

fn infer_mill_stock_box(
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
    sm: &SetupMotion,
    prev_geom: Option<&FinishedMillSetupGeom>,
    setup_rot: Option<crate::motion::Mat3i>,
    faced_by_face: &[f64; 6],
    active_revolved: Option<&crate::turning_geom::RevolvedBlankSpec>,
) -> ([f64; 3], [f64; 3], [f64; 3]) {
    let mut face_top: Option<f64> = q_val(exp_setup.workholding.get("_ms_max_initial_stock_z"), &[Dimension::Length])
        .filter(|&z| z > 0.0);
    let mut op_z_top: Option<f64> = None;
    for st in &exp_setup.steps {
        for op in &st.ops {
            if op.kind == "face_mill" {
                if let Some(fz) = q_val(op.fields.get("from_z"), &[Dimension::Length]) {
                    face_top = Some(face_top.map_or(fz, |p| p.max(fz)));
                }
                if let Some(EvalVal::List(items)) = op.fields.get("stage_z") {
                    for it in items {
                        if let EvalVal::Call { kwargs, .. } = it {
                            if !kwargs.get("skip").and_then(EvalVal::as_bool).unwrap_or(false) {
                                if let Some(fz) = q_val(kwargs.get("from_z"), &[Dimension::Length]) {
                                    face_top = Some(face_top.map_or(fz, |p| p.max(fz)));
                                }
                            }
                        }
                    }
                }
            }
            if let Some(zt) = q_val(op.fields.get("z_top"), &[Dimension::Length]) {
                op_z_top = Some(op_z_top.map_or(zt, |p| p.max(zt)));
            }
        }
    }

    let resolved_dims = crate::motion::setup_stock_dims(prog, exp_setup, setup_rot).or_else(|| {
        active_revolved.map(|rev| {
            let rot = setup_rot
                .unwrap_or_else(|| crate::motion::default_rotation_for_axis(&exp_setup.orientation));
            crate::motion::setup_local_extents(rot, rev.bounding_box_dims())
        })
    });
    if let Some((sx, sy, sz)) = resolved_dims {
        let z_top = face_top.or(op_z_top).unwrap_or(0.0).max(0.0);
        let rot = setup_rot
            .unwrap_or_else(|| crate::motion::default_rotation_for_axis(&exp_setup.orientation));
        let fmap = crate::motion::SetupFaceMapping::from_rot(rot);
        let rem_pos_x = faced_by_face[canonical_face_index(fmap.right)].max(0.0);
        let rem_neg_x = faced_by_face[canonical_face_index(fmap.left)].max(0.0);
        let rem_pos_y = faced_by_face[canonical_face_index(fmap.fixed_jaw)].max(0.0);
        let rem_neg_y = faced_by_face[canonical_face_index(fmap.movable_jaw)].max(0.0);
        let rem_neg_z = faced_by_face[canonical_face_index(fmap.down)].max(0.0);
        let z_min = if let Some(pt_h) = q_val(exp_setup.datum.get("part_thickness"), &[Dimension::Length]) {
            -pt_h
        } else {
            let prev_z_rem = prev_geom
                .filter(|_| matches!(exp_setup.orientation.as_str(), "+Z" | "-Z"))
                .map_or(0.0, |pg| pg.removed_top_alw);
            z_top - (sz - rem_neg_z.max(prev_z_rem)).max(1.0)
        };
        let datum_frame = crate::datum_frame::resolve_mill3_xy_datum(prog, exp_setup);
        let raw_x_min = -sx / 2.0 + datum_frame.shift_x;
        let raw_x_max = sx / 2.0 + datum_frame.shift_x;
        let raw_y_min = -sy / 2.0 + datum_frame.shift_y;
        let raw_y_max = sy / 2.0 + datum_frame.shift_y;
        let x_min = (raw_x_min + rem_neg_x).min(raw_x_max - 1.0);
        let x_max = (raw_x_max - rem_pos_x).max(x_min + 1.0);
        let y_min = (raw_y_min + rem_neg_y).min(raw_y_max - 1.0);
        let y_max = (raw_y_max - rem_pos_y).max(y_min + 1.0);
        let raw_center = [datum_frame.shift_x, datum_frame.shift_y, z_top - sz * 0.5];
        return ([x_min, y_min, z_min], [x_max, y_max, z_top], raw_center);
    }
    if let Some(poly) = extract_stock_polygon(prog) {
        if let Some((x0, x1, y0, y1)) = polygon_bounds(&poly) {
            let sz_raw = q_val(
                prog.stock.get("thickness").or_else(|| prog.stock.get("height")),
                &[Dimension::Length],
            )
            .unwrap_or(25.0);
            let z_top = face_top.or(op_z_top).unwrap_or(0.0).max(0.0);
            let rot = setup_rot
                .unwrap_or_else(|| crate::motion::default_rotation_for_axis(&exp_setup.orientation));
            let rot_inv = crate::motion::mat3i_transpose(rot);
            let fmap = crate::motion::SetupFaceMapping::from_rot(rot);
            let rem_pos_x = faced_by_face[canonical_face_index(fmap.right)].max(0.0);
            let rem_neg_x = faced_by_face[canonical_face_index(fmap.left)].max(0.0);
            let rem_pos_y = faced_by_face[canonical_face_index(fmap.fixed_jaw)].max(0.0);
            let rem_neg_y = faced_by_face[canonical_face_index(fmap.movable_jaw)].max(0.0);
            let rem_neg_z = faced_by_face[canonical_face_index(fmap.down)].max(0.0);

            // Rotate the canonical 3D bounding box of the polygon billet into this setup's frame
            // so 180° flips and 90° side rotations get exact rotated extents AND 6-face shrinkage.
            let mut rmin = [f64::INFINITY; 3];
            let mut rmax = [f64::NEG_INFINITY; 3];
            for &cx in &[x0, x1] {
                for &cy in &[y0, y1] {
                    for &cz in &[-0.5 * sz_raw, 0.5 * sz_raw] {
                        let p = crate::motion::mat3i_apply_f64(rot_inv, [cx, cy, cz]);
                        for a in 0..3 {
                            rmin[a] = rmin[a].min(p[a]);
                            rmax[a] = rmax[a].max(p[a]);
                        }
                    }
                }
            }
            let sz_local = (rmax[2] - rmin[2]).max(1.0);
            let z_min = if let Some(pt_h) = q_val(exp_setup.datum.get("part_thickness"), &[Dimension::Length]) {
                -pt_h
            } else {
                let prev_z_rem = prev_geom
                    .filter(|_| matches!(exp_setup.orientation.as_str(), "+Z" | "-Z"))
                    .map_or(0.0, |pg| pg.removed_top_alw);
                z_top - (sz_local - rem_neg_z.max(prev_z_rem)).max(1.0)
            };
            let datum_frame = crate::datum_frame::resolve_mill3_xy_datum(prog, exp_setup);
            let raw_x_min = rmin[0] + datum_frame.shift_x;
            let raw_x_max = rmax[0] + datum_frame.shift_x;
            let raw_y_min = rmin[1] + datum_frame.shift_y;
            let raw_y_max = rmax[1] + datum_frame.shift_y;
            let x_min = (raw_x_min + rem_neg_x).min(raw_x_max - 1.0);
            let x_max = (raw_x_max - rem_pos_x).max(x_min + 1.0);
            let y_min = (raw_y_min + rem_neg_y).min(raw_y_max - 1.0);
            let y_max = (raw_y_max - rem_pos_y).max(y_min + 1.0);
            let raw_center = [
                0.5 * (raw_x_min + raw_x_max),
                0.5 * (raw_y_min + raw_y_max),
                z_top - 0.5 * sz_local,
            ];
            return ([x_min, y_min, z_min], [x_max, y_max, z_top], raw_center);
        }
    }

    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut min_z = f64::INFINITY;
    let mut max_z = f64::NEG_INFINITY;
    for mv in &sm.moves {
        if matches!(mv.kind.as_str(), "linear" | "arc_cw" | "arc_ccw" | "cycle_drill" | "cycle_peck" | "cycle_tap") {
            if let Some(x) = mv.x {
                min_x = min_x.min(x);
                max_x = max_x.max(x);
            }
            if let Some(y) = mv.y {
                min_y = min_y.min(y);
                max_y = max_y.max(y);
            }
            if let Some(z) = mv.z {
                min_z = min_z.min(z);
                max_z = max_z.max(z);
            }
        }
    }
    if !min_x.is_finite() {
        return ([-50.0, -50.0, -25.0], [50.0, 50.0, 0.0], [0.0, 0.0, -12.5]);
    }
    if let Some(cd) = q_val(exp_setup.workholding.get("clamp_on_dia"), &[Dimension::Length, Dimension::Diameter]) {
        let r = cd / 2.0;
        let z_top = op_z_top.unwrap_or(r).max(max_z);
        let smin = [min_x - 20.0, -r, -r.max(-min_z)];
        let smax = [max_x.max(0.0) + 10.0, r, z_top];
        let raw_center = [
            0.5 * (smin[0] + smax[0]),
            0.5 * (smin[1] + smax[1]),
            0.5 * (smin[2] + smax[2]),
        ];
        return (smin, smax, raw_center);
    }
    let z_top = face_top.or(op_z_top).unwrap_or(max_z.max(0.0));
    let smin = [min_x - 15.0, min_y - 15.0, (min_z - 5.0).min(z_top - 10.0)];
    let smax = [max_x + 15.0, max_y + 15.0, z_top];
    let raw_center = [
        0.5 * (smin[0] + smax[0]),
        0.5 * (smin[1] + smax[1]),
        0.5 * (smin[2] + smax[2]),
    ];
    (smin, smax, raw_center)
}

/// Audit real solid workpiece contact against both front (`-Y`) and rear (`+Y`) vise jaws
#[allow(clippy::too_many_arguments)]
fn build_vise_jaw_clamp_spec(
    is_flat_vise: bool,
    jaw_top_z: Option<f64>,
    parallels_top_z: Option<f64>,
    stock_min: [f64; 3],
    stock_max: [f64; 3],
    front_jaw_y_mm: Option<f64>,
    rear_jaw_y_mm: Option<f64>,
    had_front_contact: bool,
    had_rear_contact: bool,
) -> Option<crate::volumetric_mill3::ViseJawClampSpec> {
    if !is_flat_vise || (!had_front_contact && !had_rear_contact) {
        return None;
    }
    let jtz = jaw_top_z?;
    let z_bot = parallels_top_z
        .map(|p| p.max(stock_min[2]))
        .unwrap_or(stock_min[2]);
    let z_top = jtz.min(stock_max[2]);
    if z_top - z_bot < 0.5 {
        return None;
    }
    Some(crate::volumetric_mill3::ViseJawClampSpec {
        front_jaw_y: front_jaw_y_mm.unwrap_or(stock_min[1]),
        rear_jaw_y: rear_jaw_y_mm.unwrap_or(stock_max[1]),
        z_bot,
        z_top,
        had_front_contact,
        had_rear_contact,
    })
}

#[allow(clippy::too_many_arguments)]
fn emit_workholding_split_diagnostics(
    sm: &SetupMotion,
    step_idx: usize,
    step_title: &str,
    step_line: usize,
    after_seg: usize,
    cur_tool: Option<&str>,
    jaw_spec: Option<&crate::volumetric_mill3::ViseJawClampSpec>,
    audit: &crate::volumetric_mill3::WorkholdingSplitAudit,
    reported_clamping_path_broken: &mut bool,
    seen_warnings: &mut HashSet<(usize, usize, String)>,
    all_collisions: &mut Vec<SimCollision>,
    sim_warnings: &mut Vec<SimCollision>,
) {
    let r2 = |v: f64| (v * 100.0).round() / 100.0;
    let step_label = if step_idx > 0 {
        format!("Step {} ('{}')", step_idx, step_title)
    } else {
        format!("Step '{}'", step_title)
    };

    if let Some(spec) = jaw_spec {
        if !*reported_clamping_path_broken {
            if audit.jaws_on_different_components {
                *reported_clamping_path_broken = true;
                let loc = audit
                    .severed_jaw_clamped_blocks
                    .first()
                    .map(|b| b.centroid_local)
                    .unwrap_or([0.0, 0.5 * (spec.front_jaw_y + spec.rear_jaw_y), spec.z_top]);
                all_collisions.push(SimCollision {
                    code: "CNC-SIM07".into(),
                    kind: "workpiece_split_in_vise".into(),
                    message: format!(
                        "{step_label} splits the workpiece between the vise jaws, breaking the clamping load path (front and rear jaws clamp separate disconnected pieces — instant cutter pinch & loss of grip). Mill excess stock down to chips before reaching the jaw zone, or re-order setups."
                    ),
                    setup_index: sm.index,
                    setup_title: sm.title.clone(),
                    step_index: step_idx,
                    step_title: step_title.to_string(),
                    move_index: after_seg,
                    source_line: step_line,
                    tool_name: cur_tool.map(str::to_string),
                    x: r2(loc[0]),
                    y: r2(loc[1]),
                    z: r2(loc[2]),
                    dia: None,
                });
            } else if !audit.load_path_intact
                && (audit.front_jaw_lost_contact || audit.rear_jaw_lost_contact)
            {
                *reported_clamping_path_broken = true;
                let (lost_side, y_pos) = match (audit.front_jaw_lost_contact, audit.rear_jaw_lost_contact) {
                    (true, true) => ("both vise jaws", 0.5 * (spec.front_jaw_y + spec.rear_jaw_y)),
                    (true, false) => ("the front (-Y) vise jaw", spec.front_jaw_y),
                    (false, true) => ("the rear (+Y) vise jaw", spec.rear_jaw_y),
                    _ => ("a vise jaw", spec.front_jaw_y),
                };
                all_collisions.push(SimCollision {
                    code: "CNC-SIM07".into(),
                    kind: "workpiece_split_in_vise".into(),
                    message: format!(
                        "{step_label} cuts away the solid material contacting {lost_side}, breaking the vise clamping load path (loss of clamping grip & part ejection hazard). Keep full-height clamping walls intact, mill excess to chips before reaching the jaw zone, or re-order setups."
                    ),
                    setup_index: sm.index,
                    setup_title: sm.title.clone(),
                    step_index: step_idx,
                    step_title: step_title.to_string(),
                    move_index: after_seg,
                    source_line: step_line,
                    tool_name: cur_tool.map(str::to_string),
                    x: 0.0,
                    y: r2(y_pos),
                    z: r2(spec.z_top),
                    dia: None,
                });
            } else if let Some(blk) = audit.severed_jaw_clamped_blocks.first() {
                *reported_clamping_path_broken = true;
                let jaw_label = if blk.touches_front_jaw && blk.touches_rear_jaw {
                    "both vise jaws"
                } else if blk.touches_front_jaw {
                    "the front (-Y) vise jaw"
                } else {
                    "the rear (+Y) vise jaw"
                };
                all_collisions.push(SimCollision {
                    code: "CNC-SIM07".into(),
                    kind: "workpiece_split_in_vise".into(),
                    message: format!(
                        "{step_label} severs a {:.1} cm³ solid scrap block clamped against {jaw_label} (cutter pinch & loose clamped scrap hazard). Mill excess stock down to chips before reaching the jaw zone, or re-order setups.",
                        blk.volume_cm3
                    ),
                    setup_index: sm.index,
                    setup_title: sm.title.clone(),
                    step_index: step_idx,
                    step_title: step_title.to_string(),
                    move_index: after_seg,
                    source_line: step_line,
                    tool_name: cur_tool.map(str::to_string),
                    x: r2(blk.centroid_local[0]),
                    y: r2(blk.centroid_local[1]),
                    z: r2(blk.centroid_local[2]),
                    dia: None,
                });
            }
        }
    }

    if !audit.chunky_loose_slugs.is_empty() {
        let total_vol: f64 = audit.chunky_loose_slugs.iter().map(|s| s.volume_cm3).sum();
        if let Some(largest) = audit
            .chunky_loose_slugs
            .iter()
            .max_by(|a, b| a.volume_cm3.total_cmp(&b.volume_cm3))
        {
            let warn_key = (sm.index, step_idx, "CNC-SIM08".to_string());
            if seen_warnings.insert(warn_key) {
                sim_warnings.push(SimCollision {
                    code: "CNC-SIM08".into(),
                    kind: "loose_scrap_slug".into(),
                    message: format!(
                        "{step_label} parts off a loose solid scrap slug (~{:.1} cm³, {:.0}×{:.0}×{:.0}mm) — mill excess to chips or add holding tabs to prevent tool jam/ejection.",
                        total_vol,
                        largest.spans_mm[0],
                        largest.spans_mm[1],
                        largest.spans_mm[2],
                    ),
                    setup_index: sm.index,
                    setup_title: sm.title.clone(),
                    step_index: step_idx,
                    step_title: step_title.to_string(),
                    move_index: after_seg,
                    source_line: step_line,
                    tool_name: cur_tool.map(str::to_string),
                    x: r2(largest.centroid_local[0]),
                    y: r2(largest.centroid_local[1]),
                    z: r2(largest.centroid_local[2]),
                    dia: None,
                });
            }
        }
    }
}

/// Result of initial vise-jaw contact & bottom-plane parallel-support auditing.
#[derive(Debug, Clone, Default)]
struct ViseWorkholdingAuditResult {
    front_jaw_y_mm: Option<f64>,
    rear_jaw_y_mm: Option<f64>,
    front_parallel_y_mm: Option<f64>,
    rear_parallel_y_mm: Option<f64>,
    had_front_contact: bool,
    had_rear_contact: bool,
}

/// Dedicated bottom-plane parallel-support audit (`CNC-SIM09`) for setups with `parallels_top_z`.
/// Scans real solid metal in `[z_bot + 0.25, z_bot + 2.5]` inside `[y_lo, y_hi]` to:
/// 1. Return `(front_parallel_y_mm, rear_parallel_y_mm)` seated directly under real bottom solid metal,
/// 2. Emit blocking `Severity::Error` (`CNC-SIM09`) if the workpiece floats over open air with zero
///    solid metal resting above the parallel support band(s).
#[allow(clippy::too_many_arguments)]
fn audit_parallel_support(
    exp_setup: &ExpandedSetup,
    sm: &SetupMotion,
    stock_min: [f64; 3],
    stock_max: [f64; 3],
    parallels_top_z: f64,
    is_flat_vise: bool,
    front_jaw_y_mm: Option<f64>,
    rear_jaw_y_mm: Option<f64>,
    vol_grid: Option<&crate::volumetric_mill3::VolumetricGridQuery>,
    heights: &[f64],
    bottom_z: &[f64],
    nx: usize,
    ny: usize,
    all_collisions: &mut Vec<SimCollision>,
) -> (Option<f64>, Option<f64>) {
    let r2 = |v: f64| (v * 100.0).round() / 100.0;
    let z_bot = parallels_top_z.max(stock_min[2]);
    let z_scan_lo = z_bot + 0.25;
    let z_scan_hi = (z_bot + 2.5).min(stock_max[2] - 0.05);
    if z_scan_hi <= z_scan_lo {
        return (None, None);
    }

    let y_lo = front_jaw_y_mm
        .unwrap_or(stock_min[1])
        .clamp(stock_min[1], stock_max[1]);
    let y_hi = rear_jaw_y_mm
        .unwrap_or(stock_max[1])
        .clamp(stock_min[1], stock_max[1]);
    if y_hi <= y_lo + 1.0 {
        return (None, None);
    }

    const NX_PAR: usize = 24;
    const NZ_PAR: usize = 4;
    let sx = (stock_max[0] - stock_min[0]).max(1.0);
    let cx = 0.5 * (stock_min[0] + stock_max[0]);
    let margin_x = (sx * 0.03).clamp(0.5, 3.0).min(sx * 0.20);
    let x0 = stock_min[0] + margin_x;
    let x1 = stock_max[0] - margin_x;

    let bar_w = ((y_hi - y_lo) * 0.14).clamp(4.0, 8.0);
    let y_mid = 0.5 * (y_lo + y_hi);
    let front_band_hi = (y_lo + bar_w + 2.5).min(y_mid);
    let rear_band_lo = (y_hi - bar_w - 2.5).max(y_mid);

    let mut bot_y_min = f64::INFINITY;
    let mut bot_y_max = f64::NEG_INFINITY;
    let mut any_bottom_solid = false;
    let mut front_band_solid = 0usize;
    let mut rear_band_solid = 0usize;
    let snap_dv;

    if let Some(grid) = vol_grid {
        let cy_axis = grid.frame.canon_axis[1];
        let nd = grid.dims[cy_axis];
        if nd == 0 {
            return (None, None);
        }
        let sg = grid.frame.canon_sign[1] as f64;
        let half = grid.raw_dims[cy_axis] * 0.5;
        let dv_y = (grid.raw_dims[cy_axis] / (nd as f64)).max(1e-6);
        snap_dv = dv_y;

        for d in 0..nd {
            let y_center = grid.frame.sy_center + sg * (-half + (d as f64 + 0.5) * dv_y);
            if y_center < y_lo - 0.5 * dv_y || y_center > y_hi + 0.5 * dv_y {
                continue;
            }
            let mut slice_solid = 0usize;
            for iz in 0..NZ_PAR {
                let tz = (iz as f64 + 0.5) / (NZ_PAR as f64);
                let z = z_scan_lo + (z_scan_hi - z_scan_lo) * tz;
                for ix in 0..NX_PAR {
                    let tx = (ix as f64 + 0.5) / (NX_PAR as f64);
                    let x = x0 + (x1 - x0) * tx;
                    if grid.is_solid_at(x, y_center, z) {
                        slice_solid += 1;
                    }
                }
            }
            if slice_solid >= 3 {
                any_bottom_solid = true;
                bot_y_min = bot_y_min.min(y_center - 0.5 * dv_y);
                bot_y_max = bot_y_max.max(y_center + 0.5 * dv_y);
            }
            if y_center >= y_lo - 0.5 * dv_y && y_center <= front_band_hi + 0.5 * dv_y {
                front_band_solid += slice_solid;
            }
            if y_center >= rear_band_lo - 0.5 * dv_y && y_center <= y_hi + 0.5 * dv_y {
                rear_band_solid += slice_solid;
            }
        }
    } else if nx >= 3 && ny >= 3 && heights.len() == nx * ny && bottom_z.len() == nx * ny {
        let ix_lo = (((x0 - stock_min[0]) / sx) * ((nx - 1) as f64))
            .round()
            .clamp(0.0, (nx - 1) as f64) as usize;
        let ix_hi = (((x1 - stock_min[0]) / sx) * ((nx - 1) as f64))
            .round()
            .clamp(0.0, (nx - 1) as f64) as usize;
        let span_ix = (ix_hi.saturating_sub(ix_lo)).max(1);
        let sy = (stock_max[1] - stock_min[1]).max(1.0);
        let dy = sy / (ny as f64);
        snap_dv = dy;

        for iy in 0..ny {
            let y_center = stock_min[1] + (iy as f64 + 0.5) * dy;
            if y_center < y_lo - 0.5 * dy || y_center > y_hi + 0.5 * dy {
                continue;
            }
            let mut slice_solid = 0usize;
            for iz in 0..NZ_PAR {
                let tz = (iz as f64 + 0.5) / (NZ_PAR as f64);
                let z = z_scan_lo + (z_scan_hi - z_scan_lo) * tz;
                for s in 0..NX_PAR {
                    let ix = ix_lo + (s * span_ix) / (NX_PAR - 1).max(1);
                    let idx = iy * nx + ix.min(nx - 1);
                    let top_h = heights[idx];
                    let bot_h = bottom_z[idx];
                    if top_h > bot_h + 0.05 && z >= bot_h - 0.05 && z <= top_h + 0.05 {
                        slice_solid += 1;
                    }
                }
            }
            if slice_solid >= 3 {
                any_bottom_solid = true;
                bot_y_min = bot_y_min.min(stock_min[1] + (iy as f64) * dy);
                bot_y_max = bot_y_max.max(stock_min[1] + ((iy + 1) as f64) * dy);
            }
            if y_center >= y_lo - 0.5 * dy && y_center <= front_band_hi + 0.5 * dy {
                front_band_solid += slice_solid;
            }
            if y_center >= rear_band_lo - 0.5 * dy && y_center <= y_hi + 0.5 * dy {
                rear_band_solid += slice_solid;
            }
        }
    } else {
        return (None, None);
    }

    if !any_bottom_solid {
        all_collisions.push(SimCollision {
            code: "CNC-SIM09".into(),
            kind: "unsupported_parallel".into(),
            message: format!(
                "Workpiece has zero solid metal resting above parallels at Z={:.2}mm — part is unsupported/floating over open air.",
                parallels_top_z
            ),
            setup_index: sm.index,
            setup_title: sm.title.clone(),
            step_index: 0,
            step_title: "Workholding Setup".into(),
            move_index: 0,
            source_line: exp_setup.span.line,
            tool_name: None,
            x: r2(cx),
            y: r2(y_mid),
            z: r2(parallels_top_z),
            dia: None,
        });
        return (None, None);
    }

    let mut par_front = bot_y_min.clamp(y_lo, y_hi);
    let mut par_rear = bot_y_max.clamp(y_lo, y_hi);
    if (par_front - y_lo).abs() <= 1.05 * snap_dv {
        par_front = y_lo;
    }
    if (y_hi - par_rear).abs() <= 1.05 * snap_dv {
        par_rear = y_hi;
    }

    if is_flat_vise {
        let front_missing = front_band_solid < 3;
        let rear_missing = rear_band_solid < 3;
        if front_missing && rear_missing {
            // Both jaw-adjacent parallel bands are open air (e.g. inverted stepped boss):
            // allow only when a centered, stable bottom boss (`>= 12mm` and `>= 25%` of jaw span)
            // can safely seat both parallels inward; otherwise block as unsupported/cantilevered!
            let jaw_span = (y_hi - y_lo).max(1.0);
            let bot_span = (par_rear - par_front).max(0.0);
            let bot_mid = 0.5 * (par_front + par_rear);
            let sym_stable =
                bot_span >= 12.0 && bot_span >= 0.25 * jaw_span && (bot_mid - y_mid).abs() <= 0.20 * jaw_span;
            if !sym_stable {
                all_collisions.push(SimCollision {
                    code: "CNC-SIM09".into(),
                    kind: "unsupported_parallel".into(),
                    message: format!(
                        "Parallels at Z={:.2}mm have insufficient bottom workpiece support (only {:.1}mm solid span across {:.1}mm jaw opening) — workpiece is unstable/cantilevered over open air.",
                        parallels_top_z, bot_span, jaw_span
                    ),
                    setup_index: sm.index,
                    setup_title: sm.title.clone(),
                    step_index: 0,
                    step_title: "Workholding Setup".into(),
                    move_index: 0,
                    source_line: exp_setup.span.line,
                    tool_name: None,
                    x: r2(cx),
                    y: r2(y_mid),
                    z: r2(parallels_top_z),
                    dia: None,
                });
            }
        } else if front_missing {
            let gap = (par_front - y_lo).max(0.0);
            all_collisions.push(SimCollision {
                code: "CNC-SIM09".into(),
                kind: "unsupported_parallel".into(),
                message: format!(
                    "Front (-Y) parallel at Z={:.2}mm has zero solid workpiece metal resting above it (bottom solid metal starts ~{:.1}mm inward from the front jaw) — workpiece is cantilevered over open air.",
                    parallels_top_z, gap
                ),
                setup_index: sm.index,
                setup_title: sm.title.clone(),
                step_index: 0,
                step_title: "Workholding Setup".into(),
                move_index: 0,
                source_line: exp_setup.span.line,
                tool_name: None,
                x: r2(cx),
                y: r2(y_lo),
                z: r2(parallels_top_z),
                dia: None,
            });
        } else if rear_missing {
            let gap = (y_hi - par_rear).max(0.0);
            all_collisions.push(SimCollision {
                code: "CNC-SIM09".into(),
                kind: "unsupported_parallel".into(),
                message: format!(
                    "Rear (+Y) parallel at Z={:.2}mm has zero solid workpiece metal resting above it (bottom solid metal ends ~{:.1}mm inward from the rear jaw) — workpiece is cantilevered over open air.",
                    parallels_top_z, gap
                ),
                setup_index: sm.index,
                setup_title: sm.title.clone(),
                step_index: 0,
                step_title: "Workholding Setup".into(),
                move_index: 0,
                source_line: exp_setup.span.line,
                tool_name: None,
                x: r2(cx),
                y: r2(y_hi),
                z: r2(parallels_top_z),
                dia: None,
            });
        }
    }

    if r2(par_front) < r2(par_rear) - 1.0 {
        (Some(par_front), Some(par_rear))
    } else {
        (None, None)
    }
}

/// Audit flat vise-jaw solid grip contact and bottom-plane parallel support
/// using the carried-over 3D volumetric solid (or 2.5D dual-heightfield fallback for 180° flips).
/// - Escalates true zero jaw grip (`effective_grip_h < 0.5mm` or `0%` solid contact on either jaw)
///   to blocking `Severity::Error` (`CNC-SIM06`).
/// - Emits `CNC-SIM06` (`Severity::Warning`) for shallow stepped grip, deep bottom air voids under
///   overhanging lips (`bottom_notch_h >= 15.0mm` or `>= 40%` of `nominal_grip_h`), or strongly
///   off-center single-leg L-bracket clamping (advising a spacer block at the opposite end).
/// - Emits blocking `Severity::Error` (`CNC-SIM09`) when `parallels_top_z` has zero solid metal
///   resting above a parallel support band.
#[allow(clippy::too_many_arguments)]
fn audit_vise_jaw_grip_contact(
    exp_setup: &ExpandedSetup,
    sm: &SetupMotion,
    stock_min: [f64; 3],
    stock_max: [f64; 3],
    jaw_top_z: f64,
    parallels_top_z: Option<f64>,
    vol_grid: Option<&crate::volumetric_mill3::VolumetricGridQuery>,
    heights: &[f64],
    bottom_z: &[f64],
    nx: usize,
    ny: usize,
    all_collisions: &mut Vec<SimCollision>,
    sim_warnings: &mut Vec<SimCollision>,
) -> ViseWorkholdingAuditResult {
    let r2 = |v: f64| (v * 100.0).round() / 100.0;
    let z_bot = parallels_top_z
        .map(|p| p.max(stock_min[2]))
        .unwrap_or(stock_min[2]);
    let z_top = jaw_top_z.min(stock_max[2]);
    let nominal_grip_h = (z_top - z_bot).max(0.0);
    let part_h = (stock_max[2] - stock_min[2]).max(1.0);
    let cx = 0.5 * (stock_min[0] + stock_max[0]);

    if nominal_grip_h < 0.5 {
        all_collisions.push(SimCollision {
            code: "CNC-SIM06".into(),
            kind: "zero_vise_grip".into(),
            message: format!(
                "Vise jaw top (jaw_top_z={:.2}mm) does not extend above the workpiece bottom/parallels (Z={:.2}mm) — 0.0mm of solid stock grip. Part cannot be clamped safely.",
                jaw_top_z, z_bot
            ),
            setup_index: sm.index,
            setup_title: sm.title.clone(),
            step_index: 0,
            step_title: "Workholding Setup".into(),
            move_index: 0,
            source_line: exp_setup.span.line,
            tool_name: None,
            x: r2(cx),
            y: r2(stock_min[1]),
            z: r2(jaw_top_z),
            dia: None,
        });
        let (front_parallel_y_mm, rear_parallel_y_mm) = if let Some(pz) = parallels_top_z {
            audit_parallel_support(
                exp_setup,
                sm,
                stock_min,
                stock_max,
                pz,
                true,
                None,
                None,
                vol_grid,
                heights,
                bottom_z,
                nx,
                ny,
                all_collisions,
            )
        } else {
            (None, None)
        };
        return ViseWorkholdingAuditResult {
            front_jaw_y_mm: None,
            rear_jaw_y_mm: None,
            front_parallel_y_mm,
            rear_parallel_y_mm,
            had_front_contact: false,
            had_rear_contact: false,
        };
    }

    const NX_SAMPLES: usize = 48;
    const NZ_SAMPLES: usize = 32;
    const TOTAL_SAMPLES: usize = NX_SAMPLES * NZ_SAMPLES;
    let sx = (stock_max[0] - stock_min[0]).max(1.0);
    let margin_x = (sx * 0.01).clamp(0.5, 1.0).min(sx * 0.10);
    let x0 = stock_min[0] + margin_x;
    let x1 = stock_max[0] - margin_x;
    let sample_x_step = ((x1 - x0).max(1.0)) / (NX_SAMPLES as f64);
    let z_lo = z_bot + (nominal_grip_h * 0.015).min(0.25);
    let z_hi = z_top - (nominal_grip_h * 0.015).min(0.25);

    // Returns (contact_y_opt, has_real_contact, blocking_error_opt, warning_opt)
    let eval_jaw = |label: &str,
                    jaw_y: f64,
                    is_front: bool|
     -> (Option<f64>, bool, Option<SimCollision>, Option<SimCollision>) {
        let mut engaged_rows = 0usize;
        let mut bottom_air_rows = 0usize;
        let mut total_solid = 0usize;
        let mut engaged_x_width_sum = 0.0f64;
        let mut contact_x_sum = 0.0f64;
        let mut actual_jaw_y = jaw_y;
        let mut contact_y_opt: Option<f64> = None;

        if let Some(grid) = vol_grid {
            let cy_axis = grid.frame.canon_axis[1];
            let nd = grid.dims[cy_axis];
            if nd == 0 {
                return (None, false, None, None);
            }
            let sg = grid.frame.canon_sign[1] as f64;
            let half = grid.raw_dims[cy_axis] * 0.5;
            let dv_y = (grid.raw_dims[cy_axis] / (nd as f64)).max(1e-6);
            let scan_forward = (is_front && sg > 0.0) || (!is_front && sg < 0.0);

            // Advance the flat jaw inward voxel-slice by voxel-slice until it contacts meaningful
            // solid metal (>= 2 contiguous Z-rows or >= 1% face area), ignoring 1-voxel grazing noise.
            let mut found_plane = None;
            for step in 0..nd {
                let d = if scan_forward { step } else { nd - 1 - step };
                let y_center = grid.frame.sy_center + sg * (-half + (d as f64 + 0.5) * dv_y);
                if y_center < stock_min[1] - 1e-6 || y_center > stock_max[1] + 1e-6 {
                    continue;
                }
                let mut e_rows = 0usize;
                let mut b_air = 0usize;
                let mut seen = false;
                let mut t_solid = 0usize;
                let mut cur_contig_z = 0usize;
                let mut max_contig_z = 0usize;
                let mut x_sum = 0.0f64;
                let mut e_x_w_sum = 0.0f64;
                for iz in 0..NZ_SAMPLES {
                    let tz = (iz as f64 + 0.5) / (NZ_SAMPLES as f64);
                    let z = z_lo + (z_hi - z_lo) * tz;
                    let mut row_solid = 0usize;
                    let mut first_solid = false;
                    let mut last_solid = false;
                    for ix in 0..NX_SAMPLES {
                        let tx = (ix as f64 + 0.5) / (NX_SAMPLES as f64);
                        let x = x0 + (x1 - x0) * tx;
                        if grid.is_solid_at(x, y_center, z) {
                            row_solid += 1;
                            x_sum += x;
                            if ix == 0 {
                                first_solid = true;
                            }
                            if ix + 1 == NX_SAMPLES {
                                last_solid = true;
                            }
                        }
                    }
                    t_solid += row_solid;
                    if row_solid > 0 {
                        cur_contig_z += 1;
                        if cur_contig_z > max_contig_z {
                            max_contig_z = cur_contig_z;
                        }
                    } else {
                        cur_contig_z = 0;
                    }
                    let row_frac = (row_solid as f64) / (NX_SAMPLES as f64);
                    let edge_bonus = (if first_solid { margin_x } else { 0.0 })
                        + (if last_solid { margin_x } else { 0.0 });
                    let engaged_x_width_mm = (row_solid as f64) * sample_x_step + edge_bonus;
                    if row_frac >= 0.25 || engaged_x_width_mm >= 12.0 {
                        e_rows += 1;
                        e_x_w_sum += engaged_x_width_mm;
                        seen = true;
                    } else if !seen {
                        b_air += 1;
                    }
                }
                let has_meaningful_contact =
                    (max_contig_z >= 2 && t_solid >= 4) || (t_solid * 100 >= TOTAL_SAMPLES);
                if has_meaningful_contact {
                    let raw_face_y = if is_front {
                        y_center - 0.5 * dv_y
                    } else {
                        y_center + 0.5 * dv_y
                    };
                    let mut contact_y = raw_face_y.clamp(stock_min[1], stock_max[1]);
                    if is_front && (contact_y - stock_min[1]).abs() <= 1.05 * dv_y {
                        contact_y = stock_min[1];
                    } else if !is_front && (stock_max[1] - contact_y).abs() <= 1.05 * dv_y {
                        contact_y = stock_max[1];
                    }
                    found_plane = Some((contact_y, e_rows, b_air, t_solid, x_sum, e_x_w_sum));
                    break;
                }
            }
            if let Some((y_c, e_rows, b_air, t_solid, x_sum, e_x_w_sum)) = found_plane {
                actual_jaw_y = y_c;
                contact_y_opt = Some(y_c);
                engaged_rows = e_rows;
                bottom_air_rows = b_air;
                total_solid = t_solid;
                contact_x_sum = x_sum;
                engaged_x_width_sum = e_x_w_sum;
            }
        } else if nx >= 3 && ny >= 3 && heights.len() == nx * ny && bottom_z.len() == nx * ny {
            let ix_lo = (((x0 - stock_min[0]) / sx) * ((nx - 1) as f64))
                .round()
                .clamp(0.0, (nx - 1) as f64) as usize;
            let ix_hi = (((x1 - stock_min[0]) / sx) * ((nx - 1) as f64))
                .round()
                .clamp(0.0, (nx - 1) as f64) as usize;
            let span_ix = (ix_hi.saturating_sub(ix_lo)).max(1);
            let sy = (stock_max[1] - stock_min[1]).max(1.0);
            let dy = sy / (ny as f64);

            let mut found_row = None;
            for step in 0..ny {
                let iy = if is_front { step } else { ny - 1 - step };
                let mut e_rows = 0usize;
                let mut b_air = 0usize;
                let mut seen = false;
                let mut t_solid = 0usize;
                let mut cur_contig_z = 0usize;
                let mut max_contig_z = 0usize;
                let mut x_sum = 0.0f64;
                let mut e_x_w_sum = 0.0f64;
                for iz in 0..NZ_SAMPLES {
                    let tz = (iz as f64 + 0.5) / (NZ_SAMPLES as f64);
                    let z = z_lo + (z_hi - z_lo) * tz;
                    let mut row_solid = 0usize;
                    let mut first_solid = false;
                    let mut last_solid = false;
                    for s in 0..NX_SAMPLES {
                        let ix = ix_lo + (s * span_ix) / (NX_SAMPLES - 1).max(1);
                        let idx = iy * nx + ix.min(nx - 1);
                        let top_h = heights[idx];
                        let bot_h = bottom_z[idx];
                        if top_h > bot_h + 0.05 && z >= bot_h - 0.05 && z <= top_h + 0.05 {
                            row_solid += 1;
                            let tx = (s as f64 + 0.5) / (NX_SAMPLES as f64);
                            x_sum += x0 + (x1 - x0) * tx;
                            if s == 0 {
                                first_solid = true;
                            }
                            if s + 1 == NX_SAMPLES {
                                last_solid = true;
                            }
                        }
                    }
                    t_solid += row_solid;
                    if row_solid > 0 {
                        cur_contig_z += 1;
                        if cur_contig_z > max_contig_z {
                            max_contig_z = cur_contig_z;
                        }
                    } else {
                        cur_contig_z = 0;
                    }
                    let row_frac = (row_solid as f64) / (NX_SAMPLES as f64);
                    let edge_bonus = (if first_solid { margin_x } else { 0.0 })
                        + (if last_solid { margin_x } else { 0.0 });
                    let engaged_x_width_mm = (row_solid as f64) * sample_x_step + edge_bonus;
                    if row_frac >= 0.25 || engaged_x_width_mm >= 12.0 {
                        e_rows += 1;
                        e_x_w_sum += engaged_x_width_mm;
                        seen = true;
                    } else if !seen {
                        b_air += 1;
                    }
                }
                let has_meaningful_contact =
                    (max_contig_z >= 2 && t_solid >= 4) || (t_solid * 100 >= TOTAL_SAMPLES);
                if has_meaningful_contact {
                    let raw_face_y = if is_front {
                        stock_min[1] + (iy as f64) * dy
                    } else {
                        stock_min[1] + ((iy + 1) as f64) * dy
                    };
                    let mut contact_y = raw_face_y.clamp(stock_min[1], stock_max[1]);
                    if is_front && (contact_y - stock_min[1]).abs() <= 1.05 * dy {
                        contact_y = stock_min[1];
                    } else if !is_front && (stock_max[1] - contact_y).abs() <= 1.05 * dy {
                        contact_y = stock_max[1];
                    }
                    found_row = Some((contact_y, e_rows, b_air, t_solid, x_sum, e_x_w_sum));
                    break;
                }
            }
            if let Some((y_c, e_rows, b_air, t_solid, x_sum, e_x_w_sum)) = found_row {
                actual_jaw_y = y_c;
                contact_y_opt = Some(y_c);
                engaged_rows = e_rows;
                bottom_air_rows = b_air;
                total_solid = t_solid;
                contact_x_sum = x_sum;
                engaged_x_width_sum = e_x_w_sum;
            }
        } else {
            return (None, false, None, None);
        }

        let effective_grip_h = (engaged_rows as f64 / NZ_SAMPLES as f64) * nominal_grip_h;
        let bottom_notch_h = (bottom_air_rows as f64 / NZ_SAMPLES as f64) * nominal_grip_h;
        let contact_pct = 100.0 * (total_solid as f64) / (TOTAL_SAMPLES as f64);
        let engaged_x_width_avg = if engaged_rows > 0 {
            engaged_x_width_sum / (engaged_rows as f64)
        } else {
            0.0
        };
        let contact_x_center = if total_solid > 0 {
            contact_x_sum / (total_solid as f64)
        } else {
            cx
        };
        let off_center_offset = (contact_x_center - cx).abs();
        let is_off_center = total_solid > 0 && off_center_offset > 0.30 * sx;

        // 1. True zero jaw grip (< 0.5mm effective grip or 0% solid contact) -> HARD BLOCKING ERROR!
        if effective_grip_h < 0.5 || total_solid == 0 {
            let reason_suffix = if total_solid == 0 {
                " — jaw closes into open air with 0% solid workpiece contact".to_string()
            } else {
                " — narrow/unsupported sliver contact only, wide cavity or L-step behind jaw".to_string()
            };
            let msg = format!(
                "{label} vise jaw only touches ~{effective_grip_h:.1}mm of the {nominal_grip_h:.1}mm jaw height on solid stock ({contact_pct:.0}% grip{reason_suffix}). Part cannot be safely clamped."
            );
            return (
                contact_y_opt,
                false,
                Some(SimCollision {
                    code: "CNC-SIM06".into(),
                    kind: "zero_vise_grip".into(),
                    message: msg,
                    setup_index: sm.index,
                    setup_title: sm.title.clone(),
                    step_index: 0,
                    step_title: "Workholding Setup".into(),
                    move_index: 0,
                    source_line: exp_setup.span.line,
                    tool_name: None,
                    x: r2(cx),
                    y: r2(actual_jaw_y),
                    z: r2(jaw_top_z),
                    dia: None,
                }),
                None,
            );
        }

        let prior_removed_grip =
            effective_grip_h < nominal_grip_h * 0.65 && (nominal_grip_h - effective_grip_h) >= 3.0;
        let severe_air_jaw =
            effective_grip_h < 2.0 || (contact_pct < 8.0 && engaged_x_width_avg < 12.0);
        let shallow_stepped_grip = prior_removed_grip
            && (effective_grip_h < 10.0 || (part_h >= 50.0 && effective_grip_h / part_h < 0.12));
        let deep_bottom_void = prior_removed_grip
            && bottom_notch_h >= 6.0
            && (bottom_notch_h >= 15.0 || bottom_notch_h >= nominal_grip_h * 0.40);

        let opp_end = if contact_x_center < cx { "+X" } else { "-X" };

        if severe_air_jaw || shallow_stepped_grip || deep_bottom_void {
            let reason_suffix = if deep_bottom_void && !shallow_stepped_grip && !severe_air_jaw {
                format!(
                    " — overhanging upper lip above a {:.1}mm deep bottom air void cut by prior setup",
                    bottom_notch_h
                )
            } else if bottom_notch_h >= 2.0 {
                format!(" — {:.1}mm bottom notch/step cut by prior setup", bottom_notch_h)
            } else {
                String::new()
            };
            let racking_suffix = if is_off_center {
                format!(
                    " Contact is also off-center by {:.1}mm — place a spacer block at the opposite ({opp_end}) end to prevent jaw racking.",
                    off_center_offset
                )
            } else {
                String::new()
            };
            let msg = format!(
                "{label} vise jaw only touches ~{effective_grip_h:.1}mm of the {nominal_grip_h:.1}mm jaw height on solid stock ({contact_pct:.0}% grip{reason_suffix}). Part may tip or pull out under cutting load.{racking_suffix}"
            );
            return (
                contact_y_opt,
                true,
                None,
                Some(SimCollision {
                    code: "CNC-SIM06".into(),
                    kind: "insufficient_vise_grip".into(),
                    message: msg,
                    setup_index: sm.index,
                    setup_title: sm.title.clone(),
                    step_index: 0,
                    step_title: "Workholding Setup".into(),
                    move_index: 0,
                    source_line: exp_setup.span.line,
                    tool_name: None,
                    x: r2(contact_x_center),
                    y: r2(actual_jaw_y),
                    z: r2(jaw_top_z),
                    dia: None,
                }),
            );
        }

        // Full-height solid grip on an off-center single-leg L-bracket -> advise spacer block!
        if is_off_center {
            let msg = format!(
                "{label} vise jaw only grips one end of the workpiece (~{engaged_x_width_avg:.0}mm wide, centroid off-center by {off_center_offset:.1}mm across {sx:.0}mm stock) — add a matching spacer block at the opposite ({opp_end}) end to prevent movable-jaw racking."
            );
            return (
                contact_y_opt,
                true,
                None,
                Some(SimCollision {
                    code: "CNC-SIM06".into(),
                    kind: "off_center_vise_grip".into(),
                    message: msg,
                    setup_index: sm.index,
                    setup_title: sm.title.clone(),
                    step_index: 0,
                    step_title: "Workholding Setup".into(),
                    move_index: 0,
                    source_line: exp_setup.span.line,
                    tool_name: None,
                    x: r2(contact_x_center),
                    y: r2(actual_jaw_y),
                    z: r2(jaw_top_z),
                    dia: None,
                }),
            );
        }

        (contact_y_opt, true, None, None)
    };

    let (front_contact, front_ok, front_err, front_warn) = eval_jaw("Front (-Y)", stock_min[1], true);
    if let Some(e) = front_err {
        all_collisions.push(e);
    }
    if let Some(w) = front_warn {
        sim_warnings.push(w);
    }
    let (rear_contact, rear_ok, rear_err, rear_warn) = eval_jaw("Rear (+Y)", stock_max[1], false);
    if let Some(e) = rear_err {
        all_collisions.push(e);
    }
    if let Some(w) = rear_warn {
        sim_warnings.push(w);
    }

    let (front_jaw_y_mm, rear_jaw_y_mm) = match (front_contact, rear_contact) {
        (Some(fy), Some(ry)) => {
            let fy = fy.clamp(stock_min[1], stock_max[1]);
            let ry = ry.clamp(stock_min[1], stock_max[1]);
            if r2(fy) < r2(ry) - 1.0 {
                (Some(fy), Some(ry))
            } else {
                (None, None)
            }
        }
        _ => (None, None),
    };

    let (front_parallel_y_mm, rear_parallel_y_mm) = if let Some(pz) = parallels_top_z {
        audit_parallel_support(
            exp_setup,
            sm,
            stock_min,
            stock_max,
            pz,
            true,
            front_jaw_y_mm,
            rear_jaw_y_mm,
            vol_grid,
            heights,
            bottom_z,
            nx,
            ny,
            all_collisions,
        )
    } else {
        (None, None)
    };

    ViseWorkholdingAuditResult {
        front_jaw_y_mm,
        rear_jaw_y_mm,
        front_parallel_y_mm,
        rear_parallel_y_mm,
        had_front_contact: front_ok,
        had_rear_contact: rear_ok,
    }
}

fn extract_stock_polygon(prog: &ExpandedProgram) -> Option<Vec<(f64, f64)>> {
    let form = prog.stock.get("form").and_then(EvalVal::as_str).unwrap_or("");
    if let Some(cname) = prog.stock.get("contour").and_then(EvalVal::as_str) {
        if let Some(c) = prog.contours.get(cname) {
            if let Some(pts) = crate::geom2d::contour_to_polygon(c) {
                if pts.len() >= 3 {
                    return Some(pts);
                }
            }
        }
    }
    if form != "polygon" && !prog.stock.contains_key("points") && !prog.stock.contains_key("vertices") {
        return None;
    }
    let raw = prog.stock.get("points").or_else(|| prog.stock.get("vertices"));
    let verts = parse_eval_vertices(raw, prog.stock.get("bulges"));
    let pts = tessellate_loop(&verts, DEFAULT_ARC_SEGS);
    if pts.len() >= 3 { Some(pts) } else { None }
}

fn extract_sim_clamps(
    wh: &HashMap<String, EvalVal>,
    wp_bounds: Option<&crate::workholding_stages::WorkpieceXyBounds>,
) -> Vec<SimClampBox> {
    let mut out = Vec::new();
    let Some(EvalVal::List(items)) = wh.get("keep_out") else {
        return out;
    };
    let wb_arr = wp_bounds.map(|b| {
        [
            r2(b.effective[0]),
            r2(b.effective[1]),
            r2(b.effective[2]),
            r2(b.effective[3]),
        ]
    });
    for (ci, it) in items.iter().enumerate() {
        if let EvalVal::Call { name, kwargs, .. } = it {
            if name != "clamp" && name != "polygon_clamp" {
                continue;
            }
            let cname = kwargs
                .get("name")
                .and_then(EvalVal::as_str)
                .unwrap_or("clamp")
                .to_string();
            let z_top = q_val(kwargs.get("z_top"), &[Dimension::Length]).unwrap_or(15.0);
            let mount = kwargs
                .get("mount")
                .and_then(EvalVal::as_str)
                .map(str::to_string);
            let clamp_force_kn = q_val(kwargs.get("force_kn"), &[Dimension::Count])
                .or_else(|| q_val(wh.get("clamp_force_kn"), &[Dimension::Count]))
                .filter(|v| v.is_finite() && *v > 0.0);
            let parsed_sc = crate::workholding_stages::parse_clamp_eval(it, ci);
            let grip = wp_bounds.and_then(|b| {
                parsed_sc
                    .as_ref()
                    .map(|sc| crate::workholding_stages::compute_clamp_grip(sc, b))
            });
            let stud_box = parsed_sc.as_ref().and_then(|sc| sc.stud_keepout_box());
            let mut pushed_primary = false;
            if let Some(poly_val) = kwargs.get("polygon").or_else(|| kwargs.get("points")) {
                let verts = parse_eval_vertices(Some(poly_val), kwargs.get("bulges"));
                let pts = tessellate_loop(&verts, DEFAULT_ARC_SEGS);
                if let Some((x0, x1, y0, y1)) = polygon_bounds(&pts) {
                    out.push(SimClampBox {
                        name: cname.clone(),
                        x_min: r2(x0),
                        x_max: r2(x1),
                        y_min: r2(y0),
                        y_max: r2(y1),
                        z_top: r2(z_top),
                        installed_at_segment: None,
                        released_at_segment: None,
                        polygon: Some(pts.into_iter().map(|(x, y)| [r2(x), r2(y)]).collect()),
                        bite_mm: grip.map(|g| r2(g.bite_mm)),
                        overhang_mm: grip.map(|g| r2(g.overhang_mm)),
                        workpiece_bounds: wb_arr,
                        mount: mount.clone(),
                        is_stud: false,
                        force_kn: clamp_force_kn,
                    });
                    pushed_primary = true;
                }
            }
            if !pushed_primary {
                let center = match kwargs.get("center") {
                    Some(EvalVal::Tuple(t)) if t.len() == 2 => Some((
                        t[0].as_qty().map(|q| q.value).unwrap_or(0.0),
                        t[1].as_qty().map(|q| q.value).unwrap_or(0.0),
                    )),
                    _ => None,
                };
                let size = match kwargs.get("size") {
                    Some(EvalVal::Tuple(t)) if t.len() == 2 => Some((
                        t[0].as_qty().map(|q| q.value).unwrap_or(20.0),
                        t[1].as_qty().map(|q| q.value).unwrap_or(20.0),
                    )),
                    _ => None,
                };
                if let (Some((cx, cy)), Some((sx, sy))) = (center, size) {
                    let hx = sx.abs() / 2.0;
                    let hy = sy.abs() / 2.0;
                    out.push(SimClampBox {
                        name: cname.clone(),
                        x_min: r2(cx - hx),
                        x_max: r2(cx + hx),
                        y_min: r2(cy - hy),
                        y_max: r2(cy + hy),
                        z_top: r2(z_top),
                        installed_at_segment: None,
                        released_at_segment: None,
                        polygon: None,
                        bite_mm: grip.map(|g| r2(g.bite_mm)),
                        overhang_mm: grip.map(|g| r2(g.overhang_mm)),
                        workpiece_bounds: wb_arr,
                        mount: mount.clone(),
                        is_stud: false,
                        force_kn: clamp_force_kn,
                    });
                    pushed_primary = true;
                }
            }
            if pushed_primary {
                if let Some(([sx0, sx1], [sy0, sy1], sz_top)) = stud_box {
                    out.push(SimClampBox {
                        name: format!("{cname}_stud"),
                        x_min: r2(sx0),
                        x_max: r2(sx1),
                        y_min: r2(sy0),
                        y_max: r2(sy1),
                        z_top: r2(sz_top),
                        installed_at_segment: None,
                        released_at_segment: None,
                        polygon: None,
                        bite_mm: None,
                        overhang_mm: None,
                        workpiece_bounds: wb_arr,
                        mount,
                        is_stud: true,
                        force_kn: None,
                    });
                }
            }
        }
    }
    out
}

fn disk_hits_box(x: f64, y: f64, r: f64, c: &SimClampBox) -> bool {
    if !x.is_finite()
        || !y.is_finite()
        || !c.x_min.is_finite()
        || !c.x_max.is_finite()
        || !c.y_min.is_finite()
        || !c.y_max.is_finite()
    {
        return false;
    }
    let (x_lo, x_hi) = if c.x_min <= c.x_max {
        (c.x_min, c.x_max)
    } else {
        (c.x_max, c.x_min)
    };
    let (y_lo, y_hi) = if c.y_min <= c.y_max {
        (c.y_min, c.y_max)
    } else {
        (c.y_max, c.y_min)
    };
    let cx = x.clamp(x_lo, x_hi);
    let cy = y.clamp(y_lo, y_hi);
    let dx = x - cx;
    let dy = y - cy;
    if (dx * dx + dy * dy) > r.max(0.0).powi(2) {
        return false;
    }
    if let Some(ref poly) = c.polygon {
        let pts: Vec<(f64, f64)> = poly.iter().map(|p| (p[0], p[1])).collect();
        return point_to_polygon_signed_dist(x, y, &pts) <= r.max(0.0);
    }
    true
}

#[allow(clippy::too_many_arguments)]
fn max_height_under_disk(
    heights: &[f64],
    bottom_z: &[f64],
    stock_min: [f64; 3],
    dx: f64,
    dy: f64,
    nx: usize,
    ny: usize,
    x: f64,
    y: f64,
    r: f64,
) -> Option<f64> {
    let ix_min = (((x - r - stock_min[0]) / dx).floor() as isize).max(0) as usize;
    let ix_max = (((x + r - stock_min[0]) / dx).ceil() as isize).min((nx - 1) as isize);
    let iy_min = (((y - r - stock_min[1]) / dy).floor() as isize).max(0) as usize;
    let iy_max = (((y + r - stock_min[1]) / dy).ceil() as isize).min((ny - 1) as isize);
    if ix_max < ix_min as isize || iy_max < iy_min as isize {
        return None;
    }
    let r2_lim = r * r;
    let mut best: Option<f64> = None;
    for iy in iy_min..=(iy_max as usize) {
        let cy = stock_min[1] + (iy as f64 + 0.5) * dy;
        let ddy = cy - y;
        let row_off = iy * nx;
        for ix in ix_min..=(ix_max as usize) {
            let cx = stock_min[0] + (ix as f64 + 0.5) * dx;
            let ddx = cx - x;
            let hit = if r <= 1e-6 {
                ddx.abs() <= dx * 0.55 && ddy.abs() <= dy * 0.55
            } else {
                ddx * ddx + ddy * ddy <= r2_lim
            };
            if hit {
                let idx = row_off + ix;
                let h = heights[idx];
                // Skip true void cells (where Op 1 or prior cutting already broke through)
                if h <= bottom_z[idx] + 0.04 {
                    continue;
                }
                best = Some(best.map_or(h, |b| b.max(h)));
            }
        }
    }
    best
}

#[derive(Debug, Clone, Copy, Default)]
struct CarveStats {
    cells_cut: usize,
    removed_vol_mm3: f64,
    max_ap_mm: f64,
    min_perp_mm: f64,
    max_perp_mm: f64,
    has_perp: bool,
    plunge_solid_cells: usize,
    plunge_core_solid_cells: usize,
    center_cell_solid: bool,
    max_plunge_overcut_mm: f64,
}

impl CarveStats {
    #[inline]
    fn actual_ae_mm(&self, tool_r: f64) -> f64 {
        if self.has_perp {
            (self.max_perp_mm - self.min_perp_mm).clamp(0.0, 2.0 * tool_r)
        } else {
            0.0
        }
    }

    #[inline]
    fn is_one_sided_crescent(&self, tool_r: f64, cell_xy: f64) -> bool {
        if !self.has_perp {
            return true;
        }
        let tol = 0.15 * tool_r + 0.55 * cell_xy;
        self.min_perp_mm >= -tol || self.max_perp_mm <= tol
    }

    #[inline]
    fn merge(&mut self, other: &Self) {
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

#[derive(Debug, Clone, Copy)]
struct PlannedEngagement {
    ae_mm: f64,
    ap_mm: f64,
    allows_opening_slot: bool,
}

/// Extract physical stepped holder tiers `(dia_mm, z_from_tip_mm)` for live uncut stock-wall checks.
/// Explicit `holder_stages` use their exact declared heights; implicit `holder_dia` uses exact `reach`.
fn extract_stock_holder_stages(
    tool: &HashMap<String, EvalVal>,
    reach: Option<f64>,
) -> Vec<crate::turning_geom::SteppedHolderStage> {
    let mut stages = Vec::new();
    if let Some(EvalVal::List(items)) = tool.get("holder_stages") {
        for item in items {
            if let EvalVal::Tuple(t) = item {
                if t.len() == 2 {
                    if let (Some(d), Some(z)) = (
                        q_val(Some(&t[0]), &[Dimension::Length, Dimension::Diameter]),
                        q_val(Some(&t[1]), &[Dimension::Length]),
                    ) {
                        stages.push(crate::turning_geom::SteppedHolderStage {
                            dia_mm: d,
                            z_from_tip_mm: z,
                        });
                    }
                }
            }
        }
    }
    if let (Some(hd), Some(r)) = (
        q_val(tool.get("holder_dia"), &[Dimension::Length, Dimension::Diameter]),
        reach,
    ) {
        stages.push(crate::turning_geom::SteppedHolderStage {
            dia_mm: hd,
            z_from_tip_mm: r.max(0.0),
        });
    }
    stages
}

struct PlannedEngagementMaps {
    by_line_tool_op: HashMap<(usize, usize, String, String), PlannedEngagement>,
    by_line_tool: HashMap<(usize, usize, String), PlannedEngagement>,
    by_step_tool_op: HashMap<(usize, String, String), PlannedEngagement>,
    by_line: HashMap<(usize, usize), PlannedEngagement>,
    by_step_op: HashMap<(usize, String), PlannedEngagement>,
}

impl PlannedEngagementMaps {
    fn lookup(
        &self,
        step_index: usize,
        source_line: usize,
        tool_name: Option<&str>,
        op_kind: &str,
    ) -> Option<PlannedEngagement> {
        if let Some(tool) = tool_name.filter(|t| !t.is_empty()) {
            if let Some(&e) = self.by_line_tool_op.get(&(
                step_index,
                source_line,
                tool.to_string(),
                op_kind.to_string(),
            )) {
                return Some(e);
            }
            if let Some(&e) = self
                .by_line_tool
                .get(&(step_index, source_line, tool.to_string()))
            {
                return Some(e);
            }
            if let Some(&e) = self
                .by_step_tool_op
                .get(&(step_index, tool.to_string(), op_kind.to_string()))
            {
                return Some(e);
            }
        }
        self.by_line
            .get(&(step_index, source_line))
            .or_else(|| self.by_step_op.get(&(step_index, op_kind.to_string())))
            .copied()
    }
}

fn build_planned_engagement_maps(
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
) -> PlannedEngagementMaps {
    let mut maps = PlannedEngagementMaps {
        by_line_tool_op: HashMap::new(),
        by_line_tool: HashMap::new(),
        by_step_tool_op: HashMap::new(),
        by_line: HashMap::new(),
        by_step_op: HashMap::new(),
    };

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
            let tool_name = op.fields.get("tool").and_then(EvalVal::as_str);
            let tool_fields = tool_name.and_then(|n| prog.tools.get(n));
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
                    "pocket" => crate::adaptive_mill::effective_pocket_ae_mm(
                        prog,
                        Some(exp_setup),
                        op,
                        tdia,
                    )
                    .unwrap_or(tdia * 0.55),
                    "level_rough" => tdia * 0.55,
                    "rest_pocket" | "adaptive" => tdia * 0.45,
                    // Profile ops without explicit step_over may cut full width into raw stock
                    _ => tdia,
                }
            };

            let allows_opening_slot = match op.kind.as_str() {
                "rest_pocket" | "level_rough" | "face_mill" => true,
                "pocket" | "adaptive" => {
                    let mat_phys = crate::cutting_physics::MaterialPhysics::lookup(
                        &prog.material,
                        prog.hardness_hb,
                    );
                    let is_conventional_non_hem_rough = ae_mm >= 0.33 * tdia
                        && ap_mm
                            <= (if mat_phys.work_hardening_skin_mm >= 0.010 {
                                0.50 * tdia
                            } else {
                                0.85 * tdia
                            }) + 1e-6;
                    if ae_mm >= 0.85 * tdia || is_conventional_non_hem_rough {
                        true
                    } else if let Some(tf) = tool_fields {
                        let flutes = q_val(tf.get("flutes"), &[Dimension::Count])
                            .unwrap_or(3.0)
                            .max(1.0);
                        let flute_len = q_val(tf.get("flute_len"), &[Dimension::Length])
                            .unwrap_or(tdia * 2.0);
                        let tool_spec = crate::auto_params::build_tool_mechanics_spec(
                            tf, tdia, flutes, flute_len,
                        );
                        let rpm = op
                            .fields
                            .get("speed")
                            .and_then(EvalVal::as_qty)
                            .map(|q| match q.dimension {
                                Dimension::SpindleSpeed => q.value.max(1.0),
                                Dimension::SurfaceSpeed => {
                                    (1000.0 * q.value.max(0.1)) / (std::f64::consts::PI * tdia)
                                }
                                _ => 2000.0,
                            })
                            .unwrap_or(2000.0);
                        let planned_feed = op
                            .fields
                            .get("feed")
                            .and_then(EvalVal::as_qty)
                            .map(|q| match q.dimension {
                                Dimension::FeedPerMin => q.value,
                                Dimension::FeedPerTooth => q.value * rpm * flutes,
                                Dimension::FeedPerRev => q.value * rpm,
                                _ => q.value,
                            })
                            .unwrap_or(200.0)
                            .max(1.0);
                        let is_tsc = crate::process_health::is_tsc_coolant(op, Some(tf));
                        let full_slot_eng =
                            crate::cutting_physics::EngagementState::full_slot(tdia, ap_mm);
                        let rep = crate::cutting_physics::evaluate_milling_mechanics_at_feed(
                            &mat_phys,
                            &tool_spec,
                            &full_slot_eng,
                            rpm,
                            planned_feed,
                            is_tsc,
                        );
                        rep.von_mises_stress_mpa <= rep.allowable_stress_mpa * 1.25
                    } else {
                        ae_mm >= 0.50 * tdia
                    }
                }
                _ => false,
            };

            let eng = PlannedEngagement {
                ae_mm: ae_mm.max(0.25),
                ap_mm: ap_mm.max(0.15),
                allows_opening_slot,
            };
            if let Some(tn) = tool_name.filter(|t| !t.is_empty()) {
                maps.by_line_tool_op
                    .insert((st.index, op.span.line, tn.to_string(), op.kind.clone()), eng);
                maps.by_line_tool
                    .entry((st.index, op.span.line, tn.to_string()))
                    .or_insert(eng);
                maps.by_step_tool_op
                    .entry((st.index, tn.to_string(), op.kind.clone()))
                    .or_insert(eng);
            }
            maps.by_line.entry((st.index, op.span.line)).or_insert(eng);
            maps.by_step_op.entry((st.index, op.kind.clone())).or_insert(eng);
        }
    }

    maps
}

#[allow(clippy::too_many_arguments)]
fn carve_shaped_disk(
    heights: &mut [f64],
    bottom_z: &[f64],
    stock_min: [f64; 3],
    dx: f64,
    dy: f64,
    nx: usize,
    ny: usize,
    x: f64,
    y: f64,
    r: f64,
    shape: ToolTipShape,
    tip_z: f64,
    z_floor: f64,
) -> CarveStats {
    let mut stats = CarveStats::default();
    let eff_r = r + 0.08;
    let ix_min = (((x - eff_r - stock_min[0]) / dx).floor() as isize).max(0) as usize;
    let ix_max = (((x + eff_r - stock_min[0]) / dx).ceil() as isize).min((nx - 1) as isize);
    let iy_min = (((y - eff_r - stock_min[1]) / dy).floor() as isize).max(0) as usize;
    let iy_max = (((y + eff_r - stock_min[1]) / dy).ceil() as isize).min((ny - 1) as isize);
    if ix_max < ix_min as isize || iy_max < iy_min as isize {
        return stats;
    }
    let cell_area = dx * dy;
    let cell_diag = (dx * dx + dy * dy).sqrt();
    let core_r2 = (0.35 * r).powi(2);
    let r2_lim = eff_r * eff_r;
    // Check exact tool-axis center cell before carving so edge-grazing chamfers over open air don't trigger CNC-SIM04
    let center_ix = ((x - stock_min[0]) / dx).floor() as isize;
    let center_iy = ((y - stock_min[1]) / dy).floor() as isize;
    if center_ix >= 0 && center_ix < nx as isize && center_iy >= 0 && center_iy < ny as isize {
        let cidx = (center_iy as usize) * nx + (center_ix as usize);
        let old_ch = heights[cidx];
        let z_cut_c = tip_z.max(z_floor);
        if old_ch > bottom_z[cidx] + 0.04 && old_ch > z_cut_c + 0.15 {
            stats.center_cell_solid = true;
        }
    }
    let mut carved_any = false;
    for iy in iy_min..=(iy_max as usize) {
        let cy = stock_min[1] + (iy as f64 + 0.5) * dy;
        let ddy = cy - y;
        let row_off = iy * nx;
        for ix in ix_min..=(ix_max as usize) {
            let cx = stock_min[0] + (ix as f64 + 0.5) * dx;
            let ddx = cx - x;
            let d2 = ddx * ddx + ddy * ddy;
            if d2 <= r2_lim {
                carved_any = true;
                let z_cut = shape.z_at_radius(tip_z, d2.sqrt().min(r)).max(z_floor);
                let idx = row_off + ix;
                let old_h = heights[idx];
                if z_cut < old_h {
                    let eff_z_new = z_cut.max(bottom_z[idx]);
                    let cell_ap = (old_h - eff_z_new).max(0.0);
                    if cell_ap > 1e-4 {
                        stats.cells_cut += 1;
                        stats.removed_vol_mm3 += cell_ap * cell_area;
                        if cell_ap > stats.max_ap_mm {
                            stats.max_ap_mm = cell_ap;
                        }
                    }
                    if old_h > tip_z + 0.10 && cell_ap > 0.10 {
                        stats.plunge_solid_cells += 1;
                        let overcut = old_h - tip_z;
                        if overcut > stats.max_plunge_overcut_mm {
                            stats.max_plunge_overcut_mm = overcut;
                        }
                        if d2 <= core_r2 {
                            stats.plunge_core_solid_cells += 1;
                        }
                    }
                    heights[idx] = if z_cut <= bottom_z[idx] + 0.04 {
                        z_floor
                    } else {
                        z_cut
                    };
                }
            }
        }
    }
    // Guarantee small drills / spot drills (r < cell_diag/2) never vanish between cell centers
    if !carved_any || r < 0.5 * cell_diag {
        let ix = ((x - stock_min[0]) / dx).floor() as isize;
        let iy = ((y - stock_min[1]) / dy).floor() as isize;
        if ix >= 0 && ix < nx as isize && iy >= 0 && iy < ny as isize {
            let idx = (iy as usize) * nx + (ix as usize);
            let z_cut = tip_z.max(z_floor);
            let old_h = heights[idx];
            if z_cut < old_h {
                let eff_z_new = z_cut.max(bottom_z[idx]);
                let cell_ap = (old_h - eff_z_new).max(0.0);
                if cell_ap > 1e-4 {
                    stats.cells_cut += 1;
                    stats.removed_vol_mm3 += cell_ap * cell_area;
                    if cell_ap > stats.max_ap_mm {
                        stats.max_ap_mm = cell_ap;
                    }
                }
                if old_h > tip_z + 0.10 && cell_ap > 0.10 {
                    stats.plunge_solid_cells += 1;
                    stats.plunge_core_solid_cells += 1;
                    let overcut = old_h - tip_z;
                    if overcut > stats.max_plunge_overcut_mm {
                        stats.max_plunge_overcut_mm = overcut;
                    }
                }
                heights[idx] = if z_cut <= bottom_z[idx] + 0.04 {
                    z_floor
                } else {
                    z_cut
                };
            }
        }
    }
    stats
}

/// Analytical 2D capsule sweep: visits every grid cell in the segment's bounding box ONCE,
/// computing exact closest-point distance, interpolated Z along `(x0,y0,z0)->(x1,y1,z1)`,
/// and O(1) inline cutting engagement statistics (`CarveStats`) with zero second pass.
#[allow(clippy::too_many_arguments)]
fn carve_shaped_capsule(
    heights: &mut [f64],
    bottom_z: &[f64],
    stock_min: [f64; 3],
    dx: f64,
    dy: f64,
    nx: usize,
    ny: usize,
    x0: f64,
    y0: f64,
    z0: f64,
    x1: f64,
    y1: f64,
    z1: f64,
    r: f64,
    shape: ToolTipShape,
    z_floor: f64,
) -> CarveStats {
    let vx = x1 - x0;
    let vy = y1 - y0;
    let seg_len2 = vx * vx + vy * vy;
    if seg_len2 < 1e-8 {
        return carve_shaped_disk(
            heights,
            bottom_z,
            stock_min,
            dx,
            dy,
            nx,
            ny,
            x1,
            y1,
            r,
            shape,
            z0.min(z1),
            z_floor,
        );
    }

    let mut stats = CarveStats::default();
    let eff_r = r + 0.08;
    let min_x = x0.min(x1) - eff_r;
    let max_x = x0.max(x1) + eff_r;
    let min_y = y0.min(y1) - eff_r;
    let max_y = y0.max(y1) + eff_r;

    let ix_min = (((min_x - stock_min[0]) / dx).floor() as isize).max(0) as usize;
    let ix_max = (((max_x - stock_min[0]) / dx).ceil() as isize).min((nx - 1) as isize);
    let iy_min = (((min_y - stock_min[1]) / dy).floor() as isize).max(0) as usize;
    let iy_max = (((max_y - stock_min[1]) / dy).ceil() as isize).min((ny - 1) as isize);
    if ix_max < ix_min as isize || iy_max < iy_min as isize {
        return stats;
    }

    let r2_lim = eff_r * eff_r;
    let inv_len2 = 1.0 / seg_len2;
    let inv_len = inv_len2.sqrt();
    let nx_u = -vy * inv_len;
    let ny_u = vx * inv_len;
    let cell_area = dx * dy;
    let dz = z1 - z0;

    for iy in iy_min..=(iy_max as usize) {
        let cy = stock_min[1] + (iy as f64 + 0.5) * dy;
        let wy = cy - y0;
        let row_off = iy * nx;
        for ix in ix_min..=(ix_max as usize) {
            let cx = stock_min[0] + (ix as f64 + 0.5) * dx;
            let wx = cx - x0;
            let t = ((wx * vx + wy * vy) * inv_len2).clamp(0.0, 1.0);
            let px = x0 + t * vx;
            let py = y0 + t * vy;
            let ddx = cx - px;
            let ddy = cy - py;
            let d2 = ddx * ddx + ddy * ddy;
            if d2 <= r2_lim {
                let tip_z = z0 + t * dz;
                let z_cut = shape.z_at_radius(tip_z, d2.sqrt().min(r)).max(z_floor);
                let idx = row_off + ix;
                let old_h = heights[idx];
                if z_cut < old_h {
                    let eff_z_new = z_cut.max(bottom_z[idx]);
                    let cell_ap = (old_h - eff_z_new).max(0.0);
                    if cell_ap > 1e-4 {
                        stats.cells_cut += 1;
                        stats.removed_vol_mm3 += cell_ap * cell_area;
                        if cell_ap > stats.max_ap_mm {
                            stats.max_ap_mm = cell_ap;
                        }
                        if cell_ap > 0.15 {
                            let perp = ddx * nx_u + ddy * ny_u;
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
                    }
                    heights[idx] = if z_cut <= bottom_z[idx] + 0.04 {
                        z_floor
                    } else {
                        z_cut
                    };
                }
            }
        }
    }
    stats
}

// ============================================================================
// 4-AXIS SETUP REFERENCING PLAN BUILDERS (MILL3 / MILL5 / MILL-TURN / LATHE)
// ============================================================================

#[derive(Debug, Clone)]
struct PublishedDatumGeom {
    src_rot: crate::motion::Mat3i,
    cx: f64,
    cy: f64,
    bounds: Option<(f64, f64, f64, f64)>, // (min_x, max_x, min_y, max_y)
}

#[inline]
fn r3(v: f64) -> f64 {
    let r = (v * 1000.0).round() / 1000.0;
    if r == 0.0 { 0.0 } else { r }
}

fn fmt_signed3(v: f64) -> String {
    let v = r3(v);
    if v >= 0.0 {
        format!("+{v:.3}")
    } else {
        format!("{v:.3}")
    }
}

fn fmt_compact_num(v: f64) -> String {
    let v = r3(v);
    if (v - v.round()).abs() < 1e-4 {
        format!("{}", v.round() as i64)
    } else if ((v * 10.0) - (v * 10.0).round()).abs() < 1e-4 {
        format!("{v:.1}")
    } else if ((v * 100.0) - (v * 100.0).round()).abs() < 1e-4 {
        format!("{v:.2}")
    } else {
        format!("{v:.3}")
    }
}

fn short_datum_chip(tag: &str, fallback: &str) -> String {
    let clean = tag.trim();
    if clean.is_empty() {
        return fallback.to_string();
    }
    let stripped = clean
        .strip_prefix("D_")
        .or_else(|| clean.strip_prefix("d_"))
        .or_else(|| clean.strip_prefix("DATUM_"))
        .or_else(|| clean.strip_prefix("datum_"))
        .unwrap_or(clean);
    let parts: Vec<&str> = stripped.split('_').filter(|s| !s.is_empty()).collect();
    if parts.is_empty() {
        return fallback.to_string();
    }
    let title = |w: &str| -> String {
        let mut ch = w.chars();
        match ch.next() {
            Some(c) => {
                let mut s = c.to_uppercase().to_string();
                s.push_str(&ch.as_str().to_ascii_lowercase());
                s
            }
            None => String::new(),
        }
    };
    if parts.len() == 2 && parts[1].len() == 1 {
        format!("{}-{}", title(parts[0]), parts[1].to_ascii_uppercase())
    } else {
        parts.into_iter().map(title).collect::<Vec<_>>().join(" ")
    }
}

fn eval_tuple_xy(v: Option<&EvalVal>) -> Option<(f64, f64)> {
    match v {
        Some(EvalVal::Tuple(t)) if t.len() == 2 => Some((
            t[0].as_qty().map(|q| q.value).unwrap_or(0.0),
            t[1].as_qty().map(|q| q.value).unwrap_or(0.0),
        )),
        _ => None,
    }
}

fn contour_center_and_bounds_xy(
    cont: &crate::expander::EvaluatedContour,
    tr: &crate::expander::Transform2D,
) -> (Option<(f64, f64)>, Option<(f64, f64, f64, f64)>) {
    for it in &cont.items {
        if it.kind == "rect" {
            let (cx, cy) = eval_tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let center = tr.apply_xy(cx, cy);
            if let Some((w, h)) = eval_tuple_xy(it.fields.get("size")) {
                let hw = w.abs() * 0.5;
                let hh = h.abs() * 0.5;
                let pts = [
                    tr.apply_xy(cx - hw, cy - hh),
                    tr.apply_xy(cx + hw, cy - hh),
                    tr.apply_xy(cx + hw, cy + hh),
                    tr.apply_xy(cx - hw, cy + hh),
                ];
                let min_x = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
                let max_x = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
                let min_y = pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
                let max_y = pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
                return (Some(center), Some((min_x, max_x, min_y, max_y)));
            }
            return (Some(center), None);
        } else if it.kind == "circle" {
            let (cx, cy) = eval_tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let (tx, ty) = tr.apply_xy(cx, cy);
            let r_opt = q_val(it.fields.get("dia"), &[Dimension::Length, Dimension::Diameter])
                .map(|d| d.abs() * 0.5)
                .or_else(|| q_val(it.fields.get("rad"), &[Dimension::Length]).map(f64::abs));
            let bnds = r_opt.map(|r| (tx - r, tx + r, ty - r, ty + r));
            return (Some((tx, ty)), bnds);
        } else if it.kind == "polygon" {
            if let Some(v) = it.fields.get("points") {
                let verts = parse_eval_vertices(Some(v), it.fields.get("bulges"));
                if !verts.is_empty() {
                    let poly = tessellate_loop(&verts, DEFAULT_ARC_SEGS);
                    if !poly.is_empty() {
                        let tpoly: Vec<(f64, f64)> =
                            poly.into_iter().map(|p| tr.apply_xy(p.0, p.1)).collect();
                        if let Some((min_x, min_y, max_x, max_y)) = polygon_bounds(&tpoly) {
                            let cx = (min_x + max_x) * 0.5;
                            let cy = (min_y + max_y) * 0.5;
                            return (Some((cx, cy)), Some((min_x, max_x, min_y, max_y)));
                        }
                    }
                }
            }
        }
    }
    (None, None)
}

fn collect_setup_published_datums(
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
    setup_rot: crate::motion::Mat3i,
    published: &mut HashMap<String, PublishedDatumGeom>,
) {
    for st in &exp_setup.steps {
        for op in &st.ops {
            let mut pub_tags: Vec<String> = Vec::new();
            if let Some(dtag) = op.fields.get("datum_tag").and_then(EvalVal::as_str) {
                if !dtag.is_empty() {
                    pub_tags.push(dtag.to_string());
                }
            }
            if let Some(EvalVal::List(tags)) = op.fields.get("datum_tags") {
                for tv in tags {
                    if let Some(ts) = tv.as_str() {
                        if !ts.is_empty() {
                            pub_tags.push(ts.to_string());
                        }
                    }
                }
            }
            if pub_tags.is_empty() {
                continue;
            }
            let (xy, bounds) = if let Some(EvalVal::LinePath { start, end }) = op.fields.get("path") {
                let p1 = op.transform.apply_xy(start.0, start.1);
                let p2 = op.transform.apply_xy(end.0, end.1);
                (
                    ((p1.0 + p2.0) * 0.5, (p1.1 + p2.1) * 0.5),
                    Some((p1.0.min(p2.0), p1.0.max(p2.0), p1.1.min(p2.1), p1.1.max(p2.1))),
                )
            } else {
                let cont_opt = op
                    .fields
                    .get("boundary")
                    .or_else(|| op.fields.get("contour"))
                    .and_then(EvalVal::as_str)
                    .and_then(|n| prog.contours.get(n));
                let (cxy, bnds) = cont_opt
                    .map(|c| contour_center_and_bounds_xy(c, &op.transform))
                    .unwrap_or((None, None));
                let pt_xy = cxy.or_else(|| crate::validator::resolve_op_points(op, prog).first().copied());
                (pt_xy.unwrap_or((0.0, 0.0)), bnds)
            };
            for tag in pub_tags {
                published.insert(
                    tag,
                    PublishedDatumGeom {
                        src_rot: setup_rot,
                        cx: xy.0,
                        cy: xy.1,
                        bounds,
                    },
                );
            }
        }
    }
}

fn cad_contour_bounds(c: &CadContour2D) -> Option<(f64, f64, f64, f64)> {
    match c {
        CadContour2D::Rect { cx, cy, w, h, .. } => {
            Some((cx - w * 0.5, cx + w * 0.5, cy - h * 0.5, cy + h * 0.5))
        }
        CadContour2D::Circle { cx, cy, dia } => {
            let r = dia * 0.5;
            Some((cx - r, cx + r, cy - r, cy + r))
        }
        CadContour2D::Polygon { pts } => {
            if pts.is_empty() {
                return None;
            }
            let min_x = pts.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
            let max_x = pts.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max);
            let min_y = pts.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
            let max_y = pts.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max);
            Some((min_x, max_x, min_y, max_y))
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn build_mill_referencing_plan(
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
    sm: &SetupMotion,
    segments: &[SimSegment],
    stock_min: [f64; 3],
    stock_max: [f64; 3],
    jaw_top_z: Option<f64>,
    parallels_top_z: Option<f64>,
    workholding_type: Option<&str>,
    inherited_outer: Option<&CadContour2D>,
    vise_stop_x_mm: Option<f64>,
    subplate: Option<&SimSubplate>,
    soft_jaw_contour: Option<&CadContour2D>,
    soft_jaw_depth_mm: Option<f64>,
    handoff_info: Option<&SetupHandoffInfo>,
    locate_mv_meta: Option<&serde_json::Value>,
    published_datums: &HashMap<String, PublishedDatumGeom>,
    setup_rot: crate::motion::Mat3i,
) -> SetupReferencingPlan {
    // Check if setup declares locate_datum / datum_pickup
    let locate_op = exp_setup.steps.iter().find_map(|st| {
        st.ops
            .iter()
            .find(|op| matches!(op.kind.as_str(), "locate_datum" | "datum_pickup"))
    });

    let work_offset = locate_mv_meta
        .and_then(|m| m["work_offset"].as_str())
        .filter(|s| !s.is_empty())
        .or_else(|| {
            locate_op.and_then(|op| {
                op.fields
                    .get("work_offset")
                    .and_then(EvalVal::as_str)
                    .filter(|s| !s.is_empty())
            })
        })
        .or_else(|| handoff_info.map(|h| h.work_offset.as_str()).filter(|s| !s.is_empty()))
        .unwrap_or(&sm.work_offset)
        .to_string();

    let stock_w = r3(stock_max[0] - stock_min[0]);
    let stock_d = r3(stock_max[1] - stock_min[1]);
    let stock_h = r3(stock_max[2] - stock_min[2]);
    let z_top = r3(stock_max[2]);
    let outer_bnds = soft_jaw_contour
        .and_then(cad_contour_bounds)
        .or_else(|| inherited_outer.and_then(cad_contour_bounds));

    // =========================================================================
    // PATH 1: No locate_datum / datum_pickup (Op 1 or pure fixture setup)
    // =========================================================================
    if locate_op.is_none() && locate_mv_meta.is_none() {
        let datum_frame = crate::datum_frame::resolve_mill3_xy_datum(prog, exp_setup);
        let is_fixture_wh = matches!(workholding_type, Some("soft_jaws" | "dowel_subplate"));
        let pickup_mode = if is_fixture_wh {
            "fixture".to_string()
        } else if datum_frame.is_rough_visual() {
            "rough_visual".to_string()
        } else if datum_frame.is_corner() {
            "corner_datum".to_string()
        } else {
            "setup_datum".to_string()
        };
        let x_zero = exp_setup
            .datum
            .get("x_zero")
            .and_then(EvalVal::as_str)
            .map(|s| s.to_ascii_lowercase())
            .unwrap_or_else(|| datum_frame.x_zero.canonical_str().to_string());
        let y_zero = exp_setup
            .datum
            .get("y_zero")
            .and_then(EvalVal::as_str)
            .map(|s| s.to_ascii_lowercase())
            .unwrap_or_else(|| datum_frame.y_zero.canonical_str().to_string());
        let z_zero = exp_setup
            .datum
            .get("z_zero")
            .or_else(|| exp_setup.datum.get("z0"))
            .and_then(EvalVal::as_str)
            .unwrap_or("stock_top")
            .to_ascii_lowercase();
        let stock_x_mid = r3((stock_min[0] + stock_max[0]) * 0.5);
        let stock_y_mid = r3((stock_min[1] + stock_max[1]) * 0.5);

        let z_ref = if z_zero.contains("finished") || z_zero == "top_of_part" {
            0.0
        } else {
            z_top
        };

        let mut axes = Vec::with_capacity(4);

        // 1. ROT axis
        let rot_axis = match workholding_type {
            Some("soft_jaws") => {
                let (rx0, rx1, _, ry1) =
                    outer_bnds.unwrap_or((stock_min[0], stock_max[0], stock_min[1], stock_max[1]));
                AxisReference {
                    axis: "rot".into(),
                    label: "Rotation (θ)".into(),
                    chip: "Soft Jaws".into(),
                    phase: "pre_cut".into(),
                    method: "soft_jaw_pocket".into(),
                    owner: "fixture".into(),
                    summary: "Workpiece seated in machined soft-jaw pocket (θ locked)".into(),
                    formula: Some(format!("Machined soft-jaw pocket · Y = {} rear wall", fmt_signed3(ry1))),
                    check_span_mm: Some(r3(rx1 - rx0)),
                    check_tol_mm: None,
                    check_note: None,
                    datum_tags: Vec::new(),
                    touch_points: Vec::new(),
                    span_line: None,
                    midpoint: None,
                    highlight_edge: Some([[r3(rx0), r3(ry1), 0.0], [r3(rx1), r3(ry1), 0.0]]),
                    highlight_plane_z: None,
                    active_from_segment: 0,
                }
            }
            Some("dowel_subplate") => {
                let (edge, span, formula, summary, tps) = if let Some(sp) = subplate {
                    if sp.pins.len() >= 2 {
                        let p0 = &sp.pins[0];
                        let p1 = &sp.pins[1];
                        let d = r3((p1.x - p0.x).hypot(p1.y - p0.y));
                        let e = [[r3(p0.x), r3(p0.y), r3(p0.z_top)], [r3(p1.x), r3(p1.y), r3(p1.z_top)]];
                        (
                            Some(e),
                            Some(d),
                            Some(format!(
                                "{} ({:.3}, {:.3}) -> {} ({:.3}, {:.3}) · span {:.3}mm",
                                p0.name, r3(p0.x), r3(p0.y), p1.name, r3(p1.x), r3(p1.y), d
                            )),
                            format!(
                                "Subplate dowel pins {} & {} lock rotation (span {:.3}mm)",
                                p0.name, p1.name, d
                            ),
                            vec![
                                TouchPointRef {
                                    index: 1,
                                    label: format!("{} ({:.2}, {:.2})", p0.name, p0.x, p0.y),
                                    xyz: [r3(p0.x), r3(p0.y), r3(p0.z_top)],
                                    normal: [0.0, 0.0, 1.0],
                                },
                                TouchPointRef {
                                    index: 2,
                                    label: format!("{} ({:.2}, {:.2})", p1.name, p1.x, p1.y),
                                    xyz: [r3(p1.x), r3(p1.y), r3(p1.z_top)],
                                    normal: [0.0, 0.0, 1.0],
                                },
                            ],
                        )
                    } else {
                        (
                            None,
                            None,
                            None,
                            "Subplate dowel pins lock part rotation (θ)".to_string(),
                            Vec::new(),
                        )
                    }
                } else {
                    (
                        None,
                        None,
                        None,
                        "Subplate dowel pins lock part rotation (θ)".to_string(),
                        Vec::new(),
                    )
                };
                AxisReference {
                    axis: "rot".into(),
                    label: "Rotation (θ)".into(),
                    chip: "Dowel Pins".into(),
                    phase: "pre_cut".into(),
                    method: "dowel_pins".into(),
                    owner: "fixture".into(),
                    summary,
                    formula,
                    check_span_mm: span,
                    check_tol_mm: None,
                    check_note: None,
                    datum_tags: Vec::new(),
                    touch_points: tps,
                    span_line: edge,
                    midpoint: None,
                    highlight_edge: edge,
                    highlight_plane_z: None,
                    active_from_segment: 0,
                }
            }
            Some("vise") | None => {
                let (rx0, rx1, _, ry1) =
                    outer_bnds.unwrap_or((stock_min[0], stock_max[0], stock_min[1], stock_max[1]));
                let edge_z = if stock_min[2] <= 0.0 && stock_max[2] >= 0.0 {
                    0.0
                } else {
                    z_top
                };
                AxisReference {
                    axis: "rot".into(),
                    label: "Rotation (θ)".into(),
                    chip: "Fixed Jaw".into(),
                    phase: "pre_cut".into(),
                    method: "fixed_jaw".into(),
                    owner: "fixture".into(),
                    summary: "Stock +Y rear face seated flat against fixed vise jaw".into(),
                    formula: Some(format!("Y = {} rear wall ∥ machine X-axis", fmt_signed3(ry1))),
                    check_span_mm: Some(r3(rx1 - rx0)),
                    check_tol_mm: None,
                    check_note: None,
                    datum_tags: Vec::new(),
                    touch_points: Vec::new(),
                    span_line: None,
                    midpoint: None,
                    highlight_edge: Some([[r3(rx0), r3(ry1), edge_z], [r3(rx1), r3(ry1), edge_z]]),
                    highlight_plane_z: None,
                    active_from_segment: 0,
                }
            }
            _ => {
                let edge_z = if stock_min[2] <= 0.0 && stock_max[2] >= 0.0 {
                    0.0
                } else {
                    z_top
                };
                AxisReference {
                    axis: "rot".into(),
                    label: "Rotation (θ)".into(),
                    chip: "Parallel Align".into(),
                    phase: "pre_cut".into(),
                    method: "fixture_alignment".into(),
                    owner: "operator".into(),
                    summary: "Tram rear stock edge parallel to machine X-axis before clamping".into(),
                    formula: Some(format!("Indicate Y = {} wall ∥ X-axis", fmt_signed3(stock_max[1]))),
                    check_span_mm: Some(stock_w),
                    check_tol_mm: None,
                    check_note: None,
                    datum_tags: Vec::new(),
                    touch_points: Vec::new(),
                    span_line: None,
                    midpoint: None,
                    highlight_edge: Some([
                        [r3(stock_min[0]), r3(stock_max[1]), edge_z],
                        [r3(stock_max[0]), r3(stock_max[1]), edge_z],
                    ]),
                    highlight_plane_z: None,
                    active_from_segment: 0,
                }
            }
        };
        axes.push(rot_axis);

        // 2. Z axis
        let z_axis = if let Some(pz) = parallels_top_z.filter(|z| *z < -1e-3) {
            let h = r3(pz.abs());
            let dim_x = r3(stock_max[0] + 4.0);
            AxisReference {
                axis: "z".into(),
                label: "Z0 (Height)".into(),
                chip: format!("Parallels +{}", fmt_compact_num(h)),
                phase: "pre_cut".into(),
                method: "parallels".into(),
                owner: "operator".into(),
                summary: format!(
                    "Touch vise parallels top (-{h:.3}mm) and offset +{h:.3}mm -> {work_offset} Z0"
                ),
                formula: Some(format!("Parallels (-{h:.3}) + {h:.3}mm = {work_offset} Z0")),
                check_span_mm: Some(h),
                check_tol_mm: None,
                check_note: Some(format!("Parallels plane at Z = -{h:.3} mm")),
                datum_tags: Vec::new(),
                touch_points: Vec::new(),
                span_line: Some([[dim_x, stock_y_mid, r3(-h)], [dim_x, stock_y_mid, 0.0]]),
                midpoint: None,
                highlight_edge: None,
                highlight_plane_z: Some(r3(-h)),
                active_from_segment: 0,
            }
        } else if workholding_type == Some("soft_jaws") {
            let step_z = r3(stock_min[2]);
            let step_h = r3(step_z.abs());
            let dim_x = r3(stock_max[0] + 4.0);
            let depth_note = soft_jaw_depth_mm.map(|d| format!("Soft-jaw pocket depth {d:.2} mm"));
            AxisReference {
                axis: "z".into(),
                label: "Z0 (Height)".into(),
                chip: "Soft Jaw Floor".into(),
                phase: "pre_cut".into(),
                method: "soft_jaw_pocket".into(),
                owner: "fixture".into(),
                summary: format!(
                    "Workpiece seated on machined soft-jaw floor (Z={step_z:.3}); {work_offset} Z0 = top face"
                ),
                formula: Some(format!("Jaw step ({step_z:.3}) + {step_h:.3}mm = {work_offset} Z0")),
                check_span_mm: (step_h > 1e-3).then_some(step_h),
                check_tol_mm: None,
                check_note: depth_note,
                datum_tags: Vec::new(),
                touch_points: Vec::new(),
                span_line: (step_z < -1e-3)
                    .then_some([[dim_x, stock_y_mid, step_z], [dim_x, stock_y_mid, 0.0]]),
                midpoint: None,
                highlight_edge: None,
                highlight_plane_z: Some(z_ref),
                active_from_segment: 0,
            }
        } else if workholding_type == Some("dowel_subplate") {
            let sp_z = subplate.map(|s| r3(s.z_top)).unwrap_or(r3(stock_min[2]));
            let sp_h = r3(sp_z.abs());
            let dim_x = r3(stock_max[0] + 4.0);
            AxisReference {
                axis: "z".into(),
                label: "Z0 (Height)".into(),
                chip: "Subplate Z".into(),
                phase: "pre_cut".into(),
                method: "dowel_pins".into(),
                owner: "fixture".into(),
                summary: format!(
                    "Workpiece seated on dowel subplate top (Z={sp_z:.3}); {work_offset} Z0 = top face"
                ),
                formula: Some(format!("Subplate ({sp_z:.3}) + {sp_h:.3}mm = {work_offset} Z0")),
                check_span_mm: (sp_h > 1e-3).then_some(sp_h),
                check_tol_mm: None,
                check_note: None,
                datum_tags: Vec::new(),
                touch_points: Vec::new(),
                span_line: (sp_z < -1e-3)
                    .then_some([[dim_x, stock_y_mid, sp_z], [dim_x, stock_y_mid, 0.0]]),
                midpoint: None,
                highlight_edge: None,
                highlight_plane_z: Some(sp_z),
                active_from_segment: 0,
            }
        } else {
            let (method, chip, plane_z, summary) = if z_zero.contains("finished") {
                (
                    "finished_top_face",
                    "Finished Top",
                    0.0,
                    format!("Touch finished top face (Z=0.000) to set {work_offset} Z0"),
                )
            } else if z_zero.contains("bottom") {
                let zb = r3(stock_min[2]);
                (
                    "stock_bottom",
                    "Stock Bottom",
                    zb,
                    format!("Reference stock bottom face (Z={zb:.3}) for {work_offset} Z0"),
                )
            } else {
                (
                    "stock_top",
                    "Stock Top",
                    z_top,
                    format!("Touch top of raw stock (Z={z_top:.3}) to set {work_offset} Z0"),
                )
            };
            AxisReference {
                axis: "z".into(),
                label: "Z0 (Height)".into(),
                chip: chip.into(),
                phase: "pre_cut".into(),
                method: method.into(),
                owner: "operator".into(),
                summary,
                formula: Some(format!("{work_offset} Z0 = {plane_z:.3} mm (stock H = {stock_h:.3} mm)")),
                check_span_mm: Some(stock_h),
                check_tol_mm: None,
                check_note: None,
                datum_tags: Vec::new(),
                touch_points: Vec::new(),
                span_line: None,
                midpoint: None,
                highlight_edge: None,
                highlight_plane_z: Some(plane_z),
                active_from_segment: 0,
            }
        };
        axes.push(z_axis);

        // 3. X axis
        let mut next_tp: u8 = 1;
        let x_axis = if workholding_type == Some("soft_jaws") {
            let (x0, x1, y0, y1) =
                outer_bnds.unwrap_or((stock_min[0], stock_max[0], stock_min[1], stock_max[1]));
            let cx = r3((x0 + x1) * 0.5);
            let cy = r3((y0 + y1) * 0.5);
            AxisReference {
                axis: "x".into(),
                label: "X0 (Length)".into(),
                chip: "Soft Jaws".into(),
                phase: "pre_cut".into(),
                method: "soft_jaw_pocket".into(),
                owner: "fixture".into(),
                summary: format!("Machined soft-jaw pocket locks {work_offset} X0 = {cx:.3}"),
                formula: Some(format!("Soft-jaw X center = {cx:.3} mm (W = {:.3} mm)", r3(x1 - x0))),
                check_span_mm: Some(r3(x1 - x0)),
                check_tol_mm: None,
                check_note: None,
                datum_tags: Vec::new(),
                touch_points: Vec::new(),
                span_line: Some([[r3(x0), cy, z_ref], [r3(x1), cy, z_ref]]),
                midpoint: Some([cx, cy, z_ref]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: 0,
            }
        } else if workholding_type == Some("dowel_subplate") {
            AxisReference {
                axis: "x".into(),
                label: "X0 (Length)".into(),
                chip: "Dowel Pins".into(),
                phase: "pre_cut".into(),
                method: "dowel_pins".into(),
                owner: "fixture".into(),
                summary: format!("Subplate dowel pins establish {work_offset} X0 = 0.000"),
                formula: Some(format!("Fixture pin datum -> {work_offset} X0 = 0.000")),
                check_span_mm: None,
                check_tol_mm: None,
                check_note: None,
                datum_tags: Vec::new(),
                touch_points: Vec::new(),
                span_line: None,
                midpoint: Some([0.0, 0.0, z_ref]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: 0,
            }
        } else if let Some(vsx) = vise_stop_x_mm {
            let vsx = r3(vsx);
            let tp_idx = next_tp;
            next_tp += 1;
            AxisReference {
                axis: "x".into(),
                label: "X0 (Length)".into(),
                chip: "Vise Stop".into(),
                phase: "pre_cut".into(),
                method: "vise_stop".into(),
                owner: "fixture".into(),
                summary: format!("Seat left wall against vise stop (X={vsx:.3}) -> {work_offset} X0"),
                formula: Some(format!("Vise stop ({vsx:.3}) -> {work_offset} X0 = 0.000")),
                check_span_mm: None,
                check_tol_mm: None,
                check_note: None,
                datum_tags: Vec::new(),
                touch_points: vec![TouchPointRef {
                    index: tp_idx,
                    label: format!("X = {vsx:.3}"),
                    xyz: [vsx, stock_y_mid, z_ref],
                    normal: [1.0, 0.0, 0.0],
                }],
                span_line: None,
                midpoint: Some([0.0, stock_y_mid, z_ref]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: 0,
            }
        } else if matches!(x_zero.as_str(), "left_edge" | "left" | "min_x" | "stock_left" | "part_left") {
            let is_part = x_zero == "part_left";
            let x_wall = if is_part { 0.0 } else { r3(stock_min[0]) };
            let tp_idx = next_tp;
            next_tp += 1;
            let (chip, method, summary) = if datum_frame.is_rough_visual() {
                (
                    format!("Rough Visual (±{:.1}mm)", datum_frame.visual_margin_mm),
                    "rough_visual_left".into(),
                    format!(
                        "Rough visual pickup (±{:.1}mm): jog near -X left raw corner -> {work_offset} X0 (no edge finder)",
                        datum_frame.visual_margin_mm
                    ),
                )
            } else if is_part {
                (
                    "Part Left Wall".into(),
                    "part_left".into(),
                    format!("Edge-find/probe finished -X left part wall ({x_wall:.3}) -> {work_offset} X0"),
                )
            } else {
                (
                    "Left Edge".into(),
                    "left_edge".into(),
                    format!("Edge-find -X left stock wall ({x_wall:.3}) -> {work_offset} X0"),
                )
            };
            AxisReference {
                axis: "x".into(),
                label: "X0 (Length)".into(),
                chip,
                phase: "pre_cut".into(),
                method,
                owner: "operator".into(),
                summary,
                formula: Some(format!(
                    "{} ({x_wall:.3}) -> {work_offset} X0",
                    if is_part { "Finished left part wall" } else { "Left stock wall" }
                )),
                check_span_mm: Some(stock_w),
                check_tol_mm: if datum_frame.is_rough_visual() {
                    Some(datum_frame.visual_margin_mm)
                } else {
                    None
                },
                check_note: None,
                datum_tags: Vec::new(),
                touch_points: vec![TouchPointRef {
                    index: tp_idx,
                    label: format!("X = {x_wall:.3}"),
                    xyz: [x_wall, stock_y_mid, z_top],
                    normal: [1.0, 0.0, 0.0],
                }],
                span_line: None,
                midpoint: None,
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: 0,
            }
        } else if matches!(x_zero.as_str(), "right_edge" | "right" | "max_x" | "stock_right" | "part_right") {
            let is_part = x_zero == "part_right";
            let x_wall = if is_part { 0.0 } else { r3(stock_max[0]) };
            let tp_idx = next_tp;
            next_tp += 1;
            let (chip, method, summary) = if datum_frame.is_rough_visual() {
                (
                    format!("Rough Visual (±{:.1}mm)", datum_frame.visual_margin_mm),
                    "rough_visual_right".into(),
                    format!(
                        "Rough visual pickup (±{:.1}mm): jog near +X right raw corner -> {work_offset} X0 (no edge finder)",
                        datum_frame.visual_margin_mm
                    ),
                )
            } else if is_part {
                (
                    "Part Right Wall".into(),
                    "part_right".into(),
                    format!("Edge-find/probe finished +X right part wall ({}) -> {work_offset} X0", fmt_signed3(x_wall)),
                )
            } else {
                (
                    "Right Edge".into(),
                    "right_edge".into(),
                    format!("Edge-find +X right stock wall ({}) -> {work_offset} X0", fmt_signed3(x_wall)),
                )
            };
            AxisReference {
                axis: "x".into(),
                label: "X0 (Length)".into(),
                chip,
                phase: "pre_cut".into(),
                method,
                owner: "operator".into(),
                summary,
                formula: Some(format!(
                    "{} ({}) -> {work_offset} X0",
                    if is_part { "Finished right part wall" } else { "Right stock wall" },
                    fmt_signed3(x_wall)
                )),
                check_span_mm: Some(stock_w),
                check_tol_mm: if datum_frame.is_rough_visual() {
                    Some(datum_frame.visual_margin_mm)
                } else {
                    None
                },
                check_note: None,
                datum_tags: Vec::new(),
                touch_points: vec![TouchPointRef {
                    index: tp_idx,
                    label: format!("X = {}", fmt_signed3(x_wall)),
                    xyz: [x_wall, stock_y_mid, z_top],
                    normal: [-1.0, 0.0, 0.0],
                }],
                span_line: None,
                midpoint: None,
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: 0,
            }
        } else {
            let x_min = r3(stock_min[0]);
            let x_max = r3(stock_max[0]);
            let x_mid = r3((x_min + x_max) * 0.5);
            let tp1 = next_tp;
            let tp2 = next_tp + 1;
            next_tp += 2;
            AxisReference {
                axis: "x".into(),
                label: "X0 (Length)".into(),
                chip: "Stock Center".into(),
                phase: "pre_cut".into(),
                method: "stock_center".into(),
                owner: "operator".into(),
                summary: format!(
                    "Edge-find -X ({x_min:.3}) & +X ({}) stock walls -> midpoint {work_offset} X0",
                    fmt_signed3(x_max)
                ),
                formula: Some(format!(
                    "({} + {}) / 2 = {x_mid:.3}",
                    fmt_signed3(x_min),
                    fmt_signed3(x_max)
                )),
                check_span_mm: Some(stock_w),
                check_tol_mm: None,
                check_note: Some(format!("Raw stock X length = {stock_w:.3} mm (tip radius cancels)")),
                datum_tags: Vec::new(),
                touch_points: vec![
                    TouchPointRef {
                        index: tp1,
                        label: format!("X = {x_min:.3}"),
                        xyz: [x_min, stock_y_mid, z_top],
                        normal: [1.0, 0.0, 0.0],
                    },
                    TouchPointRef {
                        index: tp2,
                        label: format!("X = {}", fmt_signed3(x_max)),
                        xyz: [x_max, stock_y_mid, z_top],
                        normal: [-1.0, 0.0, 0.0],
                    },
                ],
                span_line: Some([[x_min, stock_y_mid, z_top], [x_max, stock_y_mid, z_top]]),
                midpoint: Some([x_mid, stock_y_mid, z_top]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: 0,
            }
        };
        axes.push(x_axis);

        // 4. Y axis
        let y_axis = if workholding_type == Some("soft_jaws") {
            let (x0, x1, y0, y1) =
                outer_bnds.unwrap_or((stock_min[0], stock_max[0], stock_min[1], stock_max[1]));
            let cx = r3((x0 + x1) * 0.5);
            let cy = r3((y0 + y1) * 0.5);
            AxisReference {
                axis: "y".into(),
                label: "Y0 (Width)".into(),
                chip: "Soft Jaws".into(),
                phase: "pre_cut".into(),
                method: "soft_jaw_pocket".into(),
                owner: "fixture".into(),
                summary: format!("Machined soft-jaw pocket locks {work_offset} Y0 = {cy:.3}"),
                formula: Some(format!("Soft-jaw Y center = {cy:.3} mm (D = {:.3} mm)", r3(y1 - y0))),
                check_span_mm: Some(r3(y1 - y0)),
                check_tol_mm: None,
                check_note: None,
                datum_tags: Vec::new(),
                touch_points: Vec::new(),
                span_line: Some([[cx, r3(y1), z_ref], [cx, r3(y0), z_ref]]),
                midpoint: Some([cx, cy, z_ref]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: 0,
            }
        } else if workholding_type == Some("dowel_subplate") {
            AxisReference {
                axis: "y".into(),
                label: "Y0 (Width)".into(),
                chip: "Dowel Pins".into(),
                phase: "pre_cut".into(),
                method: "dowel_pins".into(),
                owner: "fixture".into(),
                summary: format!("Subplate dowel pins establish {work_offset} Y0 = 0.000"),
                formula: Some(format!("Fixture pin datum -> {work_offset} Y0 = 0.000")),
                check_span_mm: None,
                check_tol_mm: None,
                check_note: None,
                datum_tags: Vec::new(),
                touch_points: Vec::new(),
                span_line: None,
                midpoint: Some([0.0, 0.0, z_ref]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: 0,
            }
        } else if matches!(y_zero.as_str(), "rear_jaw" | "fixed_jaw" | "back_edge" | "max_y" | "stock_rear" | "part_rear") {
            let is_part = y_zero == "part_rear";
            let y_wall = if is_part { 0.0 } else { r3(stock_max[1]) };
            let (chip, method, summary) = if datum_frame.is_rough_visual() {
                (
                    format!("Rough Visual (±{:.1}mm)", datum_frame.visual_margin_mm),
                    "rough_visual_rear".into(),
                    format!(
                        "Rough visual pickup (±{:.1}mm): jog near +Y rear raw corner -> {work_offset} Y0 (no edge finder)",
                        datum_frame.visual_margin_mm
                    ),
                )
            } else if is_part {
                (
                    "Part Rear Wall".into(),
                    "part_rear".into(),
                    format!("Edge-find/probe finished +Y rear part wall ({}) -> {work_offset} Y0", fmt_signed3(y_wall)),
                )
            } else {
                (
                    "Rear Jaw".into(),
                    "fixed_jaw".into(),
                    format!("Edge-find +Y rear wall / fixed jaw ({}) -> {work_offset} Y0", fmt_signed3(y_wall)),
                )
            };
            AxisReference {
                axis: "y".into(),
                label: "Y0 (Width)".into(),
                chip,
                phase: "pre_cut".into(),
                method,
                owner: "operator".into(),
                summary,
                formula: Some(format!(
                    "{} ({}) -> {work_offset} Y0",
                    if is_part { "Finished rear part wall" } else { "Fixed jaw (+Y wall)" },
                    fmt_signed3(y_wall)
                )),
                check_span_mm: Some(stock_d),
                check_tol_mm: if datum_frame.is_rough_visual() {
                    Some(datum_frame.visual_margin_mm)
                } else {
                    None
                },
                check_note: None,
                datum_tags: Vec::new(),
                touch_points: vec![TouchPointRef {
                    index: next_tp,
                    label: format!("Y = {}", fmt_signed3(y_wall)),
                    xyz: [stock_x_mid, y_wall, z_top],
                    normal: [0.0, -1.0, 0.0],
                }],
                span_line: None,
                midpoint: None,
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: 0,
            }
        } else if matches!(y_zero.as_str(), "front_edge" | "front" | "min_y" | "stock_front" | "part_front") {
            let is_part = y_zero == "part_front";
            let y_wall = if is_part { 0.0 } else { r3(stock_min[1]) };
            let (chip, method, summary) = if datum_frame.is_rough_visual() {
                (
                    format!("Rough Visual (±{:.1}mm)", datum_frame.visual_margin_mm),
                    "rough_visual_front".into(),
                    format!(
                        "Rough visual pickup (±{:.1}mm): jog near -Y front raw corner -> {work_offset} Y0 (no edge finder)",
                        datum_frame.visual_margin_mm
                    ),
                )
            } else if is_part {
                (
                    "Part Front Wall".into(),
                    "part_front".into(),
                    format!("Edge-find/probe finished -Y front part wall ({y_wall:.3}) -> {work_offset} Y0"),
                )
            } else {
                (
                    "Front Edge".into(),
                    "front_edge".into(),
                    format!("Edge-find -Y front stock wall ({y_wall:.3}) -> {work_offset} Y0"),
                )
            };
            AxisReference {
                axis: "y".into(),
                label: "Y0 (Width)".into(),
                chip,
                phase: "pre_cut".into(),
                method,
                owner: "operator".into(),
                summary,
                formula: Some(format!(
                    "{} ({y_wall:.3}) -> {work_offset} Y0",
                    if is_part { "Finished front part wall" } else { "Front stock wall" }
                )),
                check_span_mm: Some(stock_d),
                check_tol_mm: if datum_frame.is_rough_visual() {
                    Some(datum_frame.visual_margin_mm)
                } else {
                    None
                },
                check_note: None,
                datum_tags: Vec::new(),
                touch_points: vec![TouchPointRef {
                    index: next_tp,
                    label: format!("Y = {y_wall:.3}"),
                    xyz: [stock_x_mid, y_wall, z_top],
                    normal: [0.0, 1.0, 0.0],
                }],
                span_line: None,
                midpoint: None,
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: 0,
            }
        } else {
            let y_min = r3(stock_min[1]);
            let y_max = r3(stock_max[1]);
            let y_mid = r3((y_min + y_max) * 0.5);
            let tp3 = next_tp;
            let tp4 = next_tp + 1;
            AxisReference {
                axis: "y".into(),
                label: "Y0 (Width)".into(),
                chip: "Stock Center".into(),
                phase: "pre_cut".into(),
                method: "stock_center".into(),
                owner: "operator".into(),
                summary: format!(
                    "Edge-find +Y ({}) & -Y ({y_min:.3}) stock walls -> midpoint {work_offset} Y0",
                    fmt_signed3(y_max)
                ),
                formula: Some(format!(
                    "({} + {}) / 2 = {y_mid:.3}",
                    fmt_signed3(y_max),
                    fmt_signed3(y_min)
                )),
                check_span_mm: Some(stock_d),
                check_tol_mm: None,
                check_note: Some(format!("Raw stock Y width = {stock_d:.3} mm (tip radius cancels)")),
                datum_tags: Vec::new(),
                touch_points: vec![
                    TouchPointRef {
                        index: tp3,
                        label: format!("Y = {}", fmt_signed3(y_max)),
                        xyz: [stock_x_mid, y_max, z_top],
                        normal: [0.0, -1.0, 0.0],
                    },
                    TouchPointRef {
                        index: tp4,
                        label: format!("Y = {y_min:.3}"),
                        xyz: [stock_x_mid, y_min, z_top],
                        normal: [0.0, 1.0, 0.0],
                    },
                ],
                span_line: Some([[stock_x_mid, y_max, z_top], [stock_x_mid, y_min, z_top]]),
                midpoint: Some([stock_x_mid, y_mid, z_top]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: 0,
            }
        };
        axes.push(y_axis);

        return SetupReferencingPlan {
            work_offset,
            pickup_mode,
            has_preliminary_cut: false,
            preliminary_cut_label: None,
            locate_at_segment: None,
            pre_cut_xy_note: None,
            axes,
        };
    }

    // =========================================================================
    // PATH 2: Setup WITH locate_datum / datum_pickup
    // =========================================================================
    let locate_at_segment = segments.iter().position(|s| {
        matches!(s.op_kind.as_str(), "locate_datum" | "datum_pickup")
            && matches!(s.kind.as_str(), "pause" | "probe")
    });
    let prelim_seg = locate_at_segment.and_then(|loc_idx| {
        segments[..loc_idx].iter().find(|s| {
            matches!(
                s.kind.as_str(),
                "cut" | "arc_cw" | "arc_ccw" | "drill" | "helix"
            ) || s.op_kind == "face_mill"
        })
    });
    let has_preliminary_cut = prelim_seg.is_some();
    let preliminary_cut_label = prelim_seg.map(|s| s.step_title.clone());
    let pre_cut_xy_note = if has_preliminary_cut {
        Some("Rough-centered on stock for preliminary cut; precision XY locked after facing.".to_string())
    } else {
        None
    };

    let pickup_mode = locate_mv_meta
        .and_then(|m| m["mode"].as_str())
        .or_else(|| handoff_info.map(|h| h.mode.as_str()))
        .unwrap_or("manual")
        .to_string();

    let mode_owner = match pickup_mode.as_str() {
        "probe" => "machine_probe",
        "guided_macro" => "guided_macro",
        "fixture" => "fixture",
        _ => "operator",
    };
    let owner_for = |method: &str| -> String {
        if matches!(
            method,
            "fixed_jaw" | "soft_jaw_pocket" | "dowel_pins" | "vise_stop"
        ) {
            "fixture".to_string()
        } else {
            mode_owner.to_string()
        }
    };

    // Coordinate transform from previous setups' datum frames into this setup's frame
    let cur_rot_inv = crate::motion::mat3i_transpose(setup_rot);
    let map_datum_pt = |src_rot: crate::motion::Mat3i, px: f64, py: f64| -> (f64, f64) {
        let rel = crate::motion::mat3i_mul(cur_rot_inv, src_rot);
        let v = crate::motion::mat3i_apply_f64(rel, [px, py, 0.0]);
        (v[0], v[1])
    };
    let map_datum_center = |tag: &str| -> Option<(f64, f64)> {
        if tag.is_empty() {
            return None;
        }
        let d = published_datums.get(tag)?;
        Some(map_datum_pt(d.src_rot, d.cx, d.cy))
    };
    let map_datum_bounds = |tag: &str| -> Option<(f64, f64, f64, f64)> {
        if tag.is_empty() {
            return None;
        }
        let d = published_datums.get(tag)?;
        let (x0, x1, y0, y1) = d.bounds?;
        let corners = [
            map_datum_pt(d.src_rot, x0, y0),
            map_datum_pt(d.src_rot, x1, y0),
            map_datum_pt(d.src_rot, x1, y1),
            map_datum_pt(d.src_rot, x0, y1),
        ];
        let min_x = corners.iter().map(|c| c.0).fold(f64::INFINITY, f64::min);
        let max_x = corners.iter().map(|c| c.0).fold(f64::NEG_INFINITY, f64::max);
        let min_y = corners.iter().map(|c| c.1).fold(f64::INFINITY, f64::min);
        let max_y = corners.iter().map(|c| c.1).fold(f64::NEG_INFINITY, f64::max);
        Some((min_x, max_x, min_y, max_y))
    };

    // Extract structured kwargs from locate_op (if locate_datum) or fallback to locate_mv_meta
    let is_locate_datum = locate_op.is_some_and(|op| op.kind == "locate_datum");
    let (xy_kind, xy_kw) = if is_locate_datum {
        match locate_op.and_then(|op| op.fields.get("xy")) {
            Some(EvalVal::Call { name, kwargs, .. }) => (name.as_str().to_string(), Some(kwargs)),
            Some(v) => (v.as_str().unwrap_or("bore").to_string(), None),
            None => (
                locate_mv_meta
                    .and_then(|m| m["xy_kind"].as_str())
                    .unwrap_or("bore")
                    .to_string(),
                None,
            ),
        }
    } else {
        let fk = locate_op
            .and_then(|op| op.fields.get("feature").and_then(EvalVal::as_str))
            .or_else(|| locate_mv_meta.and_then(|m| m["xy_kind"].as_str()))
            .unwrap_or("bore");
        (fk.to_string(), None)
    };

    let (rot_kind, rot_kw) = if is_locate_datum {
        match locate_op.and_then(|op| op.fields.get("rotation")) {
            Some(EvalVal::Call { name, kwargs, .. }) => (name.as_str().to_string(), Some(kwargs)),
            Some(v) => (v.as_str().unwrap_or("fixed_jaw").to_string(), None),
            None => (
                locate_mv_meta
                    .and_then(|m| m["rot_kind"].as_str())
                    .unwrap_or("fixed_jaw")
                    .to_string(),
                None,
            ),
        }
    } else {
        let rk = locate_mv_meta
            .and_then(|m| m["rot_kind"].as_str())
            .filter(|s| !s.is_empty())
            .unwrap_or(match workholding_type {
                Some("soft_jaws") => "soft_jaw_pocket",
                Some("dowel_subplate") => "dowel_pins",
                _ => "fixed_jaw",
            });
        (rk.to_string(), None)
    };

    let (z_kind, z_kw) = if is_locate_datum {
        match locate_op.and_then(|op| op.fields.get("z")) {
            Some(EvalVal::Call { name, kwargs, .. }) => (name.as_str().to_string(), Some(kwargs)),
            Some(v) => (v.as_str().unwrap_or("fresh_faced_top").to_string(), None),
            None => (
                locate_mv_meta
                    .and_then(|m| m["z_kind"].as_str())
                    .unwrap_or("fresh_faced_top")
                    .to_string(),
                None,
            ),
        }
    } else {
        let zk = locate_mv_meta
            .and_then(|m| m["z_kind"].as_str())
            .filter(|s| !s.is_empty())
            .unwrap_or(if parallels_top_z.is_some() {
                "parallels"
            } else {
                "top_face"
            });
        (zk.to_string(), None)
    };

    let xy_datum = xy_kw
        .and_then(|kw| {
            kw.get("datum")
                .or_else(|| kw.get("x_datum"))
                .or_else(|| kw.get("datum_a"))
                .or_else(|| kw.get("contour"))
                .and_then(EvalVal::as_str)
        })
        .or_else(|| locate_op.and_then(|op| op.fields.get("from_datum").and_then(EvalVal::as_str)))
        .or_else(|| locate_mv_meta.and_then(|m| m["from_datum"].as_str()))
        .unwrap_or("")
        .to_string();
    let datum_b = xy_kw
        .and_then(|kw| kw.get("datum_b").and_then(EvalVal::as_str))
        .or_else(|| rot_kw.and_then(|kw| kw.get("datum_b").and_then(EvalVal::as_str)))
        .or_else(|| locate_mv_meta.and_then(|m| m["datum_b"].as_str()))
        .unwrap_or("")
        .to_string();
    let rot_datum = rot_kw
        .and_then(|kw| {
            kw.get("datum")
                .or_else(|| kw.get("datum_a"))
                .or_else(|| kw.get("contour"))
                .and_then(EvalVal::as_str)
        })
        .unwrap_or("")
        .to_string();
    let y_datum = xy_kw
        .and_then(|kw| kw.get("y_datum").and_then(EvalVal::as_str))
        .filter(|s| !s.is_empty())
        .or_else(|| locate_mv_meta.and_then(|m| m["y_datum"].as_str()).filter(|s| !s.is_empty()))
        .unwrap_or(if !rot_datum.is_empty() {
            rot_datum.as_str()
        } else {
            "fixed_jaw"
        })
        .to_string();

    let xy_tol = xy_kw
        .and_then(|kw| q_val(kw.get("tol"), &[Dimension::Length]))
        .map(r3);
    let g68_active = locate_mv_meta
        .and_then(|m| m["g68_active"].as_bool())
        .unwrap_or(false);
    let origin_mode = xy_kw
        .and_then(|kw| kw.get("origin").and_then(EvalVal::as_str))
        .or_else(|| locate_mv_meta.and_then(|m| m["origin_mode"].as_str()))
        .unwrap_or("midpoint")
        .to_string();
    let end_side = xy_kw
        .and_then(|kw| kw.get("side").and_then(EvalVal::as_str))
        .or_else(|| locate_mv_meta.and_then(|m| m["end_side"].as_str()))
        .unwrap_or(if xy_kind == "right_wall" { "right" } else { "left" })
        .to_string();

    let meta_f = |k: &str, def: f64| -> f64 {
        locate_mv_meta
            .and_then(|m| m[k].as_f64())
            .unwrap_or(def)
    };
    let bounds_a = map_datum_bounds(&xy_datum);
    let bounds_b = map_datum_bounds(&datum_b);
    let center_a = map_datum_center(&xy_datum);
    let center_b = map_datum_center(&datum_b);

    let xy_phase = if has_preliminary_cut {
        "post_cut".to_string()
    } else {
        "pre_cut".to_string()
    };
    let xy_active_seg = if has_preliminary_cut {
        locate_at_segment.unwrap_or(0)
    } else {
        0
    };

    let mut axes = Vec::with_capacity(4);

    // -------------------------------------------------------------------------
    // 1. ROT axis
    // -------------------------------------------------------------------------
    let rot_is_fixture = matches!(
        rot_kind.as_str(),
        "fixed_jaw" | "soft_jaw_pocket" | "dowel_pins"
    );
    let rot_phase = if rot_is_fixture {
        if has_preliminary_cut { "both" } else { "pre_cut" }
    } else if has_preliminary_cut {
        "post_cut"
    } else {
        "pre_cut"
    };
    let rot_active_seg = if rot_phase == "post_cut" {
        locate_at_segment.unwrap_or(0)
    } else {
        0
    };
    let mut rot_tags = Vec::new();
    if !rot_datum.is_empty() {
        rot_tags.push(rot_datum.clone());
    }

    let rot_axis = match rot_kind.as_str() {
        "fixed_jaw" => {
            let (rx0, rx1, _, ry1) = map_datum_bounds(&rot_datum)
                .or(outer_bnds)
                .unwrap_or((stock_min[0], stock_max[0], stock_min[1], stock_max[1]));
            let edge_z = r3(jaw_top_z.unwrap_or(0.0));
            let wall_lbl = if !rot_datum.is_empty() {
                rot_datum.as_str()
            } else {
                "Finished rear wall"
            };
            AxisReference {
                axis: "rot".into(),
                label: "Rotation (θ)".into(),
                chip: "Fixed Jaw".into(),
                phase: rot_phase.into(),
                method: "fixed_jaw".into(),
                owner: "fixture".into(),
                summary: format!("{wall_lbl} seated flat against fixed vise jaw (Z-rotation locked)"),
                formula: Some(format!("Y = {} wall ∥ machine X-axis", fmt_signed3(ry1))),
                check_span_mm: Some(r3(rx1 - rx0)),
                check_tol_mm: None,
                check_note: None,
                datum_tags: rot_tags,
                touch_points: Vec::new(),
                span_line: None,
                midpoint: None,
                highlight_edge: Some([[r3(rx0), r3(ry1), edge_z], [r3(rx1), r3(ry1), edge_z]]),
                highlight_plane_z: None,
                active_from_segment: rot_active_seg,
            }
        }
        "soft_jaw_pocket" => {
            let (rx0, rx1, _, ry1) =
                outer_bnds.unwrap_or((stock_min[0], stock_max[0], stock_min[1], stock_max[1]));
            AxisReference {
                axis: "rot".into(),
                label: "Rotation (θ)".into(),
                chip: "Soft Jaws".into(),
                phase: rot_phase.into(),
                method: "soft_jaw_pocket".into(),
                owner: "fixture".into(),
                summary: "Workpiece seated flush inside machined soft-jaw pocket (θ locked)".into(),
                formula: Some(format!("Machined soft-jaw pocket · Y = {} wall", fmt_signed3(ry1))),
                check_span_mm: Some(r3(rx1 - rx0)),
                check_tol_mm: None,
                check_note: None,
                datum_tags: rot_tags,
                touch_points: Vec::new(),
                span_line: None,
                midpoint: None,
                highlight_edge: Some([[r3(rx0), r3(ry1), 0.0], [r3(rx1), r3(ry1), 0.0]]),
                highlight_plane_z: None,
                active_from_segment: rot_active_seg,
            }
        }
        "dowel_pins" => {
            let (edge, span) = if let Some(sp) = subplate {
                if sp.pins.len() >= 2 {
                    let p0 = &sp.pins[0];
                    let p1 = &sp.pins[1];
                    (
                        Some([[r3(p0.x), r3(p0.y), r3(p0.z_top)], [r3(p1.x), r3(p1.y), r3(p1.z_top)]]),
                        Some(r3((p1.x - p0.x).hypot(p1.y - p0.y))),
                    )
                } else {
                    (None, None)
                }
            } else {
                (None, None)
            };
            AxisReference {
                axis: "rot".into(),
                label: "Rotation (θ)".into(),
                chip: "Dowel Pins".into(),
                phase: rot_phase.into(),
                method: "dowel_pins".into(),
                owner: "fixture".into(),
                summary: "Workpiece located flush on subplate dowel pins (θ locked)".into(),
                formula: span.map(|s| format!("Subplate dowel pin span = {s:.3} mm")),
                check_span_mm: span,
                check_tol_mm: None,
                check_note: None,
                datum_tags: rot_tags,
                touch_points: Vec::new(),
                span_line: edge,
                midpoint: None,
                highlight_edge: edge,
                highlight_plane_z: None,
                active_from_segment: rot_active_seg,
            }
        }
        "two_bores" | "two_bosses" | "two_features" => {
            let (ax, ay) = center_a.unwrap_or((meta_f("datum_x", -stock_w * 0.25), meta_f("datum_y", 0.0)));
            let (bx, by) = center_b.unwrap_or((meta_f("datum_x2", stock_w * 0.25), meta_f("datum_y2", 0.0)));
            let span = r3((bx - ax).hypot(by - ay));
            let mut tags = Vec::new();
            if !xy_datum.is_empty() {
                tags.push(xy_datum.clone());
            }
            if !datum_b.is_empty() && datum_b != xy_datum {
                tags.push(datum_b.clone());
            }
            let edge = [[r3(ax), r3(ay), 0.0], [r3(bx), r3(by), 0.0]];
            AxisReference {
                axis: "rot".into(),
                label: "Rotation (θ)".into(),
                chip: if g68_active { "G68 2-Feat".into() } else { "2-Feature θ".into() },
                phase: rot_phase.into(),
                method: rot_kind.clone(),
                owner: owner_for(&rot_kind),
                summary: format!(
                    "Align X-axis angle across {} -> {} (span {span:.3}mm){}",
                    if xy_datum.is_empty() { "Feature A" } else { &xy_datum },
                    if datum_b.is_empty() { "Feature B" } else { &datum_b },
                    if g68_active { " via G68" } else { "" }
                ),
                formula: Some(format!(
                    "ATAN2(dY, dX) across {span:.3} mm{}",
                    if g68_active { " -> G68" } else { "" }
                )),
                check_span_mm: Some(span),
                check_tol_mm: xy_tol,
                check_note: None,
                datum_tags: tags,
                touch_points: Vec::new(),
                span_line: Some(edge),
                midpoint: None,
                highlight_edge: Some(edge),
                highlight_plane_z: None,
                active_from_segment: rot_active_seg,
            }
        }
        "edge_two_point" | "slot_angle" => {
            let (x0, x1, ey) = if let Some((bx0, bx1, by0, by1)) = map_datum_bounds(&rot_datum) {
                let y = if rot_kind == "slot_angle" {
                    (by0 + by1) * 0.5
                } else if by1.abs() >= by0.abs() {
                    by1
                } else {
                    by0
                };
                (bx0, bx1, y)
            } else {
                let half_s = meta_f("edge_span", (stock_w * 0.6).max(60.0)) * 0.5;
                let y = if rot_kind == "slot_angle" {
                    meta_f("datum_y", 0.0)
                } else {
                    meta_f("edge_y", stock_min[1])
                };
                (-half_s, half_s, y)
            };
            let span = r3((x1 - x0).abs());
            let edge = [[r3(x0), r3(ey), 0.0], [r3(x1), r3(ey), 0.0]];
            AxisReference {
                axis: "rot".into(),
                label: "Rotation (θ)".into(),
                chip: if g68_active {
                    "G68 2-Pt".into()
                } else if rot_kind == "slot_angle" {
                    "Slot Wall".into()
                } else {
                    "Tram Edge".into()
                },
                phase: rot_phase.into(),
                method: rot_kind.clone(),
                owner: owner_for(&rot_kind),
                summary: format!(
                    "{} {} parallel to X-axis (span {span:.1}mm){}",
                    if g68_active { "2-point probe" } else { "Tram" },
                    if rot_datum.is_empty() { "datum wall" } else { &rot_datum },
                    if g68_active { " -> G68" } else { "" }
                ),
                formula: Some(format!(
                    "2-pt angle at Y={} over {span:.1}mm{}",
                    fmt_signed3(ey),
                    if g68_active { " -> G68" } else { "" }
                )),
                check_span_mm: Some(span),
                check_tol_mm: None,
                check_note: None,
                datum_tags: rot_tags,
                touch_points: Vec::new(),
                span_line: Some(edge),
                midpoint: None,
                highlight_edge: Some(edge),
                highlight_plane_z: None,
                active_from_segment: rot_active_seg,
            }
        }
        _ => AxisReference {
            axis: "rot".into(),
            label: "Rotation (θ)".into(),
            chip: "Axisymmetric".into(),
            phase: rot_phase.into(),
            method: rot_kind.clone(),
            owner: "fixture".into(),
            summary: "Axisymmetric part — concentric alignment, no angular lock required".into(),
            formula: None,
            check_span_mm: None,
            check_tol_mm: None,
            check_note: None,
            datum_tags: rot_tags,
            touch_points: Vec::new(),
            span_line: None,
            midpoint: None,
            highlight_edge: None,
            highlight_plane_z: None,
            active_from_segment: rot_active_seg,
        },
    };
    axes.push(rot_axis);

    // -------------------------------------------------------------------------
    // 2. Z axis
    // -------------------------------------------------------------------------
    let is_parallels_z = matches!(
        z_kind.as_str(),
        "parallels" | "parallels_top" | "parallels_z" | "parallels_plus_height"
    );
    let z_axis = if is_parallels_z {
        let h = z_kw
            .and_then(|kw| {
                q_val(kw.get("height"), &[Dimension::Length])
                    .or_else(|| q_val(kw.get("part_thickness"), &[Dimension::Length]))
                    .or_else(|| q_val(kw.get("top_z"), &[Dimension::Length]).map(f64::abs))
                    .or_else(|| q_val(kw.get("z"), &[Dimension::Length]).map(f64::abs))
            })
            .or_else(|| q_val(exp_setup.datum.get("part_thickness"), &[Dimension::Length]))
            .or_else(|| parallels_top_z.map(f64::abs))
            .or_else(|| locate_mv_meta.and_then(|m| m["z_offset_mm"].as_f64()).filter(|v| *v > 1e-3))
            .unwrap_or_else(|| stock_min[2].abs());
        let h = r3(h.abs());
        let dim_x = r3(stock_max[0] + 4.0);
        let z_phase = if has_preliminary_cut { "both" } else { "pre_cut" };
        AxisReference {
            axis: "z".into(),
            label: "Z0 (Height)".into(),
            chip: format!("Parallels +{}", fmt_compact_num(h)),
            phase: z_phase.into(),
            method: "parallels".into(),
            owner: owner_for("parallels"),
            summary: format!(
                "Touch vise parallels top (-{h:.3}mm) and offset +{h:.3}mm -> {work_offset} Z0"
            ),
            formula: Some(format!("Parallels (-{h:.3}) + {h:.3}mm = {work_offset} Z0")),
            check_span_mm: Some(h),
            check_tol_mm: z_kw.and_then(|kw| q_val(kw.get("tol"), &[Dimension::Length])).map(r3),
            check_note: Some(if has_preliminary_cut {
                format!("Set before facing; verify freshly faced top = Z0.000 ({h:.3} mm part height)")
            } else {
                format!("Part seated flush on parallels -> {work_offset} Z0 = finished top face")
            }),
            datum_tags: Vec::new(),
            touch_points: Vec::new(),
            span_line: Some([[dim_x, 0.0, r3(-h)], [dim_x, 0.0, 0.0]]),
            midpoint: None,
            highlight_edge: None,
            highlight_plane_z: Some(r3(-h)),
            active_from_segment: 0,
        }
    } else {
        let z_val = z_kw
            .and_then(|kw| {
                q_val(kw.get("z"), &[Dimension::Length])
                    .or_else(|| q_val(kw.get("expected_z"), &[Dimension::Length]))
            })
            .unwrap_or(0.0);
        let z_val = r3(z_val);
        let z_phase = if has_preliminary_cut && z_kind.contains("faced") {
            "post_cut"
        } else if has_preliminary_cut && parallels_top_z.is_some() {
            "both"
        } else {
            "pre_cut"
        };
        let z_active = if z_phase == "post_cut" {
            locate_at_segment.unwrap_or(0)
        } else {
            0
        };
        let chip = if z_kind.contains("faced") {
            "Faced Top"
        } else if z_kind.contains("bottom") {
            "Bottom Face"
        } else {
            "Top Face"
        };
        AxisReference {
            axis: "z".into(),
            label: "Z0 (Height)".into(),
            chip: chip.into(),
            phase: z_phase.into(),
            method: z_kind.clone(),
            owner: owner_for(&z_kind),
            summary: format!(
                "Touch {} at Z={z_val:.3} to set {work_offset} Z0",
                z_kind.replace('_', " ")
            ),
            formula: Some(format!("{work_offset} Z0 = Z{z_val:.3} ({})", z_kind.replace('_', " "))),
            check_span_mm: None,
            check_tol_mm: z_kw.and_then(|kw| q_val(kw.get("tol"), &[Dimension::Length])).map(r3),
            check_note: None,
            datum_tags: Vec::new(),
            touch_points: Vec::new(),
            span_line: None,
            midpoint: None,
            highlight_edge: None,
            highlight_plane_z: Some(z_val),
            active_from_segment: z_active,
        }
    };
    axes.push(z_axis);

    // -------------------------------------------------------------------------
    // 3 & 4. X and Y axes
    // -------------------------------------------------------------------------
    let (x_axis, y_axis) = match xy_kind.as_str() {
        "two_slots" => {
            let (x_min_outer, x_max_outer, cy_min_slot, cy_max_slot, cx_a, y_min_a, y_max_a) =
                match (bounds_a, bounds_b) {
                    (Some((ax0, ax1, ay0, ay1)), Some((bx0, bx1, by0, by1))) => {
                        let cxa = r3((ax0 + ax1) * 0.5);
                        let cya = r3((ay0 + ay1) * 0.5);
                        let cyb = r3((by0 + by1) * 0.5);
                        let cy_min = if ax0 <= bx0 { cya } else { cyb };
                        let cy_max = if ax1 >= bx1 { cya } else { cyb };
                        (
                            r3(ax0.min(bx0)),
                            r3(ax1.max(bx1)),
                            cy_min,
                            cy_max,
                            cxa,
                            r3(ay0),
                            r3(ay1),
                        )
                    }
                    _ => {
                        let rw = meta_f("rect_w", (stock_w * 0.8).max(40.0));
                        let rh = meta_f("rect_h", 40.0);
                        let (cxa, cya) = center_a.unwrap_or((meta_f("datum_x", -rw * 0.45), meta_f("datum_y", 0.0)));
                        let (_, cyb) = center_b.unwrap_or((meta_f("datum_x2", rw * 0.45), meta_f("datum_y2", 0.0)));
                        (
                            r3(-rw * 0.5),
                            r3(rw * 0.5),
                            r3(cya),
                            r3(cyb),
                            r3(cxa),
                            r3(cya - rh * 0.5),
                            r3(cya + rh * 0.5),
                        )
                    }
                };
            let x_span = r3(x_max_outer - x_min_outer);
            let x_mid = r3((x_min_outer + x_max_outer) * 0.5);
            let x_mid_y = r3((cy_min_slot + cy_max_slot) * 0.5);
            let y_span = r3(y_max_a - y_min_a);
            let y_mid = r3((y_min_a + y_max_a) * 0.5);

            let tag_a_lbl = if xy_datum.is_empty() { "SLOT_A" } else { &xy_datum };
            let tag_b_lbl = if datum_b.is_empty() { "SLOT_B" } else { &datum_b };
            let mut x_tags = Vec::new();
            if !xy_datum.is_empty() {
                x_tags.push(xy_datum.clone());
            }
            if !datum_b.is_empty() {
                x_tags.push(datum_b.clone());
            }
            let mut y_tags = Vec::new();
            if !xy_datum.is_empty() {
                y_tags.push(xy_datum.clone());
            }

            let ax = AxisReference {
                axis: "x".into(),
                label: "X0 (Length)".into(),
                chip: "Two Slots".into(),
                phase: xy_phase.clone(),
                method: "two_slots".into(),
                owner: owner_for("two_slots"),
                summary: format!(
                    "Midpoint of outer left wall of {tag_a_lbl} ({}) & outer right wall of {tag_b_lbl} ({}) -> {work_offset} X0",
                    fmt_signed3(x_min_outer),
                    fmt_signed3(x_max_outer)
                ),
                formula: Some(format!(
                    "({} + {}) / 2 = {x_mid:.3}",
                    fmt_signed3(x_min_outer),
                    fmt_signed3(x_max_outer)
                )),
                check_span_mm: Some(x_span),
                check_tol_mm: xy_tol,
                check_note: Some(format!("Span + tip dia = {x_span:.3} mm (tip radius cancels)")),
                datum_tags: x_tags,
                touch_points: vec![
                    TouchPointRef {
                        index: 1,
                        label: format!("X = {x_min_outer:.3}"),
                        xyz: [x_min_outer, cy_min_slot, 0.0],
                        normal: [1.0, 0.0, 0.0],
                    },
                    TouchPointRef {
                        index: 2,
                        label: format!("X = {}", fmt_signed3(x_max_outer)),
                        xyz: [x_max_outer, cy_max_slot, 0.0],
                        normal: [-1.0, 0.0, 0.0],
                    },
                ],
                span_line: Some([[x_min_outer, cy_min_slot, 0.0], [x_max_outer, cy_max_slot, 0.0]]),
                midpoint: Some([x_mid, x_mid_y, 0.0]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: xy_active_seg,
            };

            let ay = AxisReference {
                axis: "y".into(),
                label: "Y0 (Width)".into(),
                chip: short_datum_chip(&xy_datum, "Slot-A"),
                phase: xy_phase.clone(),
                method: "slot_center".into(),
                owner: owner_for("two_slots"),
                summary: format!(
                    "Midpoint of +Y ({}) & -Y ({}) ends of {tag_a_lbl} at X={cx_a:.3} -> {work_offset} Y0",
                    fmt_signed3(y_max_a),
                    fmt_signed3(y_min_a)
                ),
                formula: Some(format!(
                    "({} + {}) / 2 = {y_mid:.3}",
                    fmt_signed3(y_max_a),
                    fmt_signed3(y_min_a)
                )),
                check_span_mm: Some(y_span),
                check_tol_mm: xy_tol,
                check_note: Some(format!(
                    "At X={cx_a:.3}: span + tip dia = {y_span:.3} mm (tip radius cancels)"
                )),
                datum_tags: y_tags,
                touch_points: vec![
                    TouchPointRef {
                        index: 3,
                        label: format!("Y = {}", fmt_signed3(y_max_a)),
                        xyz: [cx_a, y_max_a, 0.0],
                        normal: [0.0, -1.0, 0.0],
                    },
                    TouchPointRef {
                        index: 4,
                        label: format!("Y = {y_min_a:.3}"),
                        xyz: [cx_a, y_min_a, 0.0],
                        normal: [0.0, 1.0, 0.0],
                    },
                ],
                span_line: Some([[cx_a, y_max_a, 0.0], [cx_a, y_min_a, 0.0]]),
                midpoint: Some([cx_a, y_mid, 0.0]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: xy_active_seg,
            };
            (ax, ay)
        }
        "x_web" => {
            let (x0, x1) = bounds_a
                .or(outer_bnds)
                .map(|(bx0, bx1, _, _)| (r3(bx0), r3(bx1)))
                .unwrap_or_else(|| {
                    let rw = meta_f("rect_w", stock_w);
                    (r3(-rw * 0.5), r3(rw * 0.5))
                });
            let x_span = r3(x1 - x0);
            let x_mid = r3((x0 + x1) * 0.5);
            let y_wall = map_datum_bounds(&y_datum)
                .or(outer_bnds)
                .map(|(_, _, _, by1)| r3(by1))
                .unwrap_or_else(|| r3(meta_f("y_offset_mm", stock_max[1])));
            let mut x_tags = Vec::new();
            if !xy_datum.is_empty() {
                x_tags.push(xy_datum.clone());
            }
            let mut y_tags = Vec::new();
            if !y_datum.is_empty() && y_datum != "fixed_jaw" {
                y_tags.push(y_datum.clone());
            }
            let ax = AxisReference {
                axis: "x".into(),
                label: "X0 (Length)".into(),
                chip: "X-Web".into(),
                phase: xy_phase.clone(),
                method: "x_web".into(),
                owner: owner_for("x_web"),
                summary: format!(
                    "Touch left ({x0:.3}) & right ({}) outer X walls -> midpoint {work_offset} X0",
                    fmt_signed3(x1)
                ),
                formula: Some(format!("({} + {}) / 2 = {x_mid:.3}", fmt_signed3(x0), fmt_signed3(x1))),
                check_span_mm: Some(x_span),
                check_tol_mm: xy_tol,
                check_note: Some(format!("Outer X web width = {x_span:.3} mm (tip radius cancels)")),
                datum_tags: x_tags,
                touch_points: vec![
                    TouchPointRef {
                        index: 1,
                        label: format!("X = {x0:.3}"),
                        xyz: [x0, 0.0, 0.0],
                        normal: [-1.0, 0.0, 0.0],
                    },
                    TouchPointRef {
                        index: 2,
                        label: format!("X = {}", fmt_signed3(x1)),
                        xyz: [x1, 0.0, 0.0],
                        normal: [1.0, 0.0, 0.0],
                    },
                ],
                span_line: Some([[x0, 0.0, 0.0], [x1, 0.0, 0.0]]),
                midpoint: Some([x_mid, 0.0, 0.0]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: xy_active_seg,
            };
            let ay = AxisReference {
                axis: "y".into(),
                label: "Y0 (Width)".into(),
                chip: if y_datum == "fixed_jaw" {
                    "Fixed Jaw".into()
                } else {
                    short_datum_chip(&y_datum, "Rear Wall")
                },
                phase: xy_phase.clone(),
                method: "fixed_jaw".into(),
                owner: owner_for("x_web"),
                summary: format!(
                    "Touch +Y wall / {} (Y={}) and offset -{:.3}mm -> {work_offset} Y0",
                    y_datum,
                    fmt_signed3(y_wall),
                    r3(y_wall.abs())
                ),
                formula: Some(format!("Y wall ({}) - {:.3} = 0.000", fmt_signed3(y_wall), r3(y_wall.abs()))),
                check_span_mm: Some(r3(y_wall.abs())),
                check_tol_mm: xy_tol,
                check_note: None,
                datum_tags: y_tags,
                touch_points: vec![TouchPointRef {
                    index: 3,
                    label: format!("Y = {}", fmt_signed3(y_wall)),
                    xyz: [0.0, y_wall, 0.0],
                    normal: [0.0, 1.0, 0.0],
                }],
                span_line: Some([[0.0, y_wall, 0.0], [0.0, 0.0, 0.0]]),
                midpoint: Some([0.0, 0.0, 0.0]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: xy_active_seg,
            };
            (ax, ay)
        }
        "end_wall" | "fixed_jaw_and_end_wall" | "left_wall" | "right_wall" => {
            let is_right = end_side.eq_ignore_ascii_case("right");
            let x_wall = bounds_a
                .or(outer_bnds)
                .map(|(bx0, bx1, _, _)| if is_right { r3(bx1) } else { r3(bx0) })
                .unwrap_or_else(|| r3(meta_f("x_offset_mm", if is_right { stock_max[0] } else { stock_min[0] })));
            let y_wall = map_datum_bounds(&y_datum)
                .or(outer_bnds)
                .map(|(_, _, _, by1)| r3(by1))
                .unwrap_or_else(|| r3(meta_f("y_offset_mm", stock_max[1])));
            let mut x_tags = Vec::new();
            if !xy_datum.is_empty() {
                x_tags.push(xy_datum.clone());
            }
            let mut y_tags = Vec::new();
            if !y_datum.is_empty() && y_datum != "fixed_jaw" {
                y_tags.push(y_datum.clone());
            }
            let ax = AxisReference {
                axis: "x".into(),
                label: "X0 (Length)".into(),
                chip: if is_right { "Right Wall".into() } else { "Left Wall".into() },
                phase: xy_phase.clone(),
                method: "end_wall".into(),
                owner: owner_for("end_wall"),
                summary: format!(
                    "Touch {} end wall (X={}) and shift {:+.3}mm -> {work_offset} X0",
                    end_side,
                    fmt_signed3(x_wall),
                    r3(-x_wall)
                ),
                formula: Some(format!("Wall ({}) {:+.3} = 0.000", fmt_signed3(x_wall), r3(-x_wall))),
                check_span_mm: Some(r3(x_wall.abs())),
                check_tol_mm: xy_tol,
                check_note: None,
                datum_tags: x_tags,
                touch_points: vec![TouchPointRef {
                    index: 1,
                    label: format!("X = {}", fmt_signed3(x_wall)),
                    xyz: [x_wall, 0.0, 0.0],
                    normal: if is_right { [1.0, 0.0, 0.0] } else { [-1.0, 0.0, 0.0] },
                }],
                span_line: Some([[x_wall, 0.0, 0.0], [0.0, 0.0, 0.0]]),
                midpoint: Some([0.0, 0.0, 0.0]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: xy_active_seg,
            };
            let ay = AxisReference {
                axis: "y".into(),
                label: "Y0 (Width)".into(),
                chip: "Fixed Jaw".into(),
                phase: xy_phase.clone(),
                method: "fixed_jaw".into(),
                owner: owner_for("end_wall"),
                summary: format!(
                    "Touch +Y rear wall / {} (Y={}) and shift {:+.3}mm -> {work_offset} Y0",
                    y_datum,
                    fmt_signed3(y_wall),
                    r3(-y_wall)
                ),
                formula: Some(format!("Wall ({}) {:+.3} = 0.000", fmt_signed3(y_wall), r3(-y_wall))),
                check_span_mm: Some(r3(y_wall.abs())),
                check_tol_mm: xy_tol,
                check_note: None,
                datum_tags: y_tags,
                touch_points: vec![TouchPointRef {
                    index: 2,
                    label: format!("Y = {}", fmt_signed3(y_wall)),
                    xyz: [0.0, y_wall, 0.0],
                    normal: [0.0, 1.0, 0.0],
                }],
                span_line: Some([[0.0, y_wall, 0.0], [0.0, 0.0, 0.0]]),
                midpoint: Some([0.0, 0.0, 0.0]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: xy_active_seg,
            };
            (ax, ay)
        }
        "two_holes" | "two_bosses" => {
            let (ax_p, ay_p) = center_a.unwrap_or((meta_f("datum_x", -stock_w * 0.25), meta_f("datum_y", 0.0)));
            let (bx_p, by_p) = center_b.unwrap_or((meta_f("datum_x2", stock_w * 0.25), meta_f("datum_y2", 0.0)));
            let (ax_p, ay_p, bx_p, by_p) = (r3(ax_p), r3(ay_p), r3(bx_p), r3(by_p));
            let span = r3((bx_p - ax_p).hypot(by_p - ay_p));
            let mx = r3((ax_p + bx_p) * 0.5);
            let my = r3((ay_p + by_p) * 0.5);
            let is_boss = xy_kind == "two_bosses";
            let method = if is_boss { "two_bosses" } else { "two_bores" };
            let chip = if is_boss { "Two Bosses" } else { "Two Bores" };
            let mut tags = Vec::new();
            if !xy_datum.is_empty() {
                tags.push(xy_datum.clone());
            }
            if !datum_b.is_empty() {
                tags.push(datum_b.clone());
            }
            let ax = AxisReference {
                axis: "x".into(),
                label: "X0 (Length)".into(),
                chip: chip.into(),
                phase: xy_phase.clone(),
                method: method.into(),
                owner: owner_for(method),
                summary: format!(
                    "Pick up {} & {} centers (span {span:.3}mm) -> {work_offset} X0 ({origin_mode})",
                    if xy_datum.is_empty() { "Feat A" } else { &xy_datum },
                    if datum_b.is_empty() { "Feat B" } else { &datum_b }
                ),
                formula: Some(format!("({} + {}) / 2 = {mx:.3}", fmt_signed3(ax_p), fmt_signed3(bx_p))),
                check_span_mm: Some(span),
                check_tol_mm: xy_tol,
                check_note: Some(format!("Center-to-center span = {span:.3} mm")),
                datum_tags: tags.clone(),
                touch_points: vec![
                    TouchPointRef {
                        index: 1,
                        label: format!("A ({ax_p:.2}, {ay_p:.2})"),
                        xyz: [ax_p, ay_p, 0.0],
                        normal: [0.0, 0.0, 1.0],
                    },
                    TouchPointRef {
                        index: 2,
                        label: format!("B ({bx_p:.2}, {by_p:.2})"),
                        xyz: [bx_p, by_p, 0.0],
                        normal: [0.0, 0.0, 1.0],
                    },
                ],
                span_line: Some([[ax_p, ay_p, 0.0], [bx_p, by_p, 0.0]]),
                midpoint: Some([mx, my, 0.0]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: xy_active_seg,
            };
            let ay = AxisReference {
                axis: "y".into(),
                label: "Y0 (Width)".into(),
                chip: chip.into(),
                phase: xy_phase.clone(),
                method: method.into(),
                owner: owner_for(method),
                summary: format!("Y0 derived from {chip} {origin_mode} ({my:.3}) -> {work_offset} Y0"),
                formula: Some(format!("({} + {}) / 2 = {my:.3}", fmt_signed3(ay_p), fmt_signed3(by_p))),
                check_span_mm: Some(span),
                check_tol_mm: xy_tol,
                check_note: None,
                datum_tags: tags,
                touch_points: Vec::new(),
                span_line: None,
                midpoint: Some([mx, my, 0.0]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: xy_active_seg,
            };
            (ax, ay)
        }
        "rect_web" | "rect_pocket" | "slot_center" => {
            let (x0, x1, y0, y1) = bounds_a.unwrap_or_else(|| {
                let (cx, cy) = center_a.unwrap_or((meta_f("datum_x", 0.0), meta_f("datum_y", 0.0)));
                let rw = meta_f("rect_w", 40.0);
                let rh = meta_f("rect_h", 30.0);
                (cx - rw * 0.5, cx + rw * 0.5, cy - rh * 0.5, cy + rh * 0.5)
            });
            let (x0, x1, y0, y1) = (r3(x0), r3(x1), r3(y0), r3(y1));
            let cx = r3((x0 + x1) * 0.5);
            let cy = r3((y0 + y1) * 0.5);
            let sx_f = r3(x1 - x0);
            let sy_f = r3(y1 - y0);
            let is_outer = xy_kind == "rect_web";
            let chip = match xy_kind.as_str() {
                "rect_web" => "Rect Web",
                "rect_pocket" => "Rect Pocket",
                _ => "Slot Center",
            };
            let mut tags = Vec::new();
            if !xy_datum.is_empty() {
                tags.push(xy_datum.clone());
            }
            let ax = AxisReference {
                axis: "x".into(),
                label: "X0 (Length)".into(),
                chip: chip.into(),
                phase: xy_phase.clone(),
                method: xy_kind.clone(),
                owner: owner_for(&xy_kind),
                summary: format!("Center {chip} X walls ({x0:.3} & {}) -> {work_offset} X0", fmt_signed3(x1)),
                formula: Some(format!("({} + {}) / 2 = {cx:.3}", fmt_signed3(x0), fmt_signed3(x1))),
                check_span_mm: Some(sx_f),
                check_tol_mm: xy_tol,
                check_note: Some(format!("X span = {sx_f:.3} mm (tip radius cancels)")),
                datum_tags: tags.clone(),
                touch_points: vec![
                    TouchPointRef {
                        index: 1,
                        label: format!("X = {x0:.3}"),
                        xyz: [x0, cy, 0.0],
                        normal: if is_outer { [-1.0, 0.0, 0.0] } else { [1.0, 0.0, 0.0] },
                    },
                    TouchPointRef {
                        index: 2,
                        label: format!("X = {}", fmt_signed3(x1)),
                        xyz: [x1, cy, 0.0],
                        normal: if is_outer { [1.0, 0.0, 0.0] } else { [-1.0, 0.0, 0.0] },
                    },
                ],
                span_line: Some([[x0, cy, 0.0], [x1, cy, 0.0]]),
                midpoint: Some([cx, cy, 0.0]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: xy_active_seg,
            };
            let ay = AxisReference {
                axis: "y".into(),
                label: "Y0 (Width)".into(),
                chip: chip.into(),
                phase: xy_phase.clone(),
                method: xy_kind.clone(),
                owner: owner_for(&xy_kind),
                summary: format!("Center {chip} Y walls ({} & {y0:.3}) -> {work_offset} Y0", fmt_signed3(y1)),
                formula: Some(format!("({} + {}) / 2 = {cy:.3}", fmt_signed3(y1), fmt_signed3(y0))),
                check_span_mm: Some(sy_f),
                check_tol_mm: xy_tol,
                check_note: Some(format!("Y span = {sy_f:.3} mm (tip radius cancels)")),
                datum_tags: tags,
                touch_points: vec![
                    TouchPointRef {
                        index: 3,
                        label: format!("Y = {}", fmt_signed3(y1)),
                        xyz: [cx, y1, 0.0],
                        normal: if is_outer { [0.0, 1.0, 0.0] } else { [0.0, -1.0, 0.0] },
                    },
                    TouchPointRef {
                        index: 4,
                        label: format!("Y = {y0:.3}"),
                        xyz: [cx, y0, 0.0],
                        normal: if is_outer { [0.0, -1.0, 0.0] } else { [0.0, 1.0, 0.0] },
                    },
                ],
                span_line: Some([[cx, y1, 0.0], [cx, y0, 0.0]]),
                midpoint: Some([cx, cy, 0.0]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: xy_active_seg,
            };
            (ax, ay)
        }
        "corner" => {
            let (cx, cy) = center_a.unwrap_or((meta_f("datum_x", stock_min[0]), meta_f("datum_y", stock_max[1])));
            let (cx, cy) = (r3(cx), r3(cy));
            let mut tags = Vec::new();
            if !xy_datum.is_empty() {
                tags.push(xy_datum.clone());
            }
            let ax = AxisReference {
                axis: "x".into(),
                label: "X0 (Length)".into(),
                chip: "Corner X".into(),
                phase: xy_phase.clone(),
                method: "corner".into(),
                owner: owner_for("corner"),
                summary: format!("Touch corner X edge at X={cx:.3} -> {work_offset} X0"),
                formula: Some(format!("Corner X = {cx:.3}")),
                check_span_mm: None,
                check_tol_mm: xy_tol,
                check_note: None,
                datum_tags: tags.clone(),
                touch_points: vec![TouchPointRef {
                    index: 1,
                    label: format!("X = {cx:.3}"),
                    xyz: [cx, cy, 0.0],
                    normal: [-1.0, 0.0, 0.0],
                }],
                span_line: None,
                midpoint: Some([cx, cy, 0.0]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: xy_active_seg,
            };
            let ay = AxisReference {
                axis: "y".into(),
                label: "Y0 (Width)".into(),
                chip: "Corner Y".into(),
                phase: xy_phase.clone(),
                method: "corner".into(),
                owner: owner_for("corner"),
                summary: format!("Touch corner Y edge at Y={cy:.3} -> {work_offset} Y0"),
                formula: Some(format!("Corner Y = {cy:.3}")),
                check_span_mm: None,
                check_tol_mm: xy_tol,
                check_note: None,
                datum_tags: tags,
                touch_points: vec![TouchPointRef {
                    index: 2,
                    label: format!("Y = {cy:.3}"),
                    xyz: [cx, cy, 0.0],
                    normal: [0.0, 1.0, 0.0],
                }],
                span_line: None,
                midpoint: Some([cx, cy, 0.0]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: xy_active_seg,
            };
            (ax, ay)
        }
        "vise_stop" => {
            let vsx = r3(vise_stop_x_mm.unwrap_or(stock_min[0]));
            let y_rear = outer_bnds.map(|(_, _, _, y1)| r3(y1)).unwrap_or(r3(stock_max[1]));
            let ax = AxisReference {
                axis: "x".into(),
                label: "X0 (Length)".into(),
                chip: "Vise Stop".into(),
                phase: xy_phase.clone(),
                method: "vise_stop".into(),
                owner: "fixture".into(),
                summary: format!("Seat workpiece firmly against vise stop (X={vsx:.3}) -> {work_offset} X0"),
                formula: Some(format!("Vise stop at X={vsx:.3} -> {work_offset} X0")),
                check_span_mm: None,
                check_tol_mm: None,
                check_note: None,
                datum_tags: Vec::new(),
                touch_points: vec![TouchPointRef {
                    index: 1,
                    label: format!("X = {vsx:.3}"),
                    xyz: [vsx, 0.0, 0.0],
                    normal: [1.0, 0.0, 0.0],
                }],
                span_line: None,
                midpoint: Some([0.0, 0.0, 0.0]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: xy_active_seg,
            };
            let ay = AxisReference {
                axis: "y".into(),
                label: "Y0 (Width)".into(),
                chip: "Fixed Jaw".into(),
                phase: xy_phase.clone(),
                method: "fixed_jaw".into(),
                owner: "fixture".into(),
                summary: format!("Rear face seated against fixed vise jaw (Y={}) -> {work_offset} Y0", fmt_signed3(y_rear)),
                formula: Some(format!("Fixed jaw Y={} -> {work_offset} Y0", fmt_signed3(y_rear))),
                check_span_mm: None,
                check_tol_mm: None,
                check_note: None,
                datum_tags: Vec::new(),
                touch_points: vec![TouchPointRef {
                    index: 2,
                    label: format!("Y = {}", fmt_signed3(y_rear)),
                    xyz: [0.0, y_rear, 0.0],
                    normal: [0.0, -1.0, 0.0],
                }],
                span_line: None,
                midpoint: Some([0.0, 0.0, 0.0]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: xy_active_seg,
            };
            (ax, ay)
        }
        "soft_jaw_pocket" | "dowel_pins" => {
            let chip = if xy_kind == "soft_jaw_pocket" { "Soft Jaws" } else { "Dowel Pins" };
            let ax = AxisReference {
                axis: "x".into(),
                label: "X0 (Length)".into(),
                chip: chip.into(),
                phase: xy_phase.clone(),
                method: xy_kind.clone(),
                owner: "fixture".into(),
                summary: format!("{chip} fixture locks {work_offset} X0 = 0.000"),
                formula: Some(format!("{chip} -> {work_offset} X0 = 0.000")),
                check_span_mm: None,
                check_tol_mm: None,
                check_note: None,
                datum_tags: Vec::new(),
                touch_points: Vec::new(),
                span_line: None,
                midpoint: Some([0.0, 0.0, 0.0]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: xy_active_seg,
            };
            let ay = AxisReference {
                axis: "y".into(),
                label: "Y0 (Width)".into(),
                chip: chip.into(),
                phase: xy_phase.clone(),
                method: xy_kind.clone(),
                owner: "fixture".into(),
                summary: format!("{chip} fixture locks {work_offset} Y0 = 0.000"),
                formula: Some(format!("{chip} -> {work_offset} Y0 = 0.000")),
                check_span_mm: None,
                check_tol_mm: None,
                check_note: None,
                datum_tags: Vec::new(),
                touch_points: Vec::new(),
                span_line: None,
                midpoint: Some([0.0, 0.0, 0.0]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: xy_active_seg,
            };
            (ax, ay)
        }
        _ => {
            // bore | boss | arc_three_point | fallback
            let (cx, cy) = center_a.unwrap_or((meta_f("datum_x", 0.0), meta_f("datum_y", 0.0)));
            let (cx, cy) = (r3(cx), r3(cy));
            let dia = bounds_a
                .map(|(x0, x1, _, _)| r3(x1 - x0))
                .filter(|d| *d > 0.5)
                .unwrap_or_else(|| r3(meta_f("datum_dia", 32.0)));
            let rad = r3(dia * 0.5);
            let is_outer = xy_kind == "boss";
            let method = match xy_kind.as_str() {
                "boss" => "boss",
                "arc_three_point" => "arc_three_point",
                _ => "bore",
            };
            let chip = match method {
                "boss" => "Datum Boss",
                "arc_three_point" => "3-Pt Arc",
                _ => "Datum Bore",
            };
            let tag_lbl = if xy_datum.is_empty() { chip } else { &xy_datum };
            let mut tags = Vec::new();
            if !xy_datum.is_empty() {
                tags.push(xy_datum.clone());
            }
            let ax = AxisReference {
                axis: "x".into(),
                label: "X0 (Length)".into(),
                chip: chip.into(),
                phase: xy_phase.clone(),
                method: method.into(),
                owner: owner_for(method),
                summary: format!("Sweep/probe {tag_lbl} (Ø{dia:.2}mm) X center -> {work_offset} X0"),
                formula: Some(format!(
                    "({} + {}) / 2 = {cx:.3} (Ø{dia:.3}mm)",
                    fmt_signed3(cx - rad),
                    fmt_signed3(cx + rad)
                )),
                check_span_mm: Some(dia),
                check_tol_mm: xy_tol,
                check_note: Some(format!("Nominal Ø{dia:.3} mm")),
                datum_tags: tags.clone(),
                touch_points: vec![
                    TouchPointRef {
                        index: 1,
                        label: format!("X = {:.3}", r3(cx - rad)),
                        xyz: [r3(cx - rad), cy, 0.0],
                        normal: if is_outer { [-1.0, 0.0, 0.0] } else { [1.0, 0.0, 0.0] },
                    },
                    TouchPointRef {
                        index: 2,
                        label: format!("X = {}", fmt_signed3(cx + rad)),
                        xyz: [r3(cx + rad), cy, 0.0],
                        normal: if is_outer { [1.0, 0.0, 0.0] } else { [-1.0, 0.0, 0.0] },
                    },
                ],
                span_line: Some([[r3(cx - rad), cy, 0.0], [r3(cx + rad), cy, 0.0]]),
                midpoint: Some([cx, cy, 0.0]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: xy_active_seg,
            };
            let ay = AxisReference {
                axis: "y".into(),
                label: "Y0 (Width)".into(),
                chip: chip.into(),
                phase: xy_phase.clone(),
                method: method.into(),
                owner: owner_for(method),
                summary: format!("Sweep/probe {tag_lbl} (Ø{dia:.2}mm) Y center -> {work_offset} Y0"),
                formula: Some(format!(
                    "({} + {}) / 2 = {cy:.3} (Ø{dia:.3}mm)",
                    fmt_signed3(cy + rad),
                    fmt_signed3(cy - rad)
                )),
                check_span_mm: Some(dia),
                check_tol_mm: xy_tol,
                check_note: Some(format!("Nominal Ø{dia:.3} mm")),
                datum_tags: tags,
                touch_points: vec![
                    TouchPointRef {
                        index: 3,
                        label: format!("Y = {}", fmt_signed3(cy + rad)),
                        xyz: [cx, r3(cy + rad), 0.0],
                        normal: if is_outer { [0.0, 1.0, 0.0] } else { [0.0, -1.0, 0.0] },
                    },
                    TouchPointRef {
                        index: 4,
                        label: format!("Y = {:.3}", r3(cy - rad)),
                        xyz: [cx, r3(cy - rad), 0.0],
                        normal: if is_outer { [0.0, -1.0, 0.0] } else { [0.0, 1.0, 0.0] },
                    },
                ],
                span_line: Some([[cx, r3(cy + rad), 0.0], [cx, r3(cy - rad), 0.0]]),
                midpoint: Some([cx, cy, 0.0]),
                highlight_edge: None,
                highlight_plane_z: None,
                active_from_segment: xy_active_seg,
            };
            (ax, ay)
        }
    };

    axes.push(x_axis);
    axes.push(y_axis);

    SetupReferencingPlan {
        work_offset,
        pickup_mode,
        has_preliminary_cut,
        preliminary_cut_label,
        locate_at_segment,
        pre_cut_xy_note,
        axes,
    }
}

pub(crate) fn build_mill5_referencing_plan(
    exp_setup: &ExpandedSetup,
    sm: &SetupMotion,
    stock_min: [f64; 3],
    stock_max: [f64; 3],
    fixture_type: &str,
) -> SetupReferencingPlan {
    let work_offset = sm.work_offset.clone();
    let stock_w = r3(stock_max[0] - stock_min[0]);
    let stock_d = r3(stock_max[1] - stock_min[1]);
    let stock_h = r3(stock_max[2] - stock_min[2]);
    let z_top = r3(stock_max[2]);
    let wh_type = exp_setup
        .workholding
        .get("type")
        .and_then(EvalVal::as_str)
        .unwrap_or(fixture_type);
    let is_rotary_chuck = matches!(wh_type, "self_centering_vise" | "5axis_vise" | "dovetail" | "chuck");

    let rot_axis = AxisReference {
        axis: "rot".into(),
        label: "Rotation (θ)".into(),
        chip: if is_rotary_chuck { "5-Axis Fixture".into() } else { "Fixed Jaw".into() },
        phase: "pre_cut".into(),
        method: if is_rotary_chuck { "fixture_alignment".into() } else { "fixed_jaw".into() },
        owner: "fixture".into(),
        summary: format!("5-axis {} locks workpiece C0 orientation", wh_type.replace('_', " ")),
        formula: Some(format!("Y = {} reference edge ∥ trunnion X-axis", fmt_signed3(stock_max[1]))),
        check_span_mm: Some(stock_w),
        check_tol_mm: None,
        check_note: None,
        datum_tags: Vec::new(),
        touch_points: Vec::new(),
        span_line: None,
        midpoint: None,
        highlight_edge: Some([
            [r3(stock_min[0]), r3(stock_max[1]), z_top],
            [r3(stock_max[0]), r3(stock_max[1]), z_top],
        ]),
        highlight_plane_z: None,
        active_from_segment: 0,
    };

    let z_axis = AxisReference {
        axis: "z".into(),
        label: "Z0 (Height)".into(),
        chip: "Stock Top".into(),
        phase: "pre_cut".into(),
        method: "stock_top".into(),
        owner: "operator".into(),
        summary: format!("Touch top of stock (Z={z_top:.3}) to set {work_offset} Z0"),
        formula: Some(format!("{work_offset} Z0 = {z_top:.3} mm (stock H = {stock_h:.3} mm)")),
        check_span_mm: Some(stock_h),
        check_tol_mm: None,
        check_note: None,
        datum_tags: Vec::new(),
        touch_points: Vec::new(),
        span_line: None,
        midpoint: None,
        highlight_edge: None,
        highlight_plane_z: Some(z_top),
        active_from_segment: 0,
    };

    let x_min = r3(stock_min[0]);
    let x_max = r3(stock_max[0]);
    let x_mid = r3((x_min + x_max) * 0.5);
    let x_axis = AxisReference {
        axis: "x".into(),
        label: "X0 (Length)".into(),
        chip: "Stock Center".into(),
        phase: "pre_cut".into(),
        method: "stock_center".into(),
        owner: "operator".into(),
        summary: format!("Center -X ({x_min:.3}) & +X ({}) walls -> {work_offset} X0", fmt_signed3(x_max)),
        formula: Some(format!("({} + {}) / 2 = {x_mid:.3}", fmt_signed3(x_min), fmt_signed3(x_max))),
        check_span_mm: Some(stock_w),
        check_tol_mm: None,
        check_note: None,
        datum_tags: Vec::new(),
        touch_points: vec![
            TouchPointRef {
                index: 1,
                label: format!("X = {x_min:.3}"),
                xyz: [x_min, 0.0, z_top],
                normal: [1.0, 0.0, 0.0],
            },
            TouchPointRef {
                index: 2,
                label: format!("X = {}", fmt_signed3(x_max)),
                xyz: [x_max, 0.0, z_top],
                normal: [-1.0, 0.0, 0.0],
            },
        ],
        span_line: Some([[x_min, 0.0, z_top], [x_max, 0.0, z_top]]),
        midpoint: Some([x_mid, 0.0, z_top]),
        highlight_edge: None,
        highlight_plane_z: None,
        active_from_segment: 0,
    };

    let y_min = r3(stock_min[1]);
    let y_max = r3(stock_max[1]);
    let y_mid = r3((y_min + y_max) * 0.5);
    let y_axis = AxisReference {
        axis: "y".into(),
        label: "Y0 (Width)".into(),
        chip: "Stock Center".into(),
        phase: "pre_cut".into(),
        method: "stock_center".into(),
        owner: "operator".into(),
        summary: format!("Center +Y ({}) & -Y ({y_min:.3}) walls -> {work_offset} Y0", fmt_signed3(y_max)),
        formula: Some(format!("({} + {}) / 2 = {y_mid:.3}", fmt_signed3(y_max), fmt_signed3(y_min))),
        check_span_mm: Some(stock_d),
        check_tol_mm: None,
        check_note: None,
        datum_tags: Vec::new(),
        touch_points: vec![
            TouchPointRef {
                index: 3,
                label: format!("Y = {}", fmt_signed3(y_max)),
                xyz: [0.0, y_max, z_top],
                normal: [0.0, -1.0, 0.0],
            },
            TouchPointRef {
                index: 4,
                label: format!("Y = {y_min:.3}"),
                xyz: [0.0, y_min, z_top],
                normal: [0.0, 1.0, 0.0],
            },
        ],
        span_line: Some([[0.0, y_max, z_top], [0.0, y_min, z_top]]),
        midpoint: Some([0.0, y_mid, z_top]),
        highlight_edge: None,
        highlight_plane_z: None,
        active_from_segment: 0,
    };

    SetupReferencingPlan {
        work_offset,
        pickup_mode: "setup_datum".into(),
        has_preliminary_cut: false,
        preliminary_cut_label: None,
        locate_at_segment: None,
        pre_cut_xy_note: None,
        axes: vec![rot_axis, z_axis, x_axis, y_axis],
    }
}

pub(crate) fn build_millturn_referencing_plan(
    exp_setup: &ExpandedSetup,
    sm: &SetupMotion,
    stock_dia: f64,
    z_min: f64,
    z_max: f64,
    jaw_face_z: f64,
) -> SetupReferencingPlan {
    let work_offset = sm.work_offset.clone();
    let z_zero_mode = crate::validator::resolve_lathe_z_zero(exp_setup);
    let r = r3(stock_dia * 0.5);
    let x_axis = AxisReference {
        axis: "x".into(),
        label: "X0 (Centerline)".into(),
        chip: "Spindle CL".into(),
        phase: "pre_cut".into(),
        method: "spindle_centerline".into(),
        owner: "machine".into(),
        summary: "Main spindle rotation centerline (X0.000 / Y0.000)".into(),
        formula: Some(format!("X0.000 = Spindle CL · stock Ø{:.3} mm", r3(stock_dia))),
        check_span_mm: Some(r3(stock_dia)),
        check_tol_mm: None,
        check_note: None,
        datum_tags: Vec::new(),
        touch_points: Vec::new(),
        span_line: Some([[0.0, 0.0, r3(z_min)], [0.0, 0.0, r3(z_max)]]),
        midpoint: Some([0.0, 0.0, 0.0]),
        highlight_edge: None,
        highlight_plane_z: None,
        active_from_segment: 0,
    };
    let (z_method, z_chip) = match z_zero_mode {
        crate::validator::LatheZZeroMode::JawStop => ("jaw_stop", "Jaw Stop"),
        crate::validator::LatheZZeroMode::BackFace => ("back_face", "Back Face"),
        crate::validator::LatheZZeroMode::ChuckFace => ("chuck_face", "Chuck Face"),
        crate::validator::LatheZZeroMode::RawFrontFace => ("front_face", "Raw Front"),
        crate::validator::LatheZZeroMode::FinishedFrontFace => ("front_face", "Front Face"),
    };
    let z_axis = AxisReference {
        axis: "z".into(),
        label: "Z0 (Face)".into(),
        chip: z_chip.into(),
        phase: "pre_cut".into(),
        method: z_method.into(),
        owner: "operator".into(),
        summary: format!("{work_offset} Z0 = {} (Z0.000)", z_zero_mode.header_label().to_ascii_lowercase()),
        formula: Some(format!("{work_offset} Z0.000 = {} (jaw face Z={:.2})", z_zero_mode.header_label(), r3(jaw_face_z))),
        check_span_mm: Some(r3((z_max - jaw_face_z).abs())),
        check_tol_mm: None,
        check_note: None,
        datum_tags: Vec::new(),
        touch_points: Vec::new(),
        span_line: Some([[r, 0.0, r3(jaw_face_z)], [r, 0.0, r3(z_max.max(0.0))]]),
        midpoint: None,
        highlight_edge: None,
        highlight_plane_z: Some(0.0),
        active_from_segment: 0,
    };
    let c_axis = AxisReference {
        axis: "c".into(),
        label: "C0 (Spindle Index)".into(),
        chip: "C0 Index".into(),
        phase: "pre_cut".into(),
        method: "spindle_centerline".into(),
        owner: "machine".into(),
        summary: "Spindle C-axis encoder zero locks live-tooling angular indexing".into(),
        formula: Some("C0.000° = Machine spindle home index".into()),
        check_span_mm: None,
        check_tol_mm: None,
        check_note: None,
        datum_tags: Vec::new(),
        touch_points: Vec::new(),
        span_line: None,
        midpoint: None,
        highlight_edge: None,
        highlight_plane_z: None,
        active_from_segment: 0,
    };
    SetupReferencingPlan {
        work_offset,
        pickup_mode: "setup_datum".into(),
        has_preliminary_cut: false,
        preliminary_cut_label: None,
        locate_at_segment: None,
        pre_cut_xy_note: None,
        axes: vec![x_axis, z_axis, c_axis],
    }
}

#[allow(clippy::too_many_arguments)]
fn build_lathe_referencing_plan(
    exp_setup: &ExpandedSetup,
    sm: &SetupMotion,
    segments: &[SimSegment],
    z_zero_mode: crate::validator::LatheZZeroMode,
    stock_dia: f64,
    z_min: f64,
    z_max: f64,
    jaw_face_z_opt: Option<f64>,
    stick_out: f64,
    setup_face_alw: f64,
) -> SetupReferencingPlan {
    let work_offset = sm.work_offset.clone();
    let is_back_datum = z_zero_mode.is_back_datum();
    let r = r3(stock_dia * 0.5);

    // Detect bar_stop or locate_datum / probe_datum_z
    let probe_seg = segments
        .iter()
        .position(|s| s.op_kind == "locate_datum" && matches!(s.kind.as_str(), "probe" | "pause"));
    let bar_stop_seg = segments
        .iter()
        .position(|s| s.op_kind == "bar_stop" && s.kind == "pause");
    let has_probe_z = probe_seg.is_some_and(|i| segments[i].kind == "probe");
    let has_bar_stop = bar_stop_seg.is_some()
        || exp_setup
            .steps
            .iter()
            .any(|st| st.ops.iter().any(|op| op.kind == "bar_stop"));
    let has_g52_shift = sm.g52_shift.is_some_and(|s| s[2].abs() > 1e-6);

    let locate_at_segment = probe_seg.or(bar_stop_seg);
    let pickup_mode = if has_probe_z {
        "probe"
    } else if probe_seg.is_some() || has_bar_stop {
        "manual"
    } else {
        "setup_datum"
    }
    .to_string();

    // Axis 1: X0 (Centerline)
    let x_axis = AxisReference {
        axis: "x".into(),
        label: "X0 (Centerline)".into(),
        chip: "Spindle CL".into(),
        phase: "pre_cut".into(),
        method: "spindle_centerline".into(),
        owner: "machine".into(),
        summary: "Lathe spindle rotation axis (X0.000)".into(),
        formula: Some(format!(
            "X0.000 = Spindle CL (diametral · stock Ø{:.3} mm)",
            r3(stock_dia)
        )),
        check_span_mm: Some(r3(stock_dia)),
        check_tol_mm: None,
        check_note: Some(format!("Bar stock Ø{:.3} mm concentric to spindle axis", r3(stock_dia))),
        datum_tags: Vec::new(),
        touch_points: Vec::new(),
        span_line: Some([[0.0, 0.0, r3(z_min)], [0.0, 0.0, r3(z_max)]]),
        midpoint: Some([0.0, 0.0, 0.0]),
        highlight_edge: None,
        highlight_plane_z: None,
        active_from_segment: 0,
    };

    // Axis 2: Z0 (Face / Stop / Shift / Probe)
    let (base_method, base_chip, base_summary) = match z_zero_mode {
        crate::validator::LatheZZeroMode::FinishedFrontFace => (
            "front_face",
            "Front Face",
            format!("{work_offset} Z0 = finished front face (Z0.000)"),
        ),
        crate::validator::LatheZZeroMode::RawFrontFace => (
            "front_face",
            "Raw Front",
            format!("{work_offset} Z0 = raw front face (Z0.000)"),
        ),
        crate::validator::LatheZZeroMode::JawStop => (
            "jaw_stop",
            "Jaw Stop",
            format!("{work_offset} Z0 = chuck jaw stop (Z0.000, back datum)"),
        ),
        crate::validator::LatheZZeroMode::BackFace => (
            "back_face",
            "Back Face",
            format!("{work_offset} Z0 = part back face (Z0.000, back datum)"),
        ),
        crate::validator::LatheZZeroMode::ChuckFace => (
            "chuck_face",
            "Chuck Face",
            format!("{work_offset} Z0 = chuck face (Z0.000, back datum)"),
        ),
    };

    let (z_span_line, z_span_mm) = if is_back_datum {
        let len = r3(z_max.max(stick_out));
        (Some([[r, 0.0, 0.0], [r, 0.0, len]]), Some(len))
    } else {
        let jaw_z = r3(jaw_face_z_opt.unwrap_or(-stick_out));
        let len = r3((0.0 - jaw_z).abs().max(stick_out));
        (Some([[r, 0.0, jaw_z], [r, 0.0, 0.0]]), Some(len))
    };

    let (z_method, z_chip, z_owner, z_summary, z_formula, z_tol) = if has_probe_z {
        let probe_mv = sm.moves.iter().find(|m| m.kind == "probe_datum_z");
        let feat = probe_mv
            .and_then(|m| m.meta["feature"].as_str())
            .unwrap_or("front_face");
        let exp_z = probe_mv
            .and_then(|m| m.meta["expected_z_mm"].as_f64())
            .unwrap_or(0.0);
        let tol = probe_mv.and_then(|m| m.meta["tol_mm"].as_f64()).map(r3);
        (
            base_method.to_string(),
            "Probe Z0".to_string(),
            "machine_probe".to_string(),
            format!("Auto-probe {} at Z={:.3} -> {work_offset} Z0", feat.replace('_', " "), r3(exp_z)),
            Some(format!(
                "Probe {feat} Z={:.3}{} -> {work_offset} Z0.000",
                r3(exp_z),
                tol.map(|t| format!(" (±{t:.3}mm)")).unwrap_or_default()
            )),
            tol,
        )
    } else if has_bar_stop {
        let stop_z = sm
            .moves
            .iter()
            .find(|m| m.kind == "pause" && m.op_kind == "bar_stop")
            .and_then(|m| m.meta["z_mm"].as_f64())
            .unwrap_or(z_max);
        (
            "jaw_stop".to_string(),
            "Bar Stop".to_string(),
            "operator".to_string(),
            format!("Pull bar against turret bar stop at Z={:.3} & clamp -> {work_offset} Z0", r3(stop_z)),
            Some(format!(
                "Bar stop Z={:.3} -> {work_offset} Z0.000 (stick-out {:.2} mm)",
                r3(stop_z),
                r3(stick_out)
            )),
            None,
        )
    } else if has_g52_shift {
        let sz = r3(sm.g52_shift.unwrap()[2]);
        (
            base_method.to_string(),
            format!("G52 Z{sz:.2}"),
            "machine".to_string(),
            format!("Automatic G52 Z{sz:.3} shift from {work_offset} for remaining bar stock"),
            Some(format!("{work_offset} + G52 Z{sz:.3} -> new Z0.000")),
            None,
        )
    } else {
        let owner = if matches!(
            z_zero_mode,
            crate::validator::LatheZZeroMode::JawStop | crate::validator::LatheZZeroMode::ChuckFace
        ) {
            "fixture"
        } else {
            "operator"
        };
        let formula = if is_back_datum {
            format!(
                "{work_offset} Z0 = {} · front face at Z+{:.3} mm",
                z_zero_mode.header_label(),
                r3(z_max)
            )
        } else if setup_face_alw > 1e-4 {
            format!(
                "Face {:.3} mm allowance -> {work_offset} Z0.000 (stick-out {:.2} mm)",
                r3(setup_face_alw),
                r3(stick_out)
            )
        } else {
            format!(
                "{work_offset} Z0.000 = {} (stick-out {:.2} mm)",
                z_zero_mode.header_label(),
                r3(stick_out)
            )
        };
        (
            base_method.to_string(),
            base_chip.to_string(),
            owner.to_string(),
            base_summary,
            Some(formula),
            None,
        )
    };

    let z_axis = AxisReference {
        axis: "z".into(),
        label: "Z0 (Face)".into(),
        chip: z_chip,
        phase: "pre_cut".into(),
        method: z_method,
        owner: z_owner,
        summary: z_summary,
        formula: z_formula,
        check_span_mm: z_span_mm,
        check_tol_mm: z_tol,
        check_note: None,
        datum_tags: Vec::new(),
        touch_points: vec![TouchPointRef {
            index: 1,
            label: "Z = 0.000".into(),
            xyz: [r, 0.0, 0.0],
            normal: [0.0, 0.0, if is_back_datum { 1.0 } else { -1.0 }],
        }],
        span_line: z_span_line,
        midpoint: None,
        highlight_edge: None,
        highlight_plane_z: Some(0.0),
        active_from_segment: locate_at_segment.unwrap_or(0),
    };

    SetupReferencingPlan {
        work_offset,
        pickup_mode,
        has_preliminary_cut: false,
        preliminary_cut_label: None,
        locate_at_segment,
        pre_cut_xy_note: None,
        axes: vec![x_axis, z_axis],
    }
}

#[cfg(test)]
mod tests {
    use crate::{compile_program_full, simulate_source};
    use std::path::PathBuf;

    fn example(name: &str) -> String {
        let mut p = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        p.push("examples");
        p.push(name);
        std::fs::read_to_string(p).expect("read example")
    }

    fn decode_heights_b64(b64: &str, scale: f64) -> Vec<f64> {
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
        raw.chunks_exact(2)
            .map(|c| i16::from_le_bytes([c[0], c[1]]) as f64 * scale)
            .collect()
    }

    #[test]
    fn all_four_golden_examples_simulate_with_zero_collisions_high_and_ultra() {
        for res_name in ["high", "ultra"] {
            for name in [
                "drive_shaft_lathe.cnc",
                "sensor_bracket_mill3.cnc",
                "drive_shaft_op2_flats.cnc",
                "clamp_swap_plate_mill3.cnc",
            ] {
                let src = example(name);
                let res = compile_program_full(&src, None, None, None, None, Some(res_name));
                assert!(res.ok, "{name} ({res_name}) failed compile:\n{}", res.validation.format_human());
                let sim = res.simulation.expect("simulation present");
                assert!(
                    sim.ok && sim.collision_count == 0,
                    "{name} ({res_name}) had unexpected collisions: {:?}",
                    sim.collisions
                );
                assert!(!sim.setups.is_empty());
                assert!(!sim.setups[0].segments.is_empty());
            }
        }
    }

    #[test]
    fn sensor_bracket_high_res_pocket_cleared_and_center_boss_intact() {
        let src = example("sensor_bracket_mill3.cnc");
        let res = compile_program_full(&src, None, None, None, None, Some("high"));
        assert!(res.ok, "{}", res.validation.format_human());
        let sim = res.simulation.unwrap();
        let mill = sim.setups[0].mill.as_ref().unwrap();
        assert_eq!(mill.resolution, "high");
        // Area-preserving 2D cell budget (~224^2 = 50,176 cells) with isotropic cells
        let total_cells = mill.nx * mill.ny;
        assert!(
            total_cells >= 48_000 && total_cells <= 52_500,
            "Expected ~224^2 cell budget, got {}x{} = {}",
            mill.nx,
            mill.ny,
            total_cells
        );
        assert!(mill.nx >= 250 && mill.nx <= 300, "nx={}", mill.nx);
        assert!(mill.ny >= 170 && mill.ny <= 200, "ny={}", mill.ny);
        let z_grid = decode_heights_b64(&mill.final_z_b64, mill.height_scale);
        assert_eq!(z_grid.len(), mill.nx * mill.ny);

        let sample_z = |wx: f64, wy: f64| -> f64 {
            let ix = (((wx - mill.stock_min[0]) / (mill.stock_max[0] - mill.stock_min[0])) * mill.nx as f64)
                .floor()
                .clamp(0.0, (mill.nx - 1) as f64) as usize;
            let iy = (((wy - mill.stock_min[1]) / (mill.stock_max[1] - mill.stock_min[1])) * mill.ny as f64)
                .floor()
                .clamp(0.0, (mill.ny - 1) as f64) as usize;
            z_grid[iy * mill.nx + ix]
        };

        // Center boss top (0, 0) must stand tall at Z = 0mm (untouched by pocket clearing!)
        let boss_z = sample_z(0.0, 0.0);
        assert!(boss_z.abs() < 0.05, "Center boss should stand at Z=0mm, got {boss_z}");

        // Pocket floor at (30, 0) and (-30, 0) must be cleared down to Z = -12mm (plus 0.15mm floor allow = -11.85mm)
        let pocket_r = sample_z(30.0, 0.0);
        let pocket_l = sample_z(-30.0, 0.0);
        assert!(pocket_r < -11.5, "Right pocket floor not cleared: {pocket_r}");
        assert!(pocket_l < -11.5, "Left pocket floor not cleared: {pocket_l}");

        // Outer waste outside R8 bracket corner at (72, 47) must be cut down to carrier tab (-22.5mm)
        let corner_waste = sample_z(72.0, 47.0);
        assert!(corner_waste < -20.0, "Outer corner waste not cleared: {corner_waste}");
    }

    #[test]
    fn mill_rapid_into_stock_triggers_sim01_with_exact_line_and_coords() {
        let src = r#"clearnc v1
program "RapidCrash" { flavor: mill_3axis, units: metric, material: "6061-T6", author: engineer }
stock { form: block, size: (100mm, 100mm, 25mm) }
tools { tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true } }
contour p { rect center: (0mm, 0mm), size: (40mm, 40mm) }
setup "S1" (axis: +Z) {
  datum { x_zero: center, y_zero: center, z_zero: top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "BuriedPocket" {
    pocket { tool: em10, boundary: p, z_top: -6mm, z_bottom: -12mm, step_down: 3mm, speed: 8000 rpm, feed: 1200 mm/min }
  }
}
"#;
        // 1. After Issue #33, the compiler's cleared-depth rapid safety floor protects buried pockets cleanly.
        let safe_res = compile_program_full(src, None, None, None, None, Some("standard"));
        assert!(safe_res.ok, "Expected buried pocket to compile safely with cleared-depth rapid floor");

        // 2. Inject a rapid G00 plunge straight into uncut stock (Z = -4mm) to verify CNC-SIM01 detection
        //    reports exact source line and in-stock Z coordinates.
        let ast = crate::parser::parse(src).expect("parse");
        let mut rep = crate::ValidationReport::default();
        let exp = crate::expander::expand_program(&ast, &mut rep);
        let mut plan = safe_res.motion_plan.expect("motion plan");
        let moves = &mut plan.setups[0].moves;
        let xy_pos_idx = moves
            .iter()
            .position(|m| m.kind == "rapid" && (m.x.is_some() || m.y.is_some()))
            .expect("initial XY rapid");
        let mut bad_rapid = moves[xy_pos_idx].clone();
        bad_rapid.x = None;
        bad_rapid.y = None;
        bad_rapid.z = Some(-4.0);
        bad_rapid.source_line = 10;
        moves.insert(xy_pos_idx + 1, bad_rapid);

        let sim = super::simulate_program_with_resolution(&exp, &plan, super::SimResolution::Standard);
        assert!(!sim.ok, "Expected injected rapid crash into stock to fail simulation");
        let hit = sim
            .collisions
            .iter()
            .find(|c| c.code == "CNC-SIM01")
            .expect("Expected CNC-SIM01 rapid-into-stock collision");
        assert_eq!(hit.source_line, 10);
        assert!(hit.z < 0.0, "Crash Z should be inside stock (< 0), got {}", hit.z);
    }

    #[test]
    fn mill_shank_burial_and_clamp_hit_trigger_sim03_and_sim02() {
        let src = r#"clearnc v1
program "ShankAndClamp" { flavor: mill_3axis, units: metric, material: "6061-T6", author: engineer }
stock { form: block, size: (140mm, 100mm, 30mm) }
tools {
  tool short_em { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 8mm, reach: 30mm, center_cutting: true }
  tool drill_6  { type: twist_drill, dia: 6mm, max_depth: 30mm }
}
contour p { rect center: (0mm, 0mm), size: (40mm, 40mm) }
setup "S1" (axis: +Z) {
  workholding {
    type: strap_clamps
    keep_out: [clamp(name: "left_c", center: (-50mm, 0mm), size: (25mm, 30mm), z_top: 15mm)]
  }
  datum { x_zero: center, y_zero: center, z_zero: top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "DeepPocket" {
    pocket { tool: short_em, boundary: p, z_top: 0mm, z_bottom: -15mm, step_down: 5mm, speed: 8000 rpm, feed: 1000 mm/min }
  }
  step "HitClamp" {
    drill { tool: drill_6, at: [(-50mm, 0mm)], z_top: 0mm, depth: 10mm, speed: 4000 rpm, feed: 400 mm/min }
  }
}
"#;
        let (_, sim_opt, _) = simulate_source(src);
        let sim = sim_opt.expect("simulation should run");
        let sim03 = sim.collisions.iter().find(|c| c.code == "CNC-SIM03").expect("Expected CNC-SIM03 shank hit");
        assert_eq!(sim03.source_line, 17);
        let sim02 = sim.collisions.iter().find(|c| c.code == "CNC-SIM02").expect("Expected CNC-SIM02 clamp hit");
        assert_eq!(sim02.source_line, 20);
        assert!((sim02.x - (-50.0)).abs() < 1.0);
    }

    #[test]
    fn lathe_chuck_hit_and_rapid_crash_trigger_sim02_and_sim01() {
        let src = r#"clearnc v1
program "LatheCrash" { flavor: lathe, units: metric, material: "EN8", author: engineer }
stock { form: round_bar, dia: 45mm, stick_out: 80mm }
tools {
  tool od_f { type: od_turn, insert: "VNMG160404" }
}
profile bad_od (side: od) {
  start dia 20mm, z -15mm
  line  dia 20mm, z -62mm
}
setup "Op1" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -60mm }
  safety { safe_index: (dia 150mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "CrashTurn" {
    turn_finish { tool: od_f, profile: bad_od, speed: 180 m/min, feed: 0.12 mm/rev }
  }
}
"#;
        let (rep, sim_opt, _) = simulate_source(src);
        assert!(!rep.ok());
        let sim = sim_opt.expect("lathe sim present");
        let sim01 = sim.collisions.iter().find(|c| c.code == "CNC-SIM01").expect("Expected CNC-SIM01 rapid into bar");
        assert_eq!(sim01.source_line, 15);
        assert!(sim01.dia.unwrap() < 45.0);
        let sim02 = sim.collisions.iter().find(|c| c.code == "CNC-SIM02").expect("Expected CNC-SIM02 chuck hit");
        assert_eq!(sim02.source_line, 15);
        assert!(sim02.z <= -60.0);
    }

    #[test]
    fn lathe_bar_stock_extends_through_chuck_jaw_grip_zone() {
        let src = example("drive_shaft_lathe.cnc");
        let res = compile_program_full(&src, None, None, None, None, Some("high"));
        assert!(res.ok, "{}", res.validation.format_human());
        let sim = res.simulation.expect("simulation present");
        assert!(sim.ok && sim.collision_count == 0, "Unexpected collisions: {:?}", sim.collisions);
        let lathe = sim.setups[0].lathe.as_ref().expect("lathe sim data");
        let jaw_face = lathe.jaw_face_z_mm.expect("jaw_face_z_mm present");
        let grip_len = lathe.grip_len_mm;
        assert!(
            lathe.z_min_mm <= jaw_face - grip_len + 0.01,
            "Expected z_min_mm ({}) <= jaw_face ({}) - grip_len ({})",
            lathe.z_min_mm,
            jaw_face,
            grip_len
        );
        let mut grip_bins = 0usize;
        for (i, &z) in lathe.z_bins.iter().enumerate() {
            if z >= jaw_face - grip_len && z <= jaw_face {
                grip_bins += 1;
                assert!(
                    (lathe.initial_od_r[i] - 22.5).abs() < 0.05 && lathe.initial_id_r[i] == 0.0,
                    "Expected solid initial bar inside chuck at z={z}, got od={} id={}",
                    lathe.initial_od_r[i],
                    lathe.initial_id_r[i]
                );
                assert!(
                    (lathe.final_od_r[i] - 22.5).abs() < 0.05 && lathe.final_id_r[i] == 0.0,
                    "Expected solid remaining bar stub inside chuck at z={z}, got od={} id={}",
                    lathe.final_od_r[i],
                    lathe.final_id_r[i]
                );
            }
        }
        assert!(grip_bins > 100, "Expected high-res bins inside 25mm jaw grip zone, got {grip_bins}");
    }

    #[test]
    fn cad_mill_events_accurate_for_sensor_bracket_clamp_swap_and_flats() {
        use super::{CadContour2D, CadMillEvent};
        use std::collections::HashSet;

        // 1. Sensor_Bracket_VMC (Op 1 & Op 2, both batched & strict)
        for opt_flag in [Some(true), Some(false)] {
            let src = example("sensor_bracket_mill3.cnc");
            let res = compile_program_full(&src, Some("mitsubishi_m80"), None, None, opt_flag, Some("standard"));
            assert!(res.ok, "{}", res.validation.format_human());
            let sim = res.simulation.unwrap();

            // Setup 1
            let m1 = sim.setups[0].mill.as_ref().unwrap();
            let cad1 = m1.cad.as_ref().expect("Op 1 cad model");
            assert_eq!(cad1.stock_form, "block");
            assert!(cad1.events.iter().any(|e| matches!(e, CadMillEvent::Face { z_new, .. } if z_new.abs() < 0.01)));
            // Pocket with center_boss island
            let has_boss_pocket = cad1.events.iter().any(|e| match e {
                CadMillEvent::Pocket { boundary, islands, .. } => {
                    matches!(boundary, CadContour2D::Rect { w, h, corner_rad, .. } if (*w - 96.0).abs() < 0.1 && (*h - 54.0).abs() < 0.1 && (*corner_rad - 4.0).abs() < 0.1)
                        && islands.iter().any(|i| matches!(i, CadContour2D::Circle { dia, .. } if (*dia - 26.0).abs() < 0.1))
                }
                _ => false,
            });
            assert!(has_boss_pocket, "Op 1 missing pocket with Ø26 center_boss island");
            // Outer profile R8 (never overwritten by center_boss!)
            let outer_events: Vec<_> = cad1.events.iter().filter(|e| matches!(e, CadMillEvent::OuterProfile { .. })).collect();
            assert!(!outer_events.is_empty());
            for oe in &outer_events {
                if let CadMillEvent::OuterProfile { contour, .. } = oe {
                    assert!(
                        matches!(contour, CadContour2D::Rect { w, h, corner_rad, .. } if (*w - 140.0).abs() < 0.1 && (*h - 90.0).abs() < 0.1 && (*corner_rad - 8.0).abs() < 0.1),
                        "Unexpected outer profile contour: {contour:?}"
                    );
                }
            }
            // 8 spot + 8 drill + 8 tap holes with distinct progressive at_segment
            let holes: Vec<_> = cad1.events.iter().filter_map(|e| match e {
                CadMillEvent::Hole { at_segment, hole_kind, dia, tip_angle_deg, .. } => {
                    Some((*at_segment, hole_kind.as_str(), *dia, *tip_angle_deg))
                }
                _ => None,
            }).collect();
            assert_eq!(holes.iter().filter(|h| h.1 == "spot" && (h.3 - 90.0).abs() < 0.1).count(), 8);
            assert_eq!(holes.iter().filter(|h| h.1 == "drill" && (h.2 - 5.0).abs() < 0.1 && (h.3 - 118.0).abs() < 0.1).count(), 8);
            assert_eq!(holes.iter().filter(|h| h.1 == "tap" && (h.2 - 6.0).abs() < 0.1 && (h.3 - 180.0).abs() < 0.1).count(), 8);
            let uniq_segs: HashSet<usize> = holes.iter().map(|h| h.0).collect();
            assert_eq!(uniq_segs.len(), 24, "Every hole event must have a distinct at_segment");
            // 2 edge breaks (outside + inside)
            let ebs: Vec<_> = cad1.events.iter().filter(|e| matches!(e, CadMillEvent::EdgeBreak { .. })).collect();
            assert_eq!(ebs.len(), 2);

            // Setup 2: progressive facing + outer edge break
            let m2 = sim.setups[1].mill.as_ref().unwrap();
            let cad2 = m2.cad.as_ref().expect("Op 2 cad model");
            let faces2: Vec<_> = cad2.events.iter().filter(|e| matches!(e, CadMillEvent::Face { .. })).collect();
            assert!(faces2.len() >= 2, "Op 2 should emit progressive face passes");
            assert!(cad2.events.iter().any(|e| matches!(e, CadMillEvent::EdgeBreak { side, .. } if side == "outside")));
        }

        // 2. Fixture_Plate_ClampSwap: 6 drill + 4 tap holes (4 drill + 4 tap before M00, 2 drill after M00)
        let clamp_src = example("clamp_swap_plate_mill3.cnc");
        let clamp_res = compile_program_full(&clamp_src, Some("mitsubishi_m80"), None, None, Some(true), Some("standard"));
        assert!(clamp_res.ok, "{}", clamp_res.validation.format_human());
        let clamp_sim = clamp_res.simulation.unwrap();
        let pause_seg = clamp_sim.setups[0]
            .segments
            .iter()
            .position(|s| s.kind == "pause")
            .expect("pause segment");
        let clamp_cad = clamp_sim.setups[0].mill.as_ref().unwrap().cad.as_ref().unwrap();
        let mut pre_drills = 0;
        let mut post_drills = 0;
        let mut taps = 0;
        for ev in &clamp_cad.events {
            if let CadMillEvent::Hole { at_segment, hole_kind, .. } = ev {
                if hole_kind == "drill" {
                    if *at_segment < pause_seg {
                        pre_drills += 1;
                    } else {
                        post_drills += 1;
                    }
                } else if hole_kind == "tap" {
                    assert!(*at_segment < pause_seg);
                    taps += 1;
                }
            }
        }
        assert_eq!((pre_drills, post_drills, taps), (4, 2, 4));

        // 3. Drive_Shaft_Op2_Flats: cylinder_x + symmetric flat_cut events at y = +15 and y = -15
        let flats_src = example("drive_shaft_op2_flats.cnc");
        let flats_res = compile_program_full(&flats_src, Some("fanuc_mill"), None, None, Some(true), Some("standard"));
        assert!(flats_res.ok, "{}", flats_res.validation.format_human());
        let flats_sim = flats_res.simulation.unwrap();
        let flats_cad = flats_sim.setups[0].mill.as_ref().unwrap().cad.as_ref().unwrap();
        assert_eq!(flats_cad.stock_form, "cylinder_x");
        assert_eq!(flats_cad.stock_dia_mm, Some(42.0));
        let pos_flats = flats_cad.events.iter().filter(|e| matches!(e, CadMillEvent::FlatCut { y_plane, .. } if (*y_plane - 15.0).abs() < 0.1)).count();
        let neg_flats = flats_cad.events.iter().filter(|e| matches!(e, CadMillEvent::FlatCut { y_plane, .. } if (*y_plane + 15.0).abs() < 0.1)).count();
        assert!(pos_flats >= 6 && neg_flats >= 6, "Expected progressive flat cuts on both sides, got +15:{pos_flats} -15:{neg_flats}");
    }

    #[test]
    fn bearing_mount_plate_two_sided_manual_and_probe_modes_and_cad_carryover() {
        use crate::{compile_program_with_all_options, CompiledGcode};

        let src = example("bearing_plate_two_sided_mill3.cnc");

        // 1. Plan 1 Deck-and-Reseat in Manual Pickup mode (has_probe: false)
        let man = compile_program_with_all_options(
            &src,
            Some("mitsubishi_m80"),
            None,
            None,
            Some(true),
            Some("high"),
            Some(false),
        );
        assert!(man.ok, "Manual mode failed:\n{}", man.validation.format_human());
        let man_sim = man.simulation.as_ref().expect("manual simulation");
        assert!(man_sim.ok && man_sim.collision_count == 0, "Manual collisions: {:?}", man_sim.collisions);
        assert_eq!(man_sim.setups.len(), 2);

        let Some(CompiledGcode::Setups(ref man_nc)) = man.gcode else {
            panic!("expected VMC setups");
        };
        let op2_man_nc = &man_nc["setup_2"];
        assert!(op2_man_nc.contains("G55"), "Op 2 NC should use G55:\n{op2_man_nc}");
        assert!(op2_man_nc.contains("M00 (RECLAMP: RE-SEAT ON EXPOSED FINISHED WALLS)"), "Missing reclamp M00:\n{op2_man_nc}");
        assert!(op2_man_nc.contains("M00 (CONFIRM G55 DATUM LOCATED BEFORE CUTTING OP 2)"), "Missing locate_datum M00:\n{op2_man_nc}");
        assert!(!op2_man_nc.contains("G65"), "Manual mode must NOT emit Renishaw G65 probe cycles:\n{op2_man_nc}");

        let op2_man_mill = man_sim.setups[1].mill.as_ref().expect("Op 2 mill data");
        assert_eq!(op2_man_mill.work_offset, "G55");
        assert!(op2_man_mill.reseat_at_segment.is_some(), "Plan 1 must emit reseat_at_segment");
        assert_eq!(op2_man_mill.vise_stop_x_mm, Some(-75.0));
        let handoff_man = op2_man_mill.handoff.as_ref().expect("Op 2 manual handoff");
        assert_eq!(handoff_man.mode, "manual");
        assert_eq!(handoff_man.work_offset, "G55");
        assert_eq!(handoff_man.from_datum, "D_CENTER_BORE");
        assert!(handoff_man.checklist.len() >= 3);
        assert!(!man_sim.setups[1].segments.iter().any(|s| s.kind == "probe"));
        let cps: Vec<_> = man_sim.setups[1].segments.iter().filter_map(|s| s.checkpoint.as_ref()).collect();
        assert_eq!(cps.len(), 2, "Expected reclamp + locate_datum interactive checkpoints");

        let cad2 = op2_man_mill.cad.as_ref().expect("Op 2 CAD model");
        assert!(cad2.inherited_outer.is_some(), "Op 2 should inherit Op 1 outer_profile");
        assert_eq!(cad2.inherited_z_split, Some(0.0));
        assert_eq!(cad2.inherited_bottom_pockets.len(), 2, "Expected 2 flipped relief pockets on Op 2 underside");
        for bp in &cad2.inherited_bottom_pockets {
            assert!((bp.z_bottom - (-20.0)).abs() < 0.05);
            assert!((bp.z_top - (-12.0)).abs() < 0.05);
        }
        assert!(
            cad2.inherited_through_holes.iter().any(|h| (h.dia - 32.0).abs() < 0.1 && h.x.abs() < 0.1 && h.y.abs() < 0.1),
            "Expected inherited Ø32mm central through-bore, got {:?}",
            cad2.inherited_through_holes
        );

        // 2. Plan 1 Deck-and-Reseat in With Probe mode (has_probe: true)
        let prb = compile_program_with_all_options(
            &src,
            Some("mitsubishi_m80"),
            None,
            None,
            Some(true),
            Some("high"),
            Some(true),
        );
        assert!(prb.ok, "Probe mode failed:\n{}", prb.validation.format_human());
        let prb_sim = prb.simulation.as_ref().expect("probe simulation");
        assert!(prb_sim.ok && prb_sim.collision_count == 0, "Probe collisions: {:?}", prb_sim.collisions);

        let Some(CompiledGcode::Setups(ref prb_nc)) = prb.gcode else {
            panic!("expected VMC setups");
        };
        let op2_prb_nc = &prb_nc["setup_2"];
        assert!(op2_prb_nc.contains("G55"), "Op 2 probe NC should use G55:\n{op2_prb_nc}");
        assert!(op2_prb_nc.contains("G65 P9832"), "Missing Renishaw probe ON:\n{op2_prb_nc}");
        assert!(op2_prb_nc.contains("G65 P9814 D32. H0.05 S55"), "Missing Renishaw bore probe:\n{op2_prb_nc}");
        assert!(op2_prb_nc.contains("G65 P9811 Z0. S55"), "Missing Renishaw fresh-faced Z0 probe:\n{op2_prb_nc}");
        assert!(op2_prb_nc.contains("G65 P9833"), "Missing Renishaw probe OFF:\n{op2_prb_nc}");

        let probe_segs = prb_sim.setups[1]
            .segments
            .iter()
            .filter(|s| s.kind == "probe" && s.op_kind == "locate_datum")
            .count();
        assert!(probe_segs >= 8, "Expected 3D probe touch segments, got {probe_segs}");
        let op2_prb_mill = prb_sim.setups[1].mill.as_ref().expect("Op 2 probe mill data");
        assert_eq!(op2_prb_mill.handoff.as_ref().unwrap().mode, "probe");

        // 3. Plan 2 (Manifold_Block_FlushWall), Plan 3 (Large_Plate_Strap_G68), Plan 4 (Curved_Link_DowelPins)
        for ex_name in [
            "manifold_flush_wall_mill3.cnc",
            "large_plate_strap_g68_mill3.cnc",
            "curved_link_dowel_pins_mill3.cnc",
        ] {
            for hp in [false, true] {
                let s = example(ex_name);
                let res = compile_program_with_all_options(
                    &s,
                    Some("mitsubishi_m80"),
                    None,
                    None,
                    Some(true),
                    Some("high"),
                    Some(hp),
                );
                assert!(res.ok, "{ex_name} (has_probe={hp}) failed:\n{}", res.validation.format_human());
                let sim = res.simulation.as_ref().expect("sim present");
                assert!(
                    sim.ok && sim.collision_count == 0,
                    "{ex_name} (has_probe={hp}) had collisions: {:?}",
                    sim.collisions
                );
                assert_eq!(sim.setups.len(), 2);
                let m1 = sim.setups[0].mill.as_ref().unwrap();
                let m2 = sim.setups[1].mill.as_ref().unwrap();
                assert_eq!(m2.work_offset, "G55");

                if ex_name == "manifold_flush_wall_mill3.cnc" {
                    assert_eq!(m1.toe_clamps.len(), 2, "Plan 2 Op 1 must emit 2 toe_clamps");
                    assert!(m1.clamps.is_empty(), "Plan 2 Op 1 toe_clamps should not duplicate into strap clamps");
                    assert!(m2.reseat_at_segment.is_none(), "Plan 2 Op 2 needs zero re-clamp");
                    assert!(!m2.cad.as_ref().unwrap().inherited_through_holes.is_empty());
                } else if ex_name == "large_plate_strap_g68_mill3.cnc" {
                    let Some(CompiledGcode::Setups(ref nc_map)) = res.gcode else { panic!("nc") };
                    let nc2 = &nc_map["setup_2"];
                    if hp {
                        assert!(nc2.contains("G65 P9843"), "Plan 3 Probe must emit 2-pt angle probe:\n{nc2}");
                        assert!(nc2.contains("G68 X0. Y0. R#189"), "Plan 3 Probe must emit G68 rotation:\n{nc2}");
                        assert!(nc2.contains("G69 (CANCEL COORD ROTATION)"), "Plan 3 Probe must emit G69 cancel:\n{nc2}");
                        assert!(
                            m2.datum_markers.iter().any(|d| d.kind == "edge_angle" && d.g68_active),
                            "Plan 3 Probe should emit active G68 edge_angle marker"
                        );
                    } else {
                        assert!(!nc2.contains("\nG68 "), "Plan 3 Manual mode must NOT emit G68 command:\n{nc2}");
                        assert!(!nc2.contains("\nG65 "), "Plan 3 Manual mode must NOT emit G65 command:\n{nc2}");
                    }
                } else if ex_name == "curved_link_dowel_pins_mill3.cnc" {
                    let sp = m2.subplate.as_ref().expect("Plan 4 Op 2 must emit subplate");
                    assert_eq!(sp.pins.len(), 2, "Plan 4 Op 2 must emit 2 dowel pins");
                    assert!(m2.datum_markers.iter().filter(|d| d.kind == "dowel_pin").count() == 2);
                    assert_eq!(m2.cad.as_ref().unwrap().inherited_through_holes.len(), 2);
                }
            }
        }

        // 4. Plan 5: Sensor_Bracket_VMC Op 2 emits stepped soft_jaw_contour + inherited underside pocket
        let brk = compile_program_with_all_options(
            &example("sensor_bracket_mill3.cnc"),
            Some("mitsubishi_m80"),
            None,
            None,
            Some(true),
            Some("standard"),
            Some(false),
        );
        assert!(brk.ok, "{}", brk.validation.format_human());
        let brk_m2 = brk.simulation.unwrap().setups[1].mill.clone().unwrap();
        assert!(brk_m2.soft_jaw_contour.is_some(), "Plan 5 must emit soft_jaw_contour");
        assert_eq!(brk_m2.soft_jaw_depth_mm, Some(10.0));
        let brk_cad2 = brk_m2.cad.unwrap();
        assert!(brk_cad2.inherited_outer.is_some());
        assert_eq!(brk_cad2.inherited_z_split, Some(0.0));
        assert_eq!(brk_cad2.inherited_bottom_pockets.len(), 1);
    }

    #[test]
    fn safety_rules_m13_overhang_and_buried_bore_and_m14_unlocked_rotation() {
        use crate::validate_source;

        // 1. CNC-M13a: Overhanging raw carrier tab blocks reseat_on_finished_walls & fixed_jaw before decking
        let bad_overhang = r#"clearnc v1
program "OverhangCrash" { flavor: mill_3axis, units: metric, material: "6061-T6", author: engineer }
stock { form: block, size: (156mm, 106mm, 26mm) }
tools {
  tool em12 { type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 28mm, reach: 45mm, center_cutting: true }
  tool prb  { type: touch_probe, tip_dia: 6mm, reach: 60mm }
}
contour outer { rect center: (0mm, 0mm), size: (150mm, 100mm), corner_rad: 8mm }
contour bore_c { circle center: (0mm, 0mm), dia: 32mm }
setup "Op 1" (axis: +Z) {
  datum { x_zero: center, y_zero: center, z_zero: top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "OuterAndBlindBore" {
    profile_outside { tool: em12, contour: outer, datum_tags: ["D_REAR_WALL", "D_LEFT_WALL"], z_top: 0mm, z_bottom: -20.5mm, step_down: 5mm, speed: 8000 rpm, feed: 1400 mm/min }
    pocket { tool: em12, boundary: bore_c, datum_tag: "D_BORE", z_top: 0mm, z_bottom: -21mm, step_down: 5mm, speed: 8000 rpm, feed: 1400 mm/min }
  }
}
setup "Op 2" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "180deg_about_x", parallels_top_z: -20mm }
  datum { work_offset: "G55", part_thickness: 20mm, x_zero: datum_bore, y_zero: datum_bore, z_zero: top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "IllegalReseatBeforeDecking" {
    reclamp { action: reseat_on_finished_walls, seats: [seat(feature: "D_REAR_WALL", against: fixed_jaw)], instruction: "Try to reseat with tab still on" }
  }
  step "IllegalLocateBeforeDecking" {
    locate_datum { work_offset: "G55", xy: bore(datum: "D_BORE", dia: 32mm), rotation: fixed_jaw(datum: "D_REAR_WALL"), z: fresh_faced_top(z: 0mm), probe_tool: prb }
  }
}
"#;
        let (rep_m13, _) = validate_source(bad_overhang);
        assert!(!rep_m13.ok());
        let m13_errs: Vec<_> = rep_m13
            .diagnostics
            .iter()
            .filter(|d| d.code == "CNC-M13" && d.rule == "datum_not_accessible_or_overhang")
            .collect();
        assert!(
            m13_errs.len() >= 3,
            "Expected CNC-M13 for premature reseat, premature fixed_jaw, AND buried bore, got:\n{}",
            rep_m13.format_human()
        );

        // 2. CNC-M14: rotation: none_axisymmetric with off-center pocket
        let bad_m14 = r#"clearnc v1
program "UnlockedRotation" { flavor: mill_3axis, units: metric, material: "6061-T6", author: engineer }
stock { form: block, size: (120mm, 120mm, 20mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }
  tool prb  { type: touch_probe, tip_dia: 6mm, reach: 60mm }
}
contour bore_c { circle center: (0mm, 0mm), dia: 32mm }
contour off_pkt { rect center: (35mm, 0mm), size: (24mm, 24mm), corner_rad: 4mm }
setup "Op 1" (axis: +Z) {
  datum { x_zero: center, y_zero: center, z_zero: top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Bore" {
    pocket { tool: em10, boundary: bore_c, datum_tag: "D_BORE", z_top: 0mm, z_bottom: -21mm, step_down: 5mm, speed: 8000 rpm, feed: 1200 mm/min }
  }
}
setup "Op 2" (axis: -Z) {
  workholding { type: strap_clamps, from_setup: 1, flip: "180deg_about_x" }
  datum { work_offset: "G55", part_thickness: 20mm, x_zero: datum_bore, y_zero: datum_bore, z_zero: top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "LocateUnlocked" {
    locate_datum { work_offset: "G55", xy: bore(datum: "D_BORE", dia: 32mm), rotation: none_axisymmetric, z: surface(at: (40mm, 0mm), expected_z: 0mm), probe_tool: prb }
  }
  step "OffCenterCut" {
    pocket { tool: em10, boundary: off_pkt, z_top: 0mm, z_bottom: -5mm, step_down: 5mm, speed: 8000 rpm, feed: 1200 mm/min }
  }
}
"#;
        let (rep_m14, _) = validate_source(bad_m14);
        assert!(!rep_m14.ok());
        assert!(
            rep_m14.diagnostics.iter().any(|d| d.code == "CNC-M14" && d.rule == "rotation_not_locked"),
            "Expected CNC-M14 rotation_not_locked, got:\n{}",
            rep_m14.format_human()
        );
    }

    #[test]
    fn guided_macro_capture_mode_emits_custom_macro_b_g10_and_g68_with_zero_collisions() {
        use crate::{compile_program_with_pickup_mode, CompiledGcode};

        // 1. Bearing_Mount_Plate_DeckReseat in guided_macro mode
        let brg_src = example("bearing_plate_two_sided_mill3.cnc");
        let brg = compile_program_with_pickup_mode(
            &brg_src,
            Some("mitsubishi_m80"),
            None,
            None,
            Some(true),
            Some("high"),
            None,
            Some("guided_macro"),
        );
        assert!(brg.ok, "Bearing plate guided_macro failed:\n{}", brg.validation.format_human());
        let brg_sim = brg.simulation.as_ref().expect("sim");
        assert!(brg_sim.ok && brg_sim.collision_count == 0, "Collisions: {:?}", brg_sim.collisions);
        let Some(CompiledGcode::Setups(ref brg_nc)) = brg.gcode else { panic!("nc") };
        let op2_brg = &brg_nc["setup_2"];
        for tok in ["#3006=1", "#5021", "#5022", "#5023", "G10 L2 P2", "#3000=1"] {
            assert!(op2_brg.contains(tok), "Missing '{tok}' in Bearing guided_macro NC:\n{op2_brg}");
        }
        assert!(!op2_brg.contains("G65"), "Guided macro mode must not require Renishaw G65:\n{op2_brg}");
        let brg_m2 = brg_sim.setups[1].mill.as_ref().unwrap();
        assert_eq!(brg_m2.handoff.as_ref().unwrap().mode, "guided_macro");
        assert!(
            brg_sim.setups[1]
                .segments
                .iter()
                .any(|s| s.checkpoint.as_ref().is_some_and(|c| c.kind == "guided_capture")),
            "Expected guided_capture checkpoint segment"
        );

        // 2. Large_Plate_Strap_G68 in guided_macro mode (2-point ATAN + G68 + G69!)
        let lg_src = example("large_plate_strap_g68_mill3.cnc");
        let lg = compile_program_with_pickup_mode(
            &lg_src,
            Some("mitsubishi_m80"),
            None,
            None,
            Some(true),
            Some("high"),
            None,
            Some("guided_macro"),
        );
        assert!(lg.ok, "Large plate guided_macro failed:\n{}", lg.validation.format_human());
        let lg_sim = lg.simulation.as_ref().expect("sim");
        assert!(lg_sim.ok && lg_sim.collision_count == 0, "Collisions: {:?}", lg_sim.collisions);
        let Some(CompiledGcode::Setups(ref lg_nc)) = lg.gcode else { panic!("nc") };
        let op2_lg = &lg_nc["setup_2"];
        for tok in [
            "#3006=1",
            "#5021",
            "#5022",
            "#5023",
            "G10 L2 P2",
            "#3000=1",
            "#3000=2",
            "ATAN",
            "G68 X0. Y0. R#189",
            "G69 (CANCEL COORD ROTATION)",
        ] {
            assert!(op2_lg.contains(tok), "Missing '{tok}' in Large Plate guided_macro NC:\n{op2_lg}");
        }
        let lg_m2 = lg_sim.setups[1].mill.as_ref().unwrap();
        assert_eq!(lg_m2.handoff.as_ref().unwrap().mode, "guided_macro");
        assert!(
            lg_m2.datum_markers.iter().any(|d| d.kind == "edge_angle" && d.g68_active),
            "Expected active G68 edge_angle marker in guided_macro mode"
        );
    }

    #[test]
    fn cross_setup_safety_rules_m10_m11_m12_block_invalid_programs() {
        use crate::validate_source;

        // 1. CNC-M10: missing datum_tag reference
        let bad_m10 = r#"clearnc v1
program "BadDatumRef" { flavor: mill_3axis, units: metric, material: "6061-T6", author: engineer }
stock { form: block, size: (120mm, 80mm, 20mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }
  tool prb  { type: touch_probe, tip_dia: 6mm, reach: 60mm }
}
contour p { rect center: (0mm, 0mm), size: (40mm, 40mm) }
setup "Op 1" (axis: +Z) {
  datum { x_zero: center, y_zero: center, z_zero: top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Pocket" {
    pocket { tool: em10, boundary: p, z_top: 0mm, z_bottom: -5mm, step_down: 5mm, speed: 8000 rpm, feed: 1000 mm/min }
  }
}
setup "Op 2" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "180deg_about_x" }
  datum { work_offset: "G55", xy_from_datum: "NON_EXISTENT_DATUM", part_thickness: 20mm, x_zero: datum_bore, y_zero: datum_bore, z_zero: top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Pickup" {
    datum_pickup { work_offset: "G55", from_datum: "NON_EXISTENT_DATUM", feature_type: bore, probe_tool: prb }
  }
}
"#;
        let (rep_m10, _) = validate_source(bad_m10);
        assert!(!rep_m10.ok());
        assert!(
            rep_m10.diagnostics.iter().any(|d| d.code == "CNC-M10" && d.rule == "missing_datum_reference"),
            "Expected CNC-M10 missing_datum_reference, got:\n{}",
            rep_m10.format_human()
        );

        // 2. CNC-M11: two-sided pocket breakthrough (12mm Op1 + 9mm Op2 >= 20mm - 0.5mm at overlapping XY after flip)
        let bad_m11 = r#"clearnc v1
program "Breakthrough" { flavor: mill_3axis, units: metric, material: "6061-T6", author: engineer }
stock { form: block, size: (120mm, 80mm, 20mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }
}
contour p_top { rect center: (0mm, 15mm), size: (40mm, 24mm) }
contour p_bot { rect center: (0mm, -15mm), size: (40mm, 24mm) }
setup "Op 1" (axis: +Z) {
  datum { x_zero: center, y_zero: center, z_zero: top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "TopPocket" {
    pocket { tool: em10, boundary: p_top, datum_tag: "D_POCKET", z_top: 0mm, z_bottom: -12mm, step_down: 4mm, speed: 8000 rpm, feed: 1000 mm/min }
  }
}
setup "Op 2" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "180deg_about_x" }
  datum { work_offset: "G55", part_thickness: 20mm, x_zero: center, y_zero: center, z_zero: top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "BackPocketCrash" {
    pocket { tool: em10, boundary: p_bot, z_top: 0mm, z_bottom: -9mm, step_down: 3mm, speed: 8000 rpm, feed: 1000 mm/min }
  }
}
"#;
        let (rep_m11, _) = validate_source(bad_m11);
        assert!(!rep_m11.ok());
        assert!(
            rep_m11.diagnostics.iter().any(|d| d.code == "CNC-M11" && d.rule == "cross_setup_breakthrough"),
            "Expected CNC-M11 cross_setup_breakthrough, got:\n{}",
            rep_m11.format_human()
        );

        // 3. CNC-M12: datum_pickup after cutting op + wrong probe_tool type
        let bad_m12 = r#"clearnc v1
program "BadPickupOrder" { flavor: mill_3axis, units: metric, material: "6061-T6", author: engineer }
stock { form: block, size: (120mm, 80mm, 20mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }
}
contour p { rect center: (0mm, 0mm), size: (40mm, 40mm) }
setup "Op 1" (axis: +Z) {
  datum { x_zero: center, y_zero: center, z_zero: top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Pocket" {
    pocket { tool: em10, boundary: p, datum_tag: "D_A", z_top: 0mm, z_bottom: -5mm, step_down: 5mm, speed: 8000 rpm, feed: 1000 mm/min }
  }
}
setup "Op 2" (axis: -Z) {
  datum { work_offset: "G55", x_zero: center, y_zero: center, z_zero: top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "CutFirst" {
    pocket { tool: em10, boundary: p, z_top: 0mm, z_bottom: -3mm, step_down: 3mm, speed: 8000 rpm, feed: 1000 mm/min }
  }
  step "LatePickup" {
    datum_pickup { work_offset: "G55", from_datum: "D_A", feature_type: bore, probe_tool: em10 }
  }
}
"#;
        let (rep_m12, _) = validate_source(bad_m12);
        assert!(!rep_m12.ok());
        let m12_count = rep_m12
            .diagnostics
            .iter()
            .filter(|d| d.code == "CNC-M12" && d.rule == "datum_pickup_order_or_probe")
            .count();
        assert_eq!(m12_count, 2, "Expected both order and probe_tool type CNC-M12 errors:\n{}", rep_m12.format_human());
    }

    #[test]
    fn concentric_annular_oring_groove_cuts_smooth_circular_rings_with_zero_mid_level_hops() {
        use crate::compile_program_with_all_options;

        let src = example("bearing_plate_two_sided_mill3.cnc");
        let res = compile_program_with_all_options(
            &src,
            Some("mitsubishi_m80"),
            None,
            None,
            Some(true),
            Some("high"),
            Some(false),
        );
        assert!(res.ok, "{}", res.validation.format_human());
        let sim = res.simulation.as_ref().expect("sim");
        assert!(sim.ok && sim.collision_count == 0, "Collisions: {:?}", sim.collisions);

        let op2 = &sim.setups[1];
        let oring_segs: Vec<_> = op2
            .segments
            .iter()
            .filter(|s| s.step_title.contains("O-ring"))
            .collect();
        assert!(!oring_segs.is_empty(), "Expected O-ring groove segments");

        // Group cutting moves by Z depth level and ensure zero rapid hops inside each Z level
        let mut cut_count = 0usize;
        let mut arc_count = 0usize;
        let mut active_z: Option<f64> = None;
        let mut z_levels_seen = 0usize;
        let mut saw_cut_in_level = false;

        for seg in &oring_segs {
            if matches!(seg.kind.as_str(), "cut" | "arc_cw" | "arc_ccw") {
                cut_count += 1;
                if matches!(seg.kind.as_str(), "arc_cw" | "arc_ccw") {
                    arc_count += 1;
                }
                let r_to = seg.to[0].hypot(seg.to[1]);
                assert!(
                    (27.4..=28.6).contains(&r_to),
                    "O-ring cut endpoint ({:.2}, {:.2}) radius {:.2} outside [27.4, 28.6]",
                    seg.to[0],
                    seg.to[1],
                    r_to
                );
                let z = seg.to[2];
                if active_z.is_none() || (active_z.unwrap() - z).abs() > 0.1 {
                    active_z = Some(z);
                    z_levels_seen += 1;
                }
                saw_cut_in_level = true;
            } else if seg.kind == "rapid" && saw_cut_in_level {
                // Only an exit retract up to retract_z (>= 25mm) is allowed after cutting begins
                if seg.to[2] >= 25.0 {
                    saw_cut_in_level = false;
                } else {
                    panic!(
                        "Unexpected mid-level rapid hop inside O-ring groove Z={:?}: {:?}",
                        active_z, seg
                    );
                }
            }
        }
        assert_eq!(z_levels_seen, 2, "Expected 2 Z levels (-1.5mm and -3.0mm)");
        assert!(arc_count >= 8, "Expected true G02/G03 arcs on O-ring groove, got {arc_count}");
        assert!(cut_count >= 10 && cut_count <= 24, "Unexpected O-ring cut count: {cut_count}");
    }

    #[test]
    fn curved_arm_two_hole_g68_all_three_pickup_modes() {
        use crate::{compile_program_with_pickup_mode, CompiledGcode};

        let src = example("curved_arm_two_hole_g68_mill3.cnc");

        // 1. Probe mode (operator_seed + Hole A -> Hole B + SQRT span check + ATAN + G10 L2 P2 + G68 + G69)
        let prb = compile_program_with_pickup_mode(
            &src,
            Some("mitsubishi_m80"),
            None,
            None,
            Some(true),
            Some("high"),
            Some(true),
            Some("probe"),
        );
        assert!(prb.ok, "Curved arm probe failed:\n{}", prb.validation.format_human());
        let prb_sim = prb.simulation.as_ref().expect("sim");
        assert!(prb_sim.ok && prb_sim.collision_count == 0, "Probe collisions: {:?}", prb_sim.collisions);
        let Some(CompiledGcode::Setups(ref prb_nc)) = prb.gcode else { panic!("nc") };
        let op2_prb = &prb_nc["setup_2"];
        for tok in [
            "OPERATOR SEED BOOTSTRAP",
            "#3006=1",
            "#121=#5021",
            "#122=#5022",
            "G65 P9832",
            "G65 P9814 D16.",
            "#131=#135",
            "#133=#135",
            "#137=SQRT",
            "#3000=3",
            "#189=ATAN",
            "G10 L2 P2 X#101 Y#102",
            "G68 X0. Y0. R#189",
            "G65 P9811 Z0. S55",
            "G65 P9833",
            "G69 (CANCEL COORD ROTATION)",
        ] {
            assert!(op2_prb.contains(tok), "Missing '{tok}' in Curved Arm probe NC:\n{op2_prb}");
        }
        let prb_s2 = &prb_sim.setups[1];
        assert!(
            prb_s2.segments.iter().any(|s| s.checkpoint.as_ref().is_some_and(|c| c.kind == "operator_seed")),
            "Expected operator_seed checkpoint in probe mode"
        );
        let prb_m2 = prb_s2.mill.as_ref().unwrap();
        let dm = prb_m2
            .datum_markers
            .iter()
            .find(|d| d.kind == "two_hole_angle")
            .expect("Expected two_hole_angle marker");
        assert!(dm.g68_active, "Expected g68_active on two_hole_angle marker");
        assert!((dm.x - (-48.0)).abs() < 0.01 && (dm.x2.unwrap() - 48.0).abs() < 0.01);
        assert_eq!(dm.dia, Some(16.0));
        assert_eq!(dm.dia2, Some(16.0));
        let cad2 = prb_m2.cad.as_ref().unwrap();
        assert!(cad2.inherited_outer.is_some());
        assert_eq!(cad2.inherited_through_holes.len(), 2);
        assert!(cad2.inherited_through_holes.iter().any(|h| (h.x + 48.0).abs() < 0.1 && (h.dia - 16.0).abs() < 0.1));
        assert!(cad2.inherited_through_holes.iter().any(|h| (h.x - 48.0).abs() < 0.1 && (h.dia - 16.0).abs() < 0.1));

        // 2. Guided Macro B mode (two-feature #3006 capture + SQRT + #3000=3 + ATAN + G10 L2 P2 + G68 + G69)
        let gm = compile_program_with_pickup_mode(
            &src,
            Some("mitsubishi_m80"),
            None,
            None,
            Some(true),
            Some("standard"),
            None,
            Some("guided_macro"),
        );
        assert!(gm.ok, "Curved arm guided_macro failed:\n{}", gm.validation.format_human());
        let gm_sim = gm.simulation.as_ref().expect("sim");
        assert!(gm_sim.ok && gm_sim.collision_count == 0, "Guided collisions: {:?}", gm_sim.collisions);
        let Some(CompiledGcode::Setups(ref gm_nc)) = gm.gcode else { panic!("nc") };
        let op2_gm = &gm_nc["setup_2"];
        for tok in [
            "#3006=1",
            "#111=#5021",
            "#113=#5021",
            "#103=#5023",
            "#115=SQRT",
            "#3000=3",
            "#101=[#111+#113]/2.",
            "#189=ATAN",
            "G10 L2 P2 X#101 Y#102 Z#103",
            "G68 X0. Y0. R#189",
            "G69 (CANCEL COORD ROTATION)",
        ] {
            assert!(op2_gm.contains(tok), "Missing '{tok}' in Curved Arm guided_macro NC:\n{op2_gm}");
        }
        assert!(!op2_gm.contains("G65"), "Guided mode must not emit Renishaw G65");

        // 3. Manual mode (M00 checklist, no G65, no G68)
        let man = compile_program_with_pickup_mode(
            &src,
            Some("mitsubishi_m80"),
            None,
            None,
            Some(true),
            Some("standard"),
            Some(false),
            Some("manual"),
        );
        assert!(man.ok, "Curved arm manual failed:\n{}", man.validation.format_human());
        let man_sim = man.simulation.as_ref().expect("sim");
        assert!(man_sim.ok && man_sim.collision_count == 0, "Manual collisions: {:?}", man_sim.collisions);
        let Some(CompiledGcode::Setups(ref man_nc)) = man.gcode else { panic!("nc") };
        let op2_man = &man_nc["setup_2"];
        assert!(op2_man.contains("M00"));
        assert!(!op2_man.contains("G65"));
        assert!(!op2_man.contains("\nG68 "));
    }

    #[test]
    fn universal_datum_features_rect_web_boss_arc_slot_shelf() {
        use crate::{compile_program_with_pickup_mode, CompiledGcode};

        let make_prog = |seed_line: &str, xy_line: &str, rot_line: &str, z_line: &str| {
            format!(
                r#"clearnc v1
program "UniversalDatumTest" {{ flavor: mill_3axis, units: metric, material: "6061-T6", author: engineer }}
stock {{ form: block, size: (140mm, 90mm, 20mm) }}
tools {{
  tool em10 {{ type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 42mm, center_cutting: true }}
  tool prb  {{ type: touch_probe, tip_dia: 6mm, reach: 60mm }}
}}
contour outer {{ rect center: (0mm, 0mm), size: (120mm, 70mm), corner_rad: 6mm }}
contour pkt   {{ rect center: (0mm, 0mm), size: (50mm, 30mm), corner_rad: 6mm }}
contour slot  {{ rect center: (0mm, 0mm), size: (50mm, 14mm), corner_rad: 7mm }}
setup "Op 1" (axis: +Z) {{
  datum {{ work_offset: "G54", x_zero: center, y_zero: center, z_zero: top }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}
  step "Features" {{
    profile_outside {{ tool: em10, contour: outer, datum_tag: "D_WEB", z_top: 0mm, z_bottom: -20mm, step_down: 5mm, speed: 8000 rpm, feed: 1400 mm/min }}
    pocket {{ tool: em10, boundary: pkt, datum_tag: "D_PKT", z_top: 0mm, z_bottom: -6mm, step_down: 3mm, speed: 8000 rpm, feed: 1400 mm/min }}
    pocket {{ tool: em10, boundary: slot, datum_tag: "D_SLOT", z_top: 0mm, z_bottom: -6mm, step_down: 3mm, speed: 8000 rpm, feed: 1400 mm/min }}
  }}
}}
setup "Op 2" (axis: -Z) {{
  workholding {{ type: vise, from_setup: 1, flip: "180deg_about_x", parallels_top_z: -20mm }}
  datum {{ work_offset: "G55", part_thickness: 20mm, x_zero: center, y_zero: center, z_zero: top }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}
  step "Locate" {{
    locate_datum {{
      work_offset: "G55"
      {seed_line}
      xy: {xy_line}
      rotation: {rot_line}
      z: {z_line}
      probe_tool: prb
    }}
  }}
  step "Cut" {{
    pocket {{ tool: em10, boundary: pkt, z_top: 0mm, z_bottom: -4mm, step_down: 4mm, speed: 8000 rpm, feed: 1400 mm/min }}
  }}
}}
"#
            )
        };

        // Case 1: coarse_outer_then_fine + rect_web + fixed_jaw + shelf Z
        let p1 = make_prog(
            r#"seed: coarse_outer_then_fine(w: 120mm, h: 70mm)"#,
            r#"rect_web(datum: "D_WEB", w: 120mm, h: 70mm, tol: 0.05mm)"#,
            r#"fixed_jaw(datum: "D_WEB")"#,
            r#"shelf(datum: "D_PKT", expected_z: -5mm, at: (10mm, 0mm), tol: 0.2mm)"#,
        );
        let r1 = compile_program_with_pickup_mode(&p1, Some("mitsubishi_m80"), None, None, Some(true), Some("standard"), Some(true), Some("probe"));
        assert!(r1.ok, "Case 1 failed:\n{}", r1.validation.format_human());
        let s1 = r1.simulation.as_ref().unwrap();
        assert!(s1.ok && s1.collision_count == 0, "Case 1 collisions: {:?}", s1.collisions);
        let Some(CompiledGcode::Setups(ref nc1)) = r1.gcode else { panic!("nc") };
        for tok in ["G65 P9812 X120. Q10. S55", "G65 P9812 X120. H0.05 S55 (WEB X)", "G65 P9812 Y70. H0.05 S55 (WEB Y)", "G65 P9811 Z-5. H0.2 S55 (SHELF Z)"] {
            assert!(nc1["setup_2"].contains(tok), "Missing '{tok}' in Case 1:\n{}", nc1["setup_2"]);
        }
        let dm1 = &s1.setups[1].mill.as_ref().unwrap().datum_markers;
        assert!(dm1.iter().any(|d| d.kind == "rect_web" && d.w == Some(120.0) && d.h == Some(70.0)));

        // Case 2: boss + slot_angle (G68 + G69)
        let p2 = make_prog(
            "seed: known_rough",
            r#"boss(datum: "D_WEB", dia: 48mm, tol: 0.05mm)"#,
            r#"slot_angle(datum: "D_SLOT", span: 40mm)"#,
            r#"surface(at: (0mm, 0mm), expected_z: 0mm)"#,
        );
        let r2 = compile_program_with_pickup_mode(&p2, Some("mitsubishi_m80"), None, None, Some(true), Some("standard"), Some(true), Some("probe"));
        assert!(r2.ok, "Case 2 failed:\n{}", r2.validation.format_human());
        let s2 = r2.simulation.as_ref().unwrap();
        assert!(s2.ok && s2.collision_count == 0, "Case 2 collisions: {:?}", s2.collisions);
        let Some(CompiledGcode::Setups(ref nc2)) = r2.gcode else { panic!("nc") };
        for tok in ["G65 P9814 D48. H0.05 S55", "G65 P9843", "(SLOT ANGLE PROBE)", "G68 X0. Y0. R#189", "G69 (CANCEL COORD ROTATION)"] {
            assert!(nc2["setup_2"].contains(tok), "Missing '{tok}' in Case 2:\n{}", nc2["setup_2"]);
        }
        let dm2 = &s2.setups[1].mill.as_ref().unwrap().datum_markers;
        assert!(dm2.iter().any(|d| d.kind == "boss" && d.dia == Some(48.0)));
        assert!(dm2.iter().any(|d| d.kind == "edge_angle" && d.g68_active));

        // Case 3: arc_three_point (G65 P9823)
        let p3 = make_prog(
            "seed: known_rough",
            r#"arc_three_point(datum: "D_PKT", dia: 44mm, start_deg: -60deg, sweep_deg: 120deg, tol: 0.05mm)"#,
            r#"fixed_jaw(datum: "D_WEB")"#,
            r#"fresh_faced_top(z: 0mm)"#,
        );
        let r3 = compile_program_with_pickup_mode(&p3, Some("mitsubishi_m80"), None, None, Some(true), Some("standard"), Some(true), Some("probe"));
        assert!(r3.ok, "Case 3 failed:\n{}", r3.validation.format_human());
        let s3 = r3.simulation.as_ref().unwrap();
        assert!(s3.ok && s3.collision_count == 0, "Case 3 collisions: {:?}", s3.collisions);
        let Some(CompiledGcode::Setups(ref nc3)) = r3.gcode else { panic!("nc") };
        assert!(nc3["setup_2"].contains("G65 P9823 D44. A-60. B0. C60. H0.05 S55"), "Missing P9823 in Case 3:\n{}", nc3["setup_2"]);
        let dm3 = &s3.setups[1].mill.as_ref().unwrap().datum_markers;
        assert!(dm3.iter().any(|d| d.kind == "arc_three_point" && d.dia == Some(44.0)));

        // Case 4: slot_center + rect_pocket
        let p4 = make_prog(
            "seed: known_rough",
            r#"slot_center(datum: "D_SLOT", width: 14mm, length: 50mm, axis: "x", tol: 0.05mm)"#,
            r#"slot_angle(datum: "D_SLOT", span: 40mm)"#,
            r#"fresh_faced_top(z: 0mm)"#,
        );
        let r4 = compile_program_with_pickup_mode(&p4, Some("mitsubishi_m80"), None, None, Some(true), Some("standard"), Some(true), Some("probe"));
        assert!(r4.ok, "Case 4 failed:\n{}", r4.validation.format_human());
        let s4 = r4.simulation.as_ref().unwrap();
        assert!(s4.ok && s4.collision_count == 0, "Case 4 collisions: {:?}", s4.collisions);
        let Some(CompiledGcode::Setups(ref nc4)) = r4.gcode else { panic!("nc") };
        assert!(nc4["setup_2"].contains("G65 P9812 Y14. H0.05 S55 (SLOT CENTER)"), "Missing slot_center P9812:\n{}", nc4["setup_2"]);
        let dm4 = &s4.setups[1].mill.as_ref().unwrap().datum_markers;
        assert!(dm4.iter().any(|d| d.kind == "slot_center" && d.w == Some(50.0) && d.h == Some(14.0)));
    }

    #[test]
    fn test_plain_english_flip_normalization_and_aliases() {
        use crate::motion::{
            inverse_transform_xy_for_flip, is_flip_about_y, normalize_flip_mode,
            transform_xy_for_flip, CANONICAL_FLIP_MODES,
        };

        assert_eq!(CANONICAL_FLIP_MODES.len(), 10);
        for &m in CANONICAL_FLIP_MODES {
            assert_eq!(normalize_flip_mode(m), Some(m), "canonical '{m}' must self-normalize");
        }

        // Legacy alias mappings
        let alias_cases = [
            ("180deg_about_x", "flip_front_to_back"),
            ("flip_180_x", "flip_front_to_back"),
            ("180deg_about_y", "flip_left_to_right"),
            ("flip_180_y", "flip_left_to_right"),
            ("-90deg_about_y", "stand_right_up"),
            ("90deg_about_y", "stand_left_up"),
            ("90deg_about_x", "stand_back_up"),
            ("-90deg_about_x", "stand_front_up"),
            ("-90deg_about_z", "turn_90_cw"),
            ("90deg_about_z", "turn_90_ccw"),
            ("rotate_90_z", "turn_90_ccw"),
            ("180deg_about_z", "turn_180"),
        ];
        for (legacy, expected) in alias_cases {
            assert_eq!(
                normalize_flip_mode(legacy),
                Some(expected),
                "legacy '{legacy}' should normalize to '{expected}'"
            );
        }

        // Unknown / typo values must return None
        assert_eq!(normalize_flip_mode("flip_upside_down"), None);
        assert_eq!(normalize_flip_mode("180deg_about_q"), None);

        // Y-flip (left-to-right) mirrors X, never silently falls back to X-flip
        for yflip in ["flip_left_to_right", "180deg_about_y", "flip_180_y"] {
            assert!(is_flip_about_y(yflip));
            assert_eq!(transform_xy_for_flip(20.0, 15.0, yflip), (-20.0, 15.0));
            assert_eq!(inverse_transform_xy_for_flip(-20.0, 15.0, yflip), (20.0, 15.0));
        }
        // X-flip (front-to-back) mirrors Y
        for xflip in ["flip_front_to_back", "180deg_about_x", "flip_180_x"] {
            assert!(!is_flip_about_y(xflip));
            assert_eq!(transform_xy_for_flip(20.0, 15.0, xflip), (20.0, -15.0));
            assert_eq!(inverse_transform_xy_for_flip(20.0, -15.0, xflip), (20.0, 15.0));
        }
        // Flat Z spins
        assert_eq!(transform_xy_for_flip(20.0, 15.0, "none"), (20.0, 15.0));
        assert_eq!(transform_xy_for_flip(20.0, 15.0, "turn_90_cw"), (15.0, -20.0));
        assert_eq!(inverse_transform_xy_for_flip(15.0, -20.0, "turn_90_cw"), (20.0, 15.0));
        assert_eq!(transform_xy_for_flip(20.0, 15.0, "turn_90_ccw"), (-15.0, 20.0));
        assert_eq!(inverse_transform_xy_for_flip(-15.0, 20.0, "turn_90_ccw"), (20.0, 15.0));
        assert_eq!(transform_xy_for_flip(20.0, 15.0, "turn_180"), (-20.0, -15.0));
    }

    #[test]
    fn test_plain_english_flip_end_to_end_mirroring_and_validation() {
        use crate::{compile_program_with_pickup_mode, validate_source};

        let make_two_sided = |op2_axis: &str, op2_flip: &str, op2_pkt_cx: f64, op2_pkt_cy: f64| {
            format!(
                r#"clearnc v1
program "FlipVerify" {{ flavor: mill_3axis, units: metric, material: "6061-T6", author: engineer }}
stock {{ form: block, size: (120mm, 80mm, 20mm) }}
tools {{
  tool em10 {{ type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 30mm, center_cutting: true }}
  tool drl8 {{ type: twist_drill, dia: 8mm, flutes: 2, flute_len: 35mm, reach: 40mm }}
  tool prb  {{ type: touch_probe, tip_dia: 6mm, reach: 60mm }}
}}

contour op1_pkt {{ rect center: (20mm, 15mm), size: (24mm, 18mm), corner_rad: 5mm }}
contour op2_pkt {{ rect center: ({op2_pkt_cx}mm, {op2_pkt_cy}mm), size: (24mm, 18mm), corner_rad: 5mm }}
points thru_hole {{ (20mm, 15mm) }}

setup "Op 1 - Top" (axis: +Z) {{
  workholding {{ type: vise, jaw_top_z: -16mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}
  step "Op 1 Asymmetric Pocket & Through Hole" {{
    pocket {{ tool: em10, boundary: op1_pkt, z_top: 0mm, z_bottom: -12mm, step_down: 4mm, speed: 8000 rpm, feed: 1400 mm/min, datum_tag: "D_PKT" }}
    drill {{ tool: drl8, at: thru_hole, depth: 20mm, peck: 6mm, speed: 3000 rpm, feed: 300 mm/min }}
  }}
}}

setup "Op 2 - Oriented" (axis: {op2_axis}) {{
  workholding {{ type: vise, from_setup: 1, flip: "{op2_flip}", parallels_top_z: -20mm }}
  datum {{ work_offset: "G55", part_thickness: 20mm, x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}
  step "Locate Op 1 Pocket" {{
    locate_datum {{
      work_offset: "G55"
      seed: known_rough
      xy: rect_pocket(datum: "D_PKT", w: 24mm, h: 18mm, tol: 0.05mm)
      rotation: fixed_jaw(datum: "D_PKT")
      z: fresh_faced_top(z: 0mm)
      probe_tool: prb
    }}
  }}
  step "Op 2 Pocket" {{
    pocket {{ tool: em10, boundary: op2_pkt, z_top: 0mm, z_bottom: -6mm, step_down: 3mm, speed: 8000 rpm, feed: 1400 mm/min }}
  }}
}}
"#
            )
        };

        // 1. flip_left_to_right, 180deg_about_y, AND flip_180_y must ALL mirror X: (20, 15) -> (-20, 15)
        for yflip in ["flip_left_to_right", "180deg_about_y", "flip_180_y"] {
            // Safe Op 2 pocket at (+20, -15) does NOT overlap (-20, +15)
            let src = make_two_sided("-Z", yflip, 20.0, -15.0);
            let res = compile_program_with_pickup_mode(
                &src,
                Some("mitsubishi_m80"),
                None,
                None,
                Some(true),
                Some("standard"),
                Some(true),
                Some("probe"),
            );
            assert!(res.ok, "'{yflip}' failed:\n{}", res.validation.format_human());
            let mill2 = res.simulation.as_ref().unwrap().setups[1].mill.as_ref().unwrap();
            assert_eq!(mill2.flip.as_deref(), Some("flip_left_to_right"));
            let cad2 = mill2.cad.as_ref().unwrap();
            assert!(
                cad2.inherited_through_holes
                    .iter()
                    .any(|h| (h.x - (-20.0)).abs() < 0.1 && (h.y - 15.0).abs() < 0.1),
                "'{yflip}' should mirror through-hole to (-20, 15), got {:?}",
                cad2.inherited_through_holes
            );
            assert!(
                mill2
                    .datum_markers
                    .iter()
                    .any(|d| (d.x - (-20.0)).abs() < 0.1 && (d.y - 15.0).abs() < 0.1),
                "'{yflip}' should mirror datum probe marker to (-20, 15), got {:?}",
                mill2.datum_markers
            );

            // Breakthrough check MUST trigger when Op 2 pocket sits at (-20, +15) with depth 10mm (12+10 >= 20-0.5)
            let clash_src = make_two_sided("-Z", yflip, -20.0, 15.0).replace("z_bottom: -6mm", "z_bottom: -10mm");
            let (vrep, _) = validate_source(&clash_src);
            assert!(
                vrep.diagnostics.iter().any(|d| d.rule == "cross_setup_breakthrough"),
                "'{yflip}' should catch cross-setup breakthrough at mirrored (-20, 15)"
            );
        }

        // 2. flip_front_to_back, 180deg_about_x, AND flip_180_x must ALL mirror Y: (20, 15) -> (20, -15)
        for xflip in ["flip_front_to_back", "180deg_about_x", "flip_180_x"] {
            let src = make_two_sided("-Z", xflip, -20.0, 15.0);
            let res = compile_program_with_pickup_mode(
                &src,
                Some("mitsubishi_m80"),
                None,
                None,
                Some(true),
                Some("standard"),
                Some(true),
                Some("probe"),
            );
            assert!(res.ok, "'{xflip}' failed:\n{}", res.validation.format_human());
            let mill2 = res.simulation.as_ref().unwrap().setups[1].mill.as_ref().unwrap();
            assert_eq!(mill2.flip.as_deref(), Some("flip_front_to_back"));
            let cad2 = mill2.cad.as_ref().unwrap();
            assert!(
                cad2.inherited_through_holes
                    .iter()
                    .any(|h| (h.x - 20.0).abs() < 0.1 && (h.y - (-15.0)).abs() < 0.1),
                "'{xflip}' should mirror through-hole to (20, -15), got {:?}",
                cad2.inherited_through_holes
            );
            assert!(
                mill2
                    .datum_markers
                    .iter()
                    .any(|d| (d.x - 20.0).abs() < 0.1 && (d.y - (-15.0)).abs() < 0.1),
                "'{xflip}' should mirror datum probe marker to (20, -15), got {:?}",
                mill2.datum_markers
            );
        }

        // 3. All remaining canonical plain-English moves + legacy aliases validate cleanly
        let other_valid = [
            ("+X", "stand_right_up"),
            ("+X", "-90deg_about_y"),
            ("-X", "stand_left_up"),
            ("-X", "90deg_about_y"),
            ("-Y", "stand_front_up"),
            ("-Y", "-90deg_about_x"),
            ("+Y", "stand_back_up"),
            ("+Y", "90deg_about_x"),
            ("+Z", "none"),
            ("+Z", "turn_90_cw"),
            ("+Z", "-90deg_about_z"),
            ("+Z", "turn_90_ccw"),
            ("+Z", "90deg_about_z"),
            ("+Z", "rotate_90_z"),
            ("+Z", "turn_180"),
            ("+Z", "180deg_about_z"),
        ];
        for (axis, flip_val) in other_valid {
            let src = format!(
                r#"clearnc v1
program "Flip6Side" {{ flavor: mill_3axis, units: metric, material: "6061-T6", author: engineer }}
stock {{ form: block, size: (80mm, 80mm, 24mm) }}
tools {{
  tool em10 {{ type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 20mm, reach: 30mm, center_cutting: true }}
}}
contour pkt {{ rect center: (0mm, 0mm), size: (18mm, 14mm), corner_rad: 5mm }}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, jaw_top_z: -16mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}
  step "Cut 1" {{ pocket {{ tool: em10, boundary: pkt, z_top: 0mm, z_bottom: -4mm, step_down: 4mm, speed: 8000 rpm, feed: 1200 mm/min }} }}
}}
setup "Op 2" (axis: {axis}) {{
  workholding {{ type: vise, from_setup: 1, flip: "{flip_val}" }}
  datum {{ work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}
  step "Cut 2" {{ pocket {{ tool: em10, boundary: pkt, z_top: 0mm, z_bottom: -4mm, step_down: 4mm, speed: 8000 rpm, feed: 1200 mm/min }} }}
}}
"#
            );
            let (vrep, _) = validate_source(&src);
            assert!(
                vrep.ok(),
                "Valid flip '{flip_val}' (axis {axis}) unexpectedly failed validation:\n{}",
                vrep.format_human()
            );
        }

        // 4. Unknown / typo flip string fails validation cleanly with invalid_workholding_flip
        let bad_src = make_two_sided("-Z", "flip_sideways_typo", -20.0, 15.0);
        let (bad_rep, _) = validate_source(&bad_src);
        assert!(
            !bad_rep.ok()
                && bad_rep
                    .diagnostics
                    .iter()
                    .any(|d| d.rule == "invalid_workholding_flip"),
            "Typo flip string must emit invalid_workholding_flip error, got:\n{}",
            bad_rep.format_human()
        );
    }

    #[test]
    fn sim_tool_info_populates_geometry_for_mill_lathe_and_millturn() {
        // 1. MOCHA-01 3-axis mill example
        let mocha_src = std::fs::read_to_string("examples/mocha01_bedplate_multistage_mill3.cnc")
            .expect("read mocha01_bedplate_multistage_mill3.cnc");
        let mocha_res = crate::compile_program_full(
            &mocha_src,
            Some("mitsubishi_m80"),
            None,
            Some(5010),
            Some(true),
            Some("standard"),
        );
        let mocha_sim = mocha_res.simulation.expect("mocha simulation");
        let mocha_tools = &mocha_sim.setups[0].tools;

        let face_63 = mocha_tools.get("face_63").expect("face_63");
        assert_eq!(face_63.tool_type, "face_mill");
        assert_eq!(face_63.dia_mm, Some(63.0));
        assert_eq!(face_63.flutes, Some(5));

        let spot_6 = mocha_tools.get("spot_6").expect("spot_6");
        assert_eq!(spot_6.tool_type, "spot_drill");
        assert_eq!(spot_6.dia_mm, Some(6.0));
        assert_eq!(spot_6.angle_deg, Some(90.0));

        let drill_65 = mocha_tools.get("drill_65").expect("drill_65");
        assert_eq!(drill_65.tool_type, "twist_drill");
        assert_eq!(drill_65.dia_mm, Some(6.5));
        assert_eq!(drill_65.angle_deg, Some(118.0));

        let csk_10 = mocha_tools.get("csk_10").expect("csk_10");
        assert_eq!(csk_10.tool_type, "chamfer_mill");
        assert_eq!(csk_10.dia_mm, Some(10.0));
        assert_eq!(csk_10.angle_deg, Some(90.0));
        assert_eq!(csk_10.corner_rad_mm, Some(0.0));

        let rough_12 = mocha_tools.get("rough_12").expect("rough_12");
        assert_eq!(rough_12.tool_type, "flat_end_mill");
        assert_eq!(rough_12.flutes, Some(4));

        // 2. Lathe example (turning + center drill + groove + thread)
        let lathe_src = std::fs::read_to_string("examples/tailstock_shaft_lathe.cnc")
            .expect("read tailstock_shaft_lathe.cnc");
        let lathe_res = crate::compile_program_full(
            &lathe_src,
            None,
            None,
            None,
            Some(true),
            Some("standard"),
        );
        let lathe_sim = lathe_res.simulation.expect("lathe simulation");
        let lathe_tools = &lathe_sim.setups[0].tools;

        let od_rough = lathe_tools.get("od_rough").expect("od_rough");
        assert_eq!(od_rough.tool_type, "od_turn");
        assert_eq!(od_rough.corner_rad_mm, Some(0.8));

        let od_finish = lathe_tools.get("od_finish").expect("od_finish");
        assert_eq!(od_finish.corner_rad_mm, Some(0.4));

        let od_thread = lathe_tools.get("od_thread").expect("od_thread");
        assert_eq!(od_thread.angle_deg, Some(60.0));

        let od_groove = lathe_tools.get("od_groove").expect("od_groove");
        assert_eq!(od_groove.width_mm, Some(3.0));

        let center_3 = lathe_tools.get("center_3").expect("center_3");
        assert_eq!(center_3.tool_type, "center_drill");
        assert_eq!(center_3.dia_mm, Some(3.15));
        assert_eq!(center_3.shank_dia_mm, Some(8.0));
        assert_eq!(center_3.angle_deg, Some(60.0));

        // 3. Mill-Turn example (turning + live milling + drilling)
        let mt_src = std::fs::read_to_string("examples/drive_hub_integrex_i200st.cnc")
            .expect("read drive_hub_integrex_i200st.cnc");
        let mt_res = crate::compile_program_full(
            &mt_src,
            None,
            None,
            None,
            Some(true),
            Some("standard"),
        );
        let mt_sim = mt_res.simulation.expect("millturn simulation");
        let mt_tools = &mt_sim.setups[0].tools;

        assert_eq!(mt_tools.get("od_rough").and_then(|t| t.corner_rad_mm), Some(0.8));
        assert_eq!(mt_tools.get("od_thread").and_then(|t| t.angle_deg), Some(60.0));
        assert_eq!(mt_tools.get("em10").and_then(|t| t.flutes), Some(4));
        assert_eq!(mt_tools.get("d6").and_then(|t| t.angle_deg), Some(118.0));
    }
}
