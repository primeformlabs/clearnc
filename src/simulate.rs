//! Pure-Rust Material-Aware Crash Simulator & High-Resolution Visualization Stream for ClearNC v1.
//!
//! - `lathe`: 2D axisymmetric radial-profile bar stock (0.25 / 0.15 / 0.10 mm axial bins) + chuck jaws & tailstock.
//! - `mill_3axis`: Proportional square-cell high-resolution 2.5D height-field grid per setup
//!   (Standard 128, High 224 [default], Ultra 320), true tool-tip profiles (flat end mill,
//!   118° twist drill, 90° spot/countersink/chamfer mill, hemispherical ball end mill),
//!   analytical capsule sweep carving, Base64 little-endian `i16` height encoding (0.01mm),
//!   and vise jaw / strap-clamp keep-outs (honoring `clamp_swap`).
//! - Collision codes surfaced into `ValidationReport`:
//!   - `CNC-SIM01`: Rapid (`G00`) collision into uncut stock
//!   - `CNC-SIM02`: Workholding collision (chuck jaws, tailstock, vise jaws, or active strap clamps)
//!   - `CNC-SIM03`: Non-cutting shank / holder / boring-bar clearance / excessive buried plunge collision

use std::collections::{BTreeMap, HashMap, HashSet};

use serde::{Deserialize, Serialize};

use crate::diagnostics::{SourceSpan, ValidationReport};
use crate::expander::{EvalVal, ExpandedProgram, ExpandedSetup};
use crate::motion::{MotionPlan, SetupMotion};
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

    pub fn lathe_bin_mm(self) -> f64 {
        match self {
            Self::Standard => 0.25,
            Self::High => 0.15,
            Self::Ultra => 0.10,
        }
    }
}

#[derive(Debug, Clone, Copy)]
enum ToolTipShape {
    Flat,
    Drill118,
    Cone90 { tip_rad: f64 },
    Ball { radius: f64 },
}

impl ToolTipShape {
    fn from_tool_fields(tf: Option<&HashMap<String, EvalVal>>, tool_r: f64) -> Self {
        let ttype = tf
            .and_then(|m| m.get("type"))
            .and_then(EvalVal::as_str)
            .unwrap_or("");
        match ttype {
            "twist_drill" => Self::Drill118,
            "spot_drill" | "countersink" | "chamfer_mill" => {
                let tip_rad = tf
                    .and_then(|m| q_val(m.get("tip_rad"), &[Dimension::Length]))
                    .unwrap_or(0.0);
                Self::Cone90 { tip_rad }
            }
            "ball_end_mill" => Self::Ball { radius: tool_r },
            _ => Self::Flat,
        }
    }

    #[inline]
    fn z_at_radius(self, tip_z: f64, dist: f64) -> f64 {
        match self {
            Self::Flat => tip_z,
            Self::Drill118 => {
                // 118° included angle -> 59° half-angle; tan(59°) ≈ 1.664279482
                tip_z + dist / 1.664_279_482
            }
            Self::Cone90 { tip_rad } => tip_z + (dist - tip_rad).max(0.0),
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
    pub from: [f64; 3],
    pub to: [f64; 3],
    pub from_dia: Option<f64>,
    pub to_dia: Option<f64>,
    pub collision: bool,
    pub pause_reason: Option<String>,
    pub released_clamps: Vec<String>,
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
pub struct LatheSimData {
    pub resolution: String,
    pub stock_dia_mm: f64,
    pub pre_bore_mm: f64,
    pub z_min_mm: f64,
    pub z_max_mm: f64,
    pub jaw_face_z_mm: Option<f64>,
    pub grip_len_mm: f64,
    pub tailstock_active: bool,
    pub tailstock_center_z_mm: Option<f64>,
    pub bin_size_mm: f64,
    pub z_bins: Vec<f64>,
    pub initial_od_r: Vec<f64>,
    pub initial_id_r: Vec<f64>,
    pub final_od_r: Vec<f64>,
    pub final_id_r: Vec<f64>,
    pub step_snapshots: Vec<LatheStepSnapshot>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SimClampBox {
    pub name: String,
    pub x_min: f64,
    pub x_max: f64,
    pub y_min: f64,
    pub y_max: f64,
    pub z_top: f64,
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
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CadInheritedHole {
    pub x: f64,
    pub y: f64,
    pub dia: f64,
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
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inherited_z_split: Option<f64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub inherited_bottom_pockets: Vec<CadInheritedPocket>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub inherited_through_holes: Vec<CadInheritedHole>,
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
pub struct MillSimData {
    pub resolution: String,
    pub stock_min: [f64; 3],
    pub stock_max: [f64; 3],
    pub nx: usize,
    pub ny: usize,
    pub height_scale: f64,
    pub initial_z_b64: String,
    pub final_z_b64: String,
    pub jaw_top_z_mm: Option<f64>,
    pub parallels_top_z_mm: Option<f64>,
    pub workholding_type: Option<String>,
    pub clamps: Vec<SimClampBox>,
    pub step_snapshots: Vec<MillStepSnapshot>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cad: Option<CadMillModel>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub handoff: Option<SetupHandoffInfo>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SetupSimulation {
    pub setup_index: usize,
    pub title: String,
    pub orientation: String,
    pub tools: BTreeMap<String, SimToolInfo>,
    pub segments: Vec<SimSegment>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lathe: Option<LatheSimData>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mill: Option<MillSimData>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SimulationResult {
    pub ok: bool,
    pub flavor: String,
    pub collision_count: usize,
    pub collisions: Vec<SimCollision>,
    pub setups: Vec<SetupSimulation>,
}

impl SimulationResult {
    /// Push all simulation collisions as Error diagnostics into a ValidationReport.
    pub fn append_diagnostics(&self, report: &mut ValidationReport) {
        for c in &self.collisions {
            let rule = match c.code.as_str() {
                "CNC-SIM01" => "sim_rapid_into_stock",
                "CNC-SIM02" => "sim_workholding_collision",
                "CNC-SIM03" => "sim_shank_or_clearance_collision",
                _ => "sim_collision",
            };
            let hint = match c.code.as_str() {
                "CNC-SIM01" => Some("Verify retract/clearance planes and stock top Z so G00 rapids stay in clear air."),
                "CNC-SIM02" => Some("Increase jaw/clamp clearance or insert a clamp_swap step before entering this zone."),
                "CNC-SIM03" => Some("Use a longer-flute/longer-reach tool, pre-drill pilot bore, or add roughing passes."),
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
        }
    }
}

pub fn simulate_program(prog: &ExpandedProgram, plan: &MotionPlan) -> SimulationResult {
    simulate_program_with_resolution(prog, plan, SimResolution::High)
}

#[derive(Debug, Clone)]
struct FinishedMillSetupGeom {
    outer: Option<CadContour2D>,
    pockets: Vec<(CadContour2D, Vec<CadContour2D>, f64, f64)>, // (boundary, islands, z_top, z_bottom)
    holes: Vec<(f64, f64, f64, f64)>,                          // (x, y, dia, depth)
    removed_top_alw: f64,
}

pub fn simulate_program_with_resolution(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    res: SimResolution,
) -> SimulationResult {
    let tools = build_tool_info(prog);
    let mut all_collisions = Vec::new();
    let mut setups = Vec::new();
    let mut finished_mill: HashMap<usize, FinishedMillSetupGeom> = HashMap::new();

    for (idx, sm) in plan.setups.iter().enumerate() {
        let Some(exp_setup) = prog.setups.get(idx) else {
            continue;
        };
        if prog.flavor == "lathe" {
            let s = simulate_lathe_setup(prog, exp_setup, sm, &tools, res, &mut all_collisions);
            setups.push(s);
        } else if prog.flavor == "mill_3axis" {
            let (s, fin) = simulate_mill_setup(
                prog,
                exp_setup,
                sm,
                &tools,
                res,
                &finished_mill,
                &mut all_collisions,
            );
            finished_mill.insert(sm.index, fin);
            setups.push(s);
        }
    }

    SimulationResult {
        ok: all_collisions.is_empty(),
        flavor: prog.flavor.clone(),
        collision_count: all_collisions.len(),
        collisions: all_collisions,
        setups,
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

fn build_tool_info(prog: &ExpandedProgram) -> BTreeMap<String, SimToolInfo> {
    let mut out = BTreeMap::new();
    for (name, tf) in &prog.tools {
        let tool_type = tf
            .get("type")
            .and_then(EvalVal::as_str)
            .unwrap_or("tool")
            .to_string();
        let dia_mm = q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter])
            .or_else(|| q_val(tf.get("tip_dia"), &[Dimension::Length, Dimension::Diameter]))
            .map(r2);
        let flute_len_mm = q_val(tf.get("flute_len"), &[Dimension::Length]).map(r2);
        let reach_mm = q_val(tf.get("reach"), &[Dimension::Length])
            .or_else(|| q_val(tf.get("max_depth"), &[Dimension::Length]))
            .or_else(|| q_val(tf.get("max_reach"), &[Dimension::Length]))
            .map(r2);
        let width_mm = q_val(tf.get("width"), &[Dimension::Length]).map(r2);
        out.insert(
            name.clone(),
            SimToolInfo {
                name: name.clone(),
                tool_type,
                dia_mm,
                flute_len_mm,
                reach_mm,
                width_mm,
            },
        );
    }
    out
}

// ============================================================================
// LATHE 2D AXISYMMETRIC SIMULATION
// ============================================================================

fn simulate_lathe_setup(
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
    sm: &SetupMotion,
    tools: &BTreeMap<String, SimToolInfo>,
    res: SimResolution,
    all_collisions: &mut Vec<SimCollision>,
) -> SetupSimulation {
    let stock_dia = q_val(prog.stock.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(40.0);
    let pre_bore = q_val(prog.stock.get("pre_bore"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(0.0);
    let stick_out = q_val(prog.stock.get("stick_out"), &[Dimension::Length]).unwrap_or(80.0);
    let jaw_face_z = q_val(exp_setup.workholding.get("jaw_face_z"), &[Dimension::Length]);
    let grip_len = q_val(exp_setup.workholding.get("grip_len"), &[Dimension::Length]).unwrap_or(25.0);
    let jaw_margin = q_val(exp_setup.safety.get("jaw_margin"), &[Dimension::Length]).unwrap_or(2.0);
    let tailstock_active = exp_setup
        .workholding
        .get("tailstock_active")
        .and_then(EvalVal::as_bool)
        .unwrap_or(false);
    let tailstock_center_z = q_val(exp_setup.workholding.get("tailstock_center_z"), &[Dimension::Length]);

    let mut z_max = 0.0f64;
    for st in &exp_setup.steps {
        for op in &st.ops {
            if op.kind == "face" {
                if let Some(fz) = q_val(op.fields.get("from_z"), &[Dimension::Length]) {
                    z_max = z_max.max(fz);
                }
            }
        }
    }
    let jaw_face = jaw_face_z.unwrap_or(-stick_out);
    let z_min = (jaw_face - grip_len.max(0.0)).min(-20.0);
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
    let initial_od_r: Vec<f64> = vec![r2(stock_dia / 2.0); n_bins];
    let initial_id_r: Vec<f64> = vec![r2(pre_bore / 2.0); n_bins];

    let mut od_r = initial_od_r.clone();
    let mut id_r = initial_id_r.clone();

    let (si_dia, si_z) = match exp_setup.safety.get("safe_index") {
        Some(EvalVal::Tuple(t)) if t.len() == 2 => (
            t[0].as_qty().map(|q| q.value).unwrap_or(stock_dia + 80.0),
            t[1].as_qty().map(|q| q.value).unwrap_or(50.0),
        ),
        _ => (stock_dia + 80.0, 50.0),
    };

    let mut cur_dia = si_dia;
    let mut cur_z = si_z;
    let mut cur_tool: Option<String> = None;
    let mut segments: Vec<SimSegment> = Vec::new();
    let mut step_snapshots: Vec<LatheStepSnapshot> = Vec::new();
    let mut seen_collisions: HashSet<(usize, usize, String)> = HashSet::new();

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

    for mv in &sm.moves {
        if mv.kind == "tool_change" {
            cur_tool = mv.tool_name.clone();
            continue;
        }
        if matches!(mv.kind.as_str(), "spindle" | "coolant") {
            continue;
        }

        if mv.op_kind != "setup_end" {
            if let Some((prev_idx, ref prev_title)) = last_step {
                if prev_idx != mv.step_index {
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

        let tname = cur_tool.as_deref();
        let tool_fields = tname.and_then(|n| prog.tools.get(n));
        let tool_width = tool_fields
            .and_then(|tf| q_val(tf.get("width"), &[Dimension::Length]))
            .unwrap_or(3.0);
        let tool_dia = tool_fields
            .and_then(|tf| q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter]))
            .unwrap_or(10.0);
        let tool_min_bore = tool_fields
            .and_then(|tf| q_val(tf.get("min_bore"), &[Dimension::Length, Dimension::Diameter]));
        let tool_max_reach = tool_fields
            .and_then(|tf| q_val(tf.get("max_reach"), &[Dimension::Length]));
        let tool_max_depth = tool_fields
            .and_then(|tf| q_val(tf.get("max_depth"), &[Dimension::Length]));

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

        // 1. Check workholding collisions (CNC-SIM02) along move
        let blade_offset = if matches!(mv.op_kind.as_str(), "part_off" | "groove") {
            tool_width
        } else {
            0.0
        };
        let end_z_for_jaw = next_z - blade_offset;
        if let Some(jfz) = jaw_face_z {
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
        if mv.kind == "rapid" {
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
        match mv.kind.as_str() {
            "linear" | "arc_cw" | "arc_ccw" => {
                let r0 = (cur_dia / 2.0).max(0.0);
                let r1 = (next_dia / 2.0).max(0.0);

                if matches!(mv.op_kind.as_str(), "bore_rough" | "bore_finish") {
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
                            let radial_depth = (stock_dia / 2.0).min(od_r[bi].max(r0)) - r1;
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
                        let z_lo = next_z - tool_width - 0.05;
                        let z_hi = next_z + bin_size * 0.6;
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
                    }
                }
            }
            "cycle_drill" | "cycle_peck" | "cycle_tap" => {
                let depth = mv.meta["depth_mm"].as_f64().unwrap_or(next_z.abs());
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
                            -depth,
                        );
                    }
                }
                let drill_r = tool_dia / 2.0;
                for i in 0..n_bins {
                    if z_bins[i] >= -depth - 0.05 && od_r[i] > 0.0 {
                        id_r[i] = id_r[i].max(drill_r.min(od_r[i]));
                    }
                }
            }
            "cycle_thread" => {
                let z_s = mv.meta["z_start_mm"].as_f64().unwrap_or(cur_z);
                let z_e = mv.meta["z_end_mm"].as_f64().unwrap_or(next_z);
                let major = mv.meta["major_dia_mm"].as_f64().unwrap_or(cur_dia);
                let pitch = mv.meta["pitch_mm"].as_f64().unwrap_or(1.5);
                let pitch_r = (major - 0.65 * pitch) / 2.0;
                let za = z_s.min(z_e);
                let zb = z_s.max(z_e);
                for i in 0..n_bins {
                    if z_bins[i] >= za && z_bins[i] <= zb && od_r[i] > 0.0 {
                        od_r[i] = od_r[i].min(pitch_r);
                    }
                }
            }
            _ => {}
        }

        segments.push(SimSegment {
            index: seg_idx,
            kind: seg_kind.to_string(),
            setup_index: sm.index,
            step_index: mv.step_index,
            step_title: mv.step_title.clone(),
            op_kind: mv.op_kind.clone(),
            tool_name: cur_tool.clone(),
            source_line: mv.source_line,
            from: [r2(cur_dia / 2.0), 0.0, r2(cur_z)],
            to: [r2(next_dia / 2.0), 0.0, r2(next_z)],
            from_dia: Some(r2(cur_dia)),
            to_dia: Some(r2(next_dia)),
            collision: seg_hit,
            pause_reason: None,
            released_clamps: Vec::new(),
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
        step_snapshots.push(LatheStepSnapshot {
            step_index: prev_idx,
            step_title: prev_title,
            after_segment: segments.len().saturating_sub(1),
            od_r: od_r.iter().map(|&v| r2(v)).collect(),
            id_r: id_r.iter().map(|&v| r2(v)).collect(),
        });
    }

    SetupSimulation {
        setup_index: sm.index,
        title: sm.title.clone(),
        orientation: sm.orientation.clone(),
        tools: tools.clone(),
        segments,
        lathe: Some(LatheSimData {
            resolution: res.as_str().into(),
            stock_dia_mm: r2(stock_dia),
            pre_bore_mm: r2(pre_bore),
            z_min_mm: r2(z_min),
            z_max_mm: r2(z_max),
            jaw_face_z_mm: jaw_face_z.map(r2),
            grip_len_mm: r2(grip_len),
            tailstock_active,
            tailstock_center_z_mm: tailstock_center_z.map(r2),
            bin_size_mm: r2(bin_size),
            z_bins,
            initial_od_r,
            initial_id_r,
            final_od_r: od_r.iter().map(|&v| r2(v)).collect(),
            final_id_r: id_r.iter().map(|&v| r2(v)).collect(),
            step_snapshots,
        }),
        mill: None,
    }
}

// ============================================================================
// 3-AXIS MILLING HIGH-RESOLUTION VOXEL SIMULATION
// ============================================================================

fn simulate_mill_setup(
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
    sm: &SetupMotion,
    tools: &BTreeMap<String, SimToolInfo>,
    res: SimResolution,
    prev_finished: &HashMap<usize, FinishedMillSetupGeom>,
    all_collisions: &mut Vec<SimCollision>,
) -> (SetupSimulation, FinishedMillSetupGeom) {
    let from_setup_idx = exp_setup
        .workholding
        .get("from_setup")
        .and_then(EvalVal::as_qty)
        .map(|q| q.value.round() as usize)
        .or_else(|| {
            if exp_setup.orientation == "-Z" && sm.index > 1 {
                Some(sm.index - 1)
            } else {
                None
            }
        });
    let prev_geom = from_setup_idx.and_then(|i| prev_finished.get(&i));
    let flip_mode = exp_setup
        .workholding
        .get("flip")
        .and_then(EvalVal::as_str)
        .unwrap_or("180deg_about_x");

    let (stock_min, stock_max) = infer_mill_stock_box(prog, exp_setup, sm, prev_geom);
    let sx = (stock_max[0] - stock_min[0]).max(1.0);
    let sy = (stock_max[1] - stock_min[1]).max(1.0);
    let max_n = res.mill_max_cells();
    let (nx, ny) = if sx >= sy {
        let ny = ((max_n as f64) * (sy / sx)).round().max(24.0) as usize;
        (max_n, ny.min(max_n))
    } else {
        let nx = ((max_n as f64) * (sx / sy)).round().max(24.0) as usize;
        (nx.min(max_n), max_n)
    };
    let dx = sx / (nx as f64);
    let dy = sy / (ny as f64);
    let cell_diag = (dx * dx + dy * dy).sqrt();

    let mut heights = vec![stock_max[2]; nx * ny];
    let initial_z_b64 = encode_heights_b64(&heights);

    let jaw_top_z = q_val(exp_setup.workholding.get("jaw_top_z"), &[Dimension::Length]);
    let parallels_top_z = q_val(exp_setup.workholding.get("parallels_top_z"), &[Dimension::Length]);
    let workholding_type = exp_setup
        .workholding
        .get("type")
        .and_then(EvalVal::as_str)
        .map(str::to_string);

    let mut clamps = extract_sim_clamps(&exp_setup.workholding);
    let mut active_clamps: HashSet<String> = clamps.iter().map(|c| c.name.clone()).collect();

    let mut swap_releases: Vec<Option<Vec<String>>> = Vec::new();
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
                swap_releases.push(rel);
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
    let mut cad_events: Vec<CadMillEvent> = Vec::new();
    let mut handoff_info: Option<SetupHandoffInfo> = None;
    let mut seen_collisions: HashSet<(usize, usize, String)> = HashSet::new();
    let mut last_step: Option<(usize, String)> = None;

    for mv in &sm.moves {
        if mv.kind == "tool_change" {
            cur_tool = mv.tool_name.clone();
            continue;
        }
        if matches!(mv.kind.as_str(), "spindle" | "coolant") {
            continue;
        }

        if mv.op_kind != "setup_end" {
            if let Some((prev_idx, ref prev_title)) = last_step {
                if prev_idx != mv.step_index {
                    step_snapshots.push(MillStepSnapshot {
                        step_index: prev_idx,
                        step_title: prev_title.clone(),
                        after_segment: segments.len().saturating_sub(1),
                        heights_z_b64: encode_heights_b64(&heights),
                    });
                }
            }
            last_step = Some((mv.step_index, mv.step_title.clone()));
        }

        let seg_idx = segments.len();

        if mv.kind == "pause" {
            let reason = mv.meta["reason"].as_str().map(str::to_string);
            if mv.op_kind == "datum_pickup" && handoff_info.is_none() {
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
                handoff_info = Some(SetupHandoffInfo {
                    mode: mv.meta["mode"].as_str().unwrap_or("manual").to_string(),
                    work_offset: mv.meta["work_offset"]
                        .as_str()
                        .unwrap_or(&sm.work_offset)
                        .to_string(),
                    from_datum: mv.meta["from_datum"].as_str().unwrap_or("").to_string(),
                    flip_note: mv.meta["flip_note"].as_str().unwrap_or("").to_string(),
                    manual_method: mv.meta["manual_method"].as_str().unwrap_or("").to_string(),
                    manual_note: mv.meta["manual_note"].as_str().unwrap_or("").to_string(),
                    checklist,
                });
            }
            let mut released_names = Vec::new();
            if mv.op_kind == "clamp_swap" {
                let rel_opt = swap_releases.get(swap_cursor).cloned().flatten();
                swap_cursor += 1;
                match rel_opt {
                    Some(names) => {
                        for n in names {
                            if active_clamps.remove(&n) {
                                released_names.push(n.clone());
                                for c in &mut clamps {
                                    if c.name == n && c.released_at_segment.is_none() {
                                        c.released_at_segment = Some(seg_idx);
                                    }
                                }
                            }
                        }
                    }
                    None => {
                        for c in &mut clamps {
                            if active_clamps.remove(&c.name) {
                                released_names.push(c.name.clone());
                                if c.released_at_segment.is_none() {
                                    c.released_at_segment = Some(seg_idx);
                                }
                            }
                        }
                    }
                }
            }
            segments.push(SimSegment {
                index: seg_idx,
                kind: "pause".into(),
                setup_index: sm.index,
                step_index: mv.step_index,
                step_title: mv.step_title.clone(),
                op_kind: mv.op_kind.clone(),
                tool_name: cur_tool.clone(),
                source_line: mv.source_line,
                from: [r2(cur_x), r2(cur_y), r2(cur_z)],
                to: [r2(cur_x), r2(cur_y), r2(cur_z)],
                from_dia: None,
                to_dia: None,
                collision: false,
                pause_reason: reason,
                released_clamps: released_names,
            });
            continue;
        }

        let next_x = mv.x.unwrap_or(cur_x);
        let next_y = mv.y.unwrap_or(cur_y);
        let next_z = mv.z.unwrap_or(cur_z);

        let tool_fields = cur_tool.as_deref().and_then(|n| prog.tools.get(n));
        let tool_dia = tool_fields
            .and_then(|tf| {
                q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter])
                    .or_else(|| q_val(tf.get("tip_dia"), &[Dimension::Length, Dimension::Diameter]))
            })
            .unwrap_or(10.0);
        let tool_r = (tool_dia / 2.0).max(0.5);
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

        // 1. Check active clamp & vise jaw collisions (CNC-SIM02)
        let mut clamp_hit = false;
        for s in 0..=check_steps {
            let t = (s as f64) / (check_steps as f64);
            let sxp = cur_x + (next_x - cur_x) * t;
            let syp = cur_y + (next_y - cur_y) * t;
            let szp = cur_z + (next_z - cur_z) * t;
            for c in &clamps {
                if !active_clamps.contains(&c.name) {
                    continue;
                }
                if szp < c.z_top - 0.05 && disk_hits_box(sxp, syp, tool_r - 0.05, c) {
                    push_collision(
                        "CNC-SIM02",
                        "workholding_collision",
                        format!(
                            "Tool '{}' at ({:.1}, {:.1}, {:.1})mm collides with active clamp '{}' (top Z={:.1}mm).",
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
            if clamp_hit {
                break;
            }
        }
        if mv.op_kind == "profile_outside" {
            if let Some(jtz) = jaw_top_z {
                if next_z <= jtz + 0.5 - 0.05 {
                    push_collision(
                        "CNC-SIM02",
                        "workholding_collision",
                        format!(
                            "Outer profile with '{}' cuts to Z={:.2}mm, colliding with vise jaws at Z={:.2}mm.",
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

        // 2. Rapid into uncut stock (CNC-SIM01)
        if mv.kind == "rapid" {
            let check_r = (tool_r - cell_diag.max(0.75)).max(0.0);
            for s in 1..=check_steps {
                let t = (s as f64) / (check_steps as f64);
                let sxp = cur_x + (next_x - cur_x) * t;
                let syp = cur_y + (next_y - cur_y) * t;
                let szp = cur_z + (next_z - cur_z) * t;
                if let Some(max_h) = max_height_under_disk(&heights, stock_min, dx, dy, nx, ny, sxp, syp, check_r) {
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
            }
        } else if matches!(mv.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap") {
            let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(cur_z);
            let check_r = (tool_r - cell_diag.max(0.75)).max(0.0);
            if let Some(max_h) = max_height_under_disk(&heights, stock_min, dx, dy, nx, ny, next_x, next_y, check_r) {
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
            let is_wall_mill = matches!(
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

            for &(cx, cy, cz) in &check_points[..n_check] {
                if let Some(local_top) = max_height_under_disk(&heights, stock_min, dx, dy, nx, ny, cx, cy, tool_r + cell_diag) {
                    let immersion = local_top - cz;
                    if is_wall_mill {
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
            }

            // Analytical capsule/disk carving with true tool-tip profile
            let z_floor = stock_min[2];
            if matches!(mv.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap") {
                carve_shaped_disk(
                    &mut heights,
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
            } else if matches!(mv.kind.as_str(), "arc_cw" | "arc_ccw") && (mv.i.is_some() || mv.j.is_some()) {
                // Helical arc entry (full 360° circle around (cur_x + i, cur_y + j))
                let acx = cur_x + mv.i.unwrap_or(0.0);
                let acy = cur_y + mv.j.unwrap_or(0.0);
                let hr = ((cur_x - acx).powi(2) + (cur_y - acy).powi(2)).sqrt();
                let segs = 16usize;
                let dir = if mv.kind == "arc_cw" { -1.0 } else { 1.0 };
                let a0 = (cur_y - acy).atan2(cur_x - acx);
                let mut px = cur_x;
                let mut py = cur_y;
                let mut pz = cur_z;
                for k in 1..=segs {
                    let frac = (k as f64) / (segs as f64);
                    let ang = a0 + dir * 2.0 * std::f64::consts::PI * frac;
                    let nx_p = acx + hr * ang.cos();
                    let ny_p = acy + hr * ang.sin();
                    let nz_p = cur_z + (next_z - cur_z) * frac;
                    carve_shaped_capsule(
                        &mut heights,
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
                        tool_r,
                        tip_shape,
                        z_floor,
                    );
                    px = nx_p;
                    py = ny_p;
                    pz = nz_p;
                }
            } else {
                carve_shaped_capsule(
                    &mut heights,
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
                    tool_r,
                    tip_shape,
                    z_floor,
                );
            }
        }

        let (from_pt, to_pt) = if matches!(mv.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap") {
            let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(cur_z);
            ([r2(next_x), r2(next_y), r2(r_plane)], [r2(next_x), r2(next_y), r2(next_z)])
        } else {
            ([r2(cur_x), r2(cur_y), r2(cur_z)], [r2(next_x), r2(next_y), r2(next_z)])
        };

        if let Some(raw_ev) = mv.meta.get("cad_event") {
            if let Some(ev) = decode_cad_event(raw_ev, seg_idx) {
                cad_events.push(ev);
            }
        }

        segments.push(SimSegment {
            index: seg_idx,
            kind: seg_kind.to_string(),
            setup_index: sm.index,
            step_index: mv.step_index,
            step_title: mv.step_title.clone(),
            op_kind: mv.op_kind.clone(),
            tool_name: cur_tool.clone(),
            source_line: mv.source_line,
            from: from_pt,
            to: to_pt,
            from_dia: None,
            to_dia: None,
            collision: seg_hit,
            pause_reason: None,
            released_clamps: Vec::new(),
        });

        cur_x = next_x;
        cur_y = next_y;
        cur_z = if matches!(mv.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap") {
            mv.meta["r_plane_mm"].as_f64().unwrap_or(retract_z)
        } else {
            next_z
        };
    }

    let final_z_b64 = encode_heights_b64(&heights);
    if let Some((prev_idx, prev_title)) = last_step {
        step_snapshots.push(MillStepSnapshot {
            step_index: prev_idx,
            step_title: prev_title,
            after_segment: segments.len().saturating_sub(1),
            heights_z_b64: final_z_b64.clone(),
        });
    }

    let is_cyl_x = prog
        .stock
        .get("orientation")
        .and_then(EvalVal::as_str)
        .is_some_and(|o| o == "spindle_axis_along_x");
    let (cad_stock_form, cad_stock_dia) = if is_cyl_x {
        let dia = q_val(
            exp_setup.workholding.get("clamp_on_dia"),
            &[Dimension::Length, Dimension::Diameter],
        )
        .unwrap_or_else(|| (stock_max[1] - stock_min[1]).abs());
        ("cylinder_x".to_string(), Some(r2(dia)))
    } else {
        ("block".to_string(), None)
    };
    let (inherited_outer, inherited_z_split, inherited_bottom_pockets, inherited_through_holes) =
        if let Some(pg) = prev_geom {
            let part_h = q_val(exp_setup.datum.get("part_thickness"), &[Dimension::Length])
                .or_else(|| parallels_top_z.filter(|&z| z < 0.0).map(f64::abs))
                .unwrap_or_else(|| stock_min[2].abs().max(1.0));
            let inh_outer = pg.outer.as_ref().map(|c| flip_cad_contour(c, flip_mode));
            let inh_z_split = if inh_outer.is_some() { Some(0.0) } else { None };
            let mut bottom_pockets = Vec::new();
            let mut through_holes: Vec<CadInheritedHole> = Vec::new();
            for (bnd, isls, z_top, z_bot) in &pg.pockets {
                let depth = (z_top - z_bot).max(0.0);
                if depth >= part_h - 0.1 {
                    if let CadContour2D::Circle { cx, cy, dia } = bnd {
                        if isls.is_empty() {
                            let (fx, fy) = flip_xy(*cx, *cy, flip_mode);
                            through_holes.push(CadInheritedHole {
                                x: r2(fx),
                                y: r2(fy),
                                dia: r2(*dia),
                            });
                        }
                    }
                } else if depth > 0.1 {
                    bottom_pockets.push(CadInheritedPocket {
                        boundary: flip_cad_contour(bnd, flip_mode),
                        islands: isls.iter().map(|i| flip_cad_contour(i, flip_mode)).collect(),
                        z_bottom: r2(-part_h),
                        z_top: r2(-part_h + depth),
                    });
                }
            }
            for &(hx, hy, dia, depth) in &pg.holes {
                if depth >= part_h - 0.1 {
                    let (fx, fy) = flip_xy(hx, hy, flip_mode);
                    let dup = through_holes
                        .iter()
                        .any(|h| (h.x - fx).abs() < 0.2 && (h.y - fy).abs() < 0.2);
                    if !dup {
                        through_holes.push(CadInheritedHole {
                            x: r2(fx),
                            y: r2(fy),
                            dia: r2(dia),
                        });
                    }
                }
            }
            (inh_outer, inh_z_split, bottom_pockets, through_holes)
        } else {
            (None, None, Vec::new(), Vec::new())
        };

    // Summarize finished geometry of this setup for downstream setups
    let fin_geom = summarize_finished_mill_geom(stock_max[2], &cad_events);

    let cad_model = CadMillModel {
        stock_form: cad_stock_form,
        stock_dia_mm: cad_stock_dia,
        stock_min: [r2(stock_min[0]), r2(stock_min[1]), r2(stock_min[2])],
        stock_max: [r2(stock_max[0]), r2(stock_max[1]), r2(stock_max[2])],
        events: cad_events,
        inherited_outer,
        inherited_z_split,
        inherited_bottom_pockets,
        inherited_through_holes,
    };

    let sim_out = SetupSimulation {
        setup_index: sm.index,
        title: sm.title.clone(),
        orientation: sm.orientation.clone(),
        tools: tools.clone(),
        segments,
        lathe: None,
        mill: Some(MillSimData {
            resolution: res.as_str().into(),
            stock_min: [r2(stock_min[0]), r2(stock_min[1]), r2(stock_min[2])],
            stock_max: [r2(stock_max[0]), r2(stock_max[1]), r2(stock_max[2])],
            nx,
            ny,
            height_scale: HEIGHT_SCALE_MM,
            initial_z_b64,
            final_z_b64,
            jaw_top_z_mm: jaw_top_z.map(r2),
            parallels_top_z_mm: parallels_top_z.map(r2),
            workholding_type,
            clamps,
            step_snapshots,
            cad: Some(cad_model),
            handoff: handoff_info,
        }),
    };
    (sim_out, fin_geom)
}

fn flip_xy(x: f64, y: f64, flip: &str) -> (f64, f64) {
    if flip == "180deg_about_y" {
        (r2(-x), r2(y))
    } else {
        (r2(x), r2(-y))
    }
}

fn flip_cad_contour(c: &CadContour2D, flip: &str) -> CadContour2D {
    match c {
        CadContour2D::Rect { cx, cy, w, h, corner_rad } => {
            let (fx, fy) = flip_xy(*cx, *cy, flip);
            CadContour2D::Rect {
                cx: fx,
                cy: fy,
                w: *w,
                h: *h,
                corner_rad: *corner_rad,
            }
        }
        CadContour2D::Circle { cx, cy, dia } => {
            let (fx, fy) = flip_xy(*cx, *cy, flip);
            CadContour2D::Circle {
                cx: fx,
                cy: fy,
                dia: *dia,
            }
        }
        CadContour2D::Polygon { pts } => {
            let flipped: Vec<[f64; 2]> = pts
                .iter()
                .rev()
                .map(|p| {
                    let (fx, fy) = flip_xy(p[0], p[1], flip);
                    [fx, fy]
                })
                .collect();
            CadContour2D::Polygon { pts: flipped }
        }
    }
}

fn summarize_finished_mill_geom(initial_z_top: f64, events: &[CadMillEvent]) -> FinishedMillSetupGeom {
    let mut outer: Option<CadContour2D> = None;
    let mut final_top_z = initial_z_top;
    // Preserve pocket insertion order while deduplicating by boundary JSON
    let mut pocket_order: Vec<String> = Vec::new();
    let mut pocket_map: HashMap<String, (CadContour2D, Vec<CadContour2D>, f64, f64)> = HashMap::new();
    let mut hole_map: HashMap<(i64, i64), (f64, f64, f64, f64)> = HashMap::new();

    for ev in events {
        match ev {
            CadMillEvent::Face { z_new, .. } => {
                if *z_new < final_top_z {
                    final_top_z = *z_new;
                }
            }
            CadMillEvent::OuterProfile { contour, .. } => {
                outer = Some(contour.clone());
            }
            CadMillEvent::Pocket {
                boundary,
                islands,
                z_top,
                z_bottom,
                ..
            } => {
                let key = serde_json::to_string(boundary).unwrap_or_default();
                if let Some(entry) = pocket_map.get_mut(&key) {
                    entry.2 = entry.2.max(*z_top);
                    entry.3 = entry.3.min(*z_bottom);
                    if !islands.is_empty() {
                        entry.1 = islands.clone();
                    }
                } else {
                    pocket_order.push(key.clone());
                    pocket_map.insert(key, (boundary.clone(), islands.clone(), *z_top, *z_bottom));
                }
            }
            CadMillEvent::Hole {
                x,
                y,
                depth,
                dia,
                hole_kind,
                ..
            } => {
                if matches!(hole_kind.as_str(), "drill" | "bore" | "ream" | "tap") {
                    let key = ((x * 100.0).round() as i64, (y * 100.0).round() as i64);
                    hole_map
                        .entry(key)
                        .and_modify(|e| {
                            e.2 = e.2.max(*dia);
                            e.3 = e.3.max(*depth);
                        })
                        .or_insert((*x, *y, *dia, *depth));
                }
            }
            _ => {}
        }
    }

    let pockets = pocket_order
        .into_iter()
        .filter_map(|k| pocket_map.remove(&k))
        .collect();
    let mut holes: Vec<(f64, f64, f64, f64)> = hole_map.into_values().collect();
    holes.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.total_cmp(&b.1)));

    FinishedMillSetupGeom {
        outer,
        pockets,
        holes,
        removed_top_alw: (initial_z_top - final_top_z).max(0.0),
    }
}

fn decode_cad_event(raw: &serde_json::Value, at_segment: usize) -> Option<CadMillEvent> {
    let mut obj = raw.as_object()?.clone();
    obj.insert("at_segment".to_string(), serde_json::json!(at_segment));
    serde_json::from_value::<CadMillEvent>(serde_json::Value::Object(obj)).ok()
}

fn infer_mill_stock_box(
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
    sm: &SetupMotion,
    prev_geom: Option<&FinishedMillSetupGeom>,
) -> ([f64; 3], [f64; 3]) {
    let mut face_top: Option<f64> = None;
    let mut op_z_top: Option<f64> = None;
    for st in &exp_setup.steps {
        for op in &st.ops {
            if op.kind == "face_mill" {
                if let Some(fz) = q_val(op.fields.get("from_z"), &[Dimension::Length]) {
                    face_top = Some(face_top.map_or(fz, |p| p.max(fz)));
                }
            }
            if let Some(zt) = q_val(op.fields.get("z_top"), &[Dimension::Length]) {
                op_z_top = Some(op_z_top.map_or(zt, |p| p.max(zt)));
            }
        }
    }

    if let Some(EvalVal::Tuple(t)) = prog.stock.get("size") {
        if t.len() == 3 {
            let sx = t[0].as_qty().map(|q| q.value).unwrap_or(100.0);
            let sy = t[1].as_qty().map(|q| q.value).unwrap_or(100.0);
            let sz = t[2].as_qty().map(|q| q.value).unwrap_or(25.0);
            let z_top = face_top.or(op_z_top).unwrap_or(0.0).max(0.0);
            let z_min = if let Some(pt_h) = q_val(exp_setup.datum.get("part_thickness"), &[Dimension::Length]) {
                -pt_h
            } else if let Some(pg) = prev_geom {
                z_top - (sz - pg.removed_top_alw).max(1.0)
            } else {
                z_top - sz
            };
            return ([-sx / 2.0, -sy / 2.0, z_min], [sx / 2.0, sy / 2.0, z_top]);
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
        return ([-50.0, -50.0, -25.0], [50.0, 50.0, 0.0]);
    }
    if let Some(cd) = q_val(exp_setup.workholding.get("clamp_on_dia"), &[Dimension::Length, Dimension::Diameter]) {
        let r = cd / 2.0;
        let z_top = op_z_top.unwrap_or(r).max(max_z);
        return (
            [min_x - 20.0, -r, -r.max(-min_z)],
            [max_x.max(0.0) + 10.0, r, z_top],
        );
    }
    let z_top = face_top.or(op_z_top).unwrap_or(max_z.max(0.0));
    (
        [min_x - 15.0, min_y - 15.0, (min_z - 5.0).min(z_top - 10.0)],
        [max_x + 15.0, max_y + 15.0, z_top],
    )
}

fn extract_sim_clamps(wh: &HashMap<String, EvalVal>) -> Vec<SimClampBox> {
    let mut out = Vec::new();
    let Some(EvalVal::List(items)) = wh.get("keep_out") else {
        return out;
    };
    for it in items {
        if let EvalVal::Call { name, kwargs, .. } = it {
            if name != "clamp" {
                continue;
            }
            let cname = kwargs
                .get("name")
                .and_then(EvalVal::as_str)
                .unwrap_or("clamp")
                .to_string();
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
            let z_top = q_val(kwargs.get("z_top"), &[Dimension::Length]).unwrap_or(15.0);
            if let (Some((cx, cy)), Some((sx, sy))) = (center, size) {
                out.push(SimClampBox {
                    name: cname,
                    x_min: r2(cx - sx / 2.0),
                    x_max: r2(cx + sx / 2.0),
                    y_min: r2(cy - sy / 2.0),
                    y_max: r2(cy + sy / 2.0),
                    z_top: r2(z_top),
                    released_at_segment: None,
                });
            }
        }
    }
    out
}

fn disk_hits_box(x: f64, y: f64, r: f64, c: &SimClampBox) -> bool {
    let cx = x.clamp(c.x_min, c.x_max);
    let cy = y.clamp(c.y_min, c.y_max);
    let dx = x - cx;
    let dy = y - cy;
    (dx * dx + dy * dy) <= r.max(0.0).powi(2)
}

#[allow(clippy::too_many_arguments)]
fn max_height_under_disk(
    heights: &[f64],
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
        for ix in ix_min..=(ix_max as usize) {
            let cx = stock_min[0] + (ix as f64 + 0.5) * dx;
            let ddx = cx - x;
            if r <= 1e-6 {
                if ddx.abs() <= dx * 0.55 && ddy.abs() <= dy * 0.55 {
                    let h = heights[iy * nx + ix];
                    best = Some(best.map_or(h, |b| b.max(h)));
                }
            } else if ddx * ddx + ddy * ddy <= r2_lim {
                let h = heights[iy * nx + ix];
                best = Some(best.map_or(h, |b| b.max(h)));
            }
        }
    }
    best
}

#[allow(clippy::too_many_arguments)]
fn carve_shaped_disk(
    heights: &mut [f64],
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
) {
    let eff_r = r + 0.08;
    let ix_min = (((x - eff_r - stock_min[0]) / dx).floor() as isize).max(0) as usize;
    let ix_max = (((x + eff_r - stock_min[0]) / dx).ceil() as isize).min((nx - 1) as isize);
    let iy_min = (((y - eff_r - stock_min[1]) / dy).floor() as isize).max(0) as usize;
    let iy_max = (((y + eff_r - stock_min[1]) / dy).ceil() as isize).min((ny - 1) as isize);
    if ix_max < ix_min as isize || iy_max < iy_min as isize {
        return;
    }
    let r2_lim = eff_r * eff_r;
    for iy in iy_min..=(iy_max as usize) {
        let cy = stock_min[1] + (iy as f64 + 0.5) * dy;
        let ddy = cy - y;
        let row_off = iy * nx;
        for ix in ix_min..=(ix_max as usize) {
            let cx = stock_min[0] + (ix as f64 + 0.5) * dx;
            let ddx = cx - x;
            let d2 = ddx * ddx + ddy * ddy;
            if d2 <= r2_lim {
                let z_cut = shape.z_at_radius(tip_z, d2.sqrt().min(r)).max(z_floor);
                let idx = row_off + ix;
                if z_cut < heights[idx] {
                    heights[idx] = z_cut;
                }
            }
        }
    }
}

/// Analytical 2D capsule sweep: visits every grid cell in the segment's bounding box ONCE,
/// computing exact closest-point distance and interpolated Z along `(x0,y0,z0)->(x1,y1,z1)`.
#[allow(clippy::too_many_arguments)]
fn carve_shaped_capsule(
    heights: &mut [f64],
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
) {
    let vx = x1 - x0;
    let vy = y1 - y0;
    let seg_len2 = vx * vx + vy * vy;
    if seg_len2 < 1e-8 {
        carve_shaped_disk(heights, stock_min, dx, dy, nx, ny, x1, y1, r, shape, z0.min(z1), z_floor);
        return;
    }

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
        return;
    }

    let r2_lim = eff_r * eff_r;
    let inv_len2 = 1.0 / seg_len2;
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
                if z_cut < heights[idx] {
                    heights[idx] = z_cut;
                }
            }
        }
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
        assert_eq!(mill.nx, 224);
        assert!(mill.ny >= 140 && mill.ny <= 155);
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
        let res = compile_program_full(src, None, None, None, None, Some("standard"));
        assert!(!res.ok, "Expected rapid crash to fail compile");
        let sim = res.simulation.expect("simulation attached on crash");
        assert!(!sim.ok);
        let hit = sim
            .collisions
            .iter()
            .find(|c| c.code == "CNC-SIM01")
            .expect("Expected CNC-SIM01 rapid-into-stock collision");
        assert_eq!(hit.source_line, 10);
        assert!(hit.z < 0.0, "Crash Z should be inside stock (< 0), got {}", hit.z);
        assert!(res.validation.diagnostics.iter().any(|d| d.code == "CNC-SIM01" && d.span.unwrap().line == 10));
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

        // 1. Manual Pickup mode (has_probe: false)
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
        assert!(op2_man_nc.contains("M00 (CONFIRM G55 DATUM PICKUP BEFORE CUTTING OP 2)"), "Missing M00 pickup:\n{op2_man_nc}");
        assert!(op2_man_nc.contains("(1. FLIP PLATE 180 DEG ABOUT X"), "Missing manual checklist:\n{op2_man_nc}");
        assert!(!op2_man_nc.contains("G65"), "Manual mode must NOT emit Renishaw G65 probe cycles:\n{op2_man_nc}");

        let op2_man_mill = man_sim.setups[1].mill.as_ref().expect("Op 2 mill data");
        let handoff_man = op2_man_mill.handoff.as_ref().expect("Op 2 manual handoff");
        assert_eq!(handoff_man.mode, "manual");
        assert_eq!(handoff_man.work_offset, "G55");
        assert_eq!(handoff_man.from_datum, "D_CENTER_BORE");
        assert!(handoff_man.checklist.len() >= 3);
        assert!(!man_sim.setups[1].segments.iter().any(|s| s.kind == "probe"));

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

        // 2. With Probe mode (has_probe: true)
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
        assert!(op2_prb_nc.contains("G65 P9811 Z4.5 S55"), "Missing Renishaw Z surface probe:\n{op2_prb_nc}");
        assert!(op2_prb_nc.contains("G65 P9833"), "Missing Renishaw probe OFF:\n{op2_prb_nc}");

        let probe_segs = prb_sim.setups[1]
            .segments
            .iter()
            .filter(|s| s.kind == "probe" && s.op_kind == "datum_pickup")
            .count();
        assert!(probe_segs >= 8, "Expected 3D probe touch segments, got {probe_segs}");
        let op2_prb_mill = prb_sim.setups[1].mill.as_ref().expect("Op 2 probe mill data");
        let handoff_prb = op2_prb_mill.handoff.as_ref().expect("Op 2 probe handoff");
        assert_eq!(handoff_prb.mode, "probe");
        assert_eq!(op2_prb_mill.cad.as_ref().unwrap().inherited_bottom_pockets.len(), 2);
        assert!(!op2_prb_mill.cad.as_ref().unwrap().inherited_through_holes.is_empty());

        // 3. Sensor_Bracket_VMC Op 2 also inherits Op 1 outer profile + underside pocket cleanly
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
        let brk_cad2 = brk.simulation.unwrap().setups[1].mill.as_ref().unwrap().cad.clone().unwrap();
        assert!(brk_cad2.inherited_outer.is_some());
        assert_eq!(brk_cad2.inherited_z_split, Some(0.0));
        assert_eq!(brk_cad2.inherited_bottom_pockets.len(), 1);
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
}
