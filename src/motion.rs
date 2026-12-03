//! Controller-neutral MotionPlan, tooling maps, post-processor options,
//! cycle-time estimator, and bidirectional SourceMap for ClearNC v2.

use std::collections::HashMap;

use serde::{Deserialize, Serialize};

/// Decoupled controller tool assignment: physical magazine/turret slot (`tool_number`),
/// optional length offset register (`length_offset_number`, defaults to `tool_number`),
/// and optional diameter/radius offset register (`diameter_offset_number`, defaults to `tool_number`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct ToolSlot {
    pub tool_number: usize,
    #[serde(default, alias = "length_offset")]
    pub length_offset_number: Option<usize>,
    #[serde(default, alias = "diameter_offset")]
    pub diameter_offset_number: Option<usize>,
}

impl ToolSlot {
    pub const fn simple(tool_number: usize) -> Self {
        Self {
            tool_number,
            length_offset_number: None,
            diameter_offset_number: None,
        }
    }

    pub const fn new(
        tool_number: usize,
        length_offset_number: Option<usize>,
        diameter_offset_number: Option<usize>,
    ) -> Self {
        Self {
            tool_number,
            length_offset_number,
            diameter_offset_number,
        }
    }

    pub const fn h_offset(self) -> usize {
        match self.length_offset_number {
            Some(h) => h,
            None => self.tool_number,
        }
    }

    pub const fn d_offset(self) -> usize {
        match self.diameter_offset_number {
            Some(d) => d,
            None => self.tool_number,
        }
    }
}

/// Maps ClearNC tool names to decoupled `(T, H, D)` controller registers.
pub type ToolingMap = HashMap<String, ToolSlot>;

/// Convert a legacy `HashMap<String, usize>` (tool name -> pocket number) into a `ToolingMap`
/// where `H` and `D` default to `T`.
pub fn tooling_map_from_pockets(pockets: &HashMap<String, usize>) -> ToolingMap {
    pockets
        .iter()
        .map(|(k, &v)| (k.clone(), ToolSlot::simple(v)))
        .collect()
}

/// Specification for emitting a soft-jaw pocket sub-program alongside a milling setup.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SoftJawSpec {
    pub contour_name: String,
    pub pocket_points: Vec<(f64, f64)>,
    pub pocket_depth_mm: f64,
    #[serde(default = "default_soft_jaw_step_down")]
    pub step_down_mm: f64,
    #[serde(default = "default_soft_jaw_retract")]
    pub retract_z_mm: f64,
    #[serde(default = "default_soft_jaw_clearance")]
    pub clearance_z_mm: f64,
    #[serde(default)]
    pub tool_name: Option<String>,
    #[serde(default = "default_soft_jaw_rpm")]
    pub spindle_rpm: f64,
    #[serde(default = "default_soft_jaw_feed")]
    pub feed_mm_min: f64,
}

fn default_soft_jaw_step_down() -> f64 {
    2.5
}
fn default_soft_jaw_retract() -> f64 {
    25.0
}
fn default_soft_jaw_clearance() -> f64 {
    2.0
}
fn default_soft_jaw_rpm() -> f64 {
    6000.0
}
fn default_soft_jaw_feed() -> f64 {
    1000.0
}

/// Production post-processor options for 3-axis VMC (`mitsubishi_m80`, `fanuc_mill`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Mill3PostOptions {
    /// Override active `G52 X.. Y.. Z..` vise-station shift per 1-based setup index.
    #[serde(default)]
    pub g52_shifts: HashMap<usize, [f64; 3]>,
    /// Override work offset (`G54`..`G59`) per 1-based setup index.
    #[serde(default)]
    pub work_offsets: HashMap<usize, String>,
    /// Extra datum-instruction header comments per 1-based setup index.
    #[serde(default)]
    pub datum_comments: HashMap<usize, Vec<String>>,
    /// Emit `T{next}` pre-staging block right after `T{cur} M06` for ATC double-arm changers.
    #[serde(default)]
    pub prestage_next_tool: bool,
    /// Flip `G02`/`G03` arc direction automatically on `-Z` approach setups (matches D2O `milling_nc_post`).
    #[serde(default = "default_true")]
    pub flip_arcs_on_neg_z: bool,
    /// Emit dedicated soft-jaw pocket sub-programs (`setup_N_soft_jaws`) when a setup uses `soft_jaws`.
    #[serde(default)]
    pub emit_soft_jaw_subprograms: bool,
    /// Emit `(D..)` diameter offset annotation / G41-G42 compatibility when D != T.
    #[serde(default = "default_true")]
    pub emit_diameter_offset_comment: bool,
}

fn default_true() -> bool {
    true
}

impl Default for Mill3PostOptions {
    fn default() -> Self {
        Self {
            g52_shifts: HashMap::new(),
            work_offsets: HashMap::new(),
            datum_comments: HashMap::new(),
            prestage_next_tool: false,
            flip_arcs_on_neg_z: true,
            emit_soft_jaw_subprograms: false,
            emit_diameter_offset_comment: true,
        }
    }
}

/// Lathe threading G-code cycle format.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ThreadCycleMode {
    /// Multi-pass `G92 X.. Z.. F..` blocks (ClearNC v1 default).
    G92,
    /// Two-line Syntec 22TA / Fanuc `G76 P.. Q.. R..` + `G76 X.. Z.. R.. P.. Q.. F..`.
    G76TwoLine,
    /// One-line Fanuc `G76 X.. Z.. I.. K.. D.. A.. F..`.
    G76OneLine,
}

/// Production post-processor options for Lathe (`syntec_22ta`, `fanuc_lathe`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LathePostOptions {
    /// Optional global override for threading cycle (`G76TwoLine`, `G76OneLine`, `G92`).
    /// When `None`, each `thread` op's own `cycle` field is honored (defaulting to `G92`).
    #[serde(default)]
    pub thread_cycle: Option<ThreadCycleMode>,
    /// M-code to engage tailstock quill (default `"M21"`).
    #[serde(default = "default_tailstock_engage")]
    pub tailstock_engage_code: String,
    /// M-code to retract tailstock quill (default `"M22"`).
    #[serde(default = "default_tailstock_retract")]
    pub tailstock_retract_code: String,
    /// If true, emit separate NC programs per setup (`CompiledGcode::Setups`) instead of a combined single file.
    #[serde(default)]
    pub split_setups: bool,
    /// Emit `G28 U0.` / `G28 W0.` before tool changes and program end (Syntec/Fanuc shop convention).
    #[serde(default)]
    pub use_g28_home: bool,
}

fn default_tailstock_engage() -> String {
    "M21".into()
}
fn default_tailstock_retract() -> String {
    "M22".into()
}

impl Default for LathePostOptions {
    fn default() -> Self {
        Self {
            thread_cycle: None,
            tailstock_engage_code: default_tailstock_engage(),
            tailstock_retract_code: default_tailstock_retract(),
            split_setups: false,
            use_g28_home: false,
        }
    }
}

/// Unified compile configuration for `compile_program_with_config` and `compile_ast`.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct CompileOptions {
    #[serde(default)]
    pub controller: Option<String>,
    #[serde(default)]
    pub tooling_map: Option<ToolingMap>,
    #[serde(default)]
    pub program_number: Option<u32>,
    #[serde(default)]
    pub optimize_tool_changes: Option<bool>,
    #[serde(default)]
    pub resolution: Option<String>,
    #[serde(default)]
    pub mill3_post: Mill3PostOptions,
    #[serde(default)]
    pub lathe_post: LathePostOptions,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Move {
    pub kind: String,
    pub x: Option<f64>,
    pub y: Option<f64>,
    pub z: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub a: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub b: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub c: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tx: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ty: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tz: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub work_plane: Option<String>,
    pub dia: Option<f64>,
    pub i: Option<f64>,
    pub j: Option<f64>,
    pub r: Option<f64>,
    pub feed: Option<f64>,
    pub feed_mode: Option<String>,
    pub spindle_rpm: Option<f64>,
    pub surface_speed_m_min: Option<f64>,
    pub max_rpm: Option<f64>,
    pub spindle_dir: Option<String>,
    pub coolant: Option<String>,
    pub tool_name: Option<String>,
    pub meta: serde_json::Value,
    pub setup_title: String,
    pub step_index: usize,
    pub step_title: String,
    pub op_kind: String,
    pub source_line: usize,
    pub transform_label: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SetupMotion {
    pub index: usize,
    pub title: String,
    pub orientation: String,
    pub work_offset: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub g52_shift: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub datum_comments: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub soft_jaw: Option<SoftJawSpec>,
    #[serde(default)]
    pub flipped: bool,
    pub moves: Vec<Move>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MotionPlan {
    pub program_name: String,
    pub flavor: String,
    pub material: String,
    pub tools_used: Vec<String>,
    pub setups: Vec<SetupMotion>,
}

impl MotionPlan {
    pub fn estimate_cycle_seconds(&self, rapid_mm_min: f64, tool_change_s: f64) -> f64 {
        let mut total_s = 0.0;
        for setup in &self.setups {
            let (mut cx, mut cy, mut cz) = (0.0, 0.0, 0.0);
            let mut cur_feed = 300.0;
            let mut cur_rpm = 1000.0;
            for mv in &setup.moves {
                if mv.kind == "tool_change" {
                    total_s += tool_change_s;
                    continue;
                }
                if mv.kind == "dwell" {
                    total_s += mv.meta["seconds"].as_f64().unwrap_or(0.0).max(0.0);
                    continue;
                }
                if mv.kind == "spindle" {
                    if let Some(rpm) = mv.spindle_rpm {
                        cur_rpm = rpm;
                    } else if mv.surface_speed_m_min.is_some() {
                        cur_rpm = mv.max_rpm.unwrap_or(2500.0).min(1200.0);
                    }
                    continue;
                }
                if let Some(f) = mv.feed {
                    cur_feed = if mv.feed_mode.as_deref() == Some("mm_rev") {
                        f * cur_rpm
                    } else {
                        f
                    };
                }
                let nx = mv.dia.map(|d| d / 2.0).or(mv.x).unwrap_or(cx);
                let ny = mv.y.unwrap_or(cy);
                let nz = mv.z.unwrap_or(cz);
                let dist = ((nx - cx).powi(2) + (ny - cy).powi(2) + (nz - cz).powi(2)).sqrt();
                match mv.kind.as_str() {
                    "rapid" => total_s += (dist / rapid_mm_min.max(1.0)) * 60.0,
                    "linear" | "arc_cw" | "arc_ccw" => total_s += (dist / cur_feed.max(1.0)) * 60.0,
                    "probe" => total_s += (dist / 1500.0) * 60.0 + 0.5,
                    "cycle_drill" | "cycle_peck" | "cycle_tap" => {
                        let d = mv.meta["depth_mm"].as_f64().unwrap_or(10.0).abs();
                        total_s += (2.0 * d / cur_feed.max(1.0)) * 60.0;
                    }
                    "cycle_thread" => {
                        let passes = mv.meta["passes"].as_u64().unwrap_or(6) as f64;
                        let len = mv.meta["length_mm"].as_f64().unwrap_or(20.0).abs();
                        let pitch = mv.meta["pitch_mm"].as_f64().unwrap_or(1.5);
                        let tfeed = (cur_rpm * pitch).max(1.0);
                        total_s += passes * ((len / tfeed) * 60.0 + 0.4);
                    }
                    _ => {}
                }
                cx = nx;
                cy = ny;
                cz = nz;
            }
        }
        (total_s * 100.0).round() / 100.0
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TraceEntry {
    pub setup_index: usize,
    pub setup_title: String,
    pub step_index: usize,
    pub step_title: String,
    pub source_line: usize,
    pub gcode_start_line: usize,
    pub gcode_end_line: usize,
    pub tools: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SourceMap {
    pub program_name: String,
    pub controller: String,
    pub entries: Vec<TraceEntry>,
}

impl SourceMap {
    pub fn step_for_gcode_line(&self, gcode_line: usize) -> Option<&TraceEntry> {
        self.entries
            .iter()
            .find(|e| gcode_line >= e.gcode_start_line && gcode_line <= e.gcode_end_line)
    }
}

/// All 10 canonical plain-English 6-sided setup `flip` values covering all 6 block faces
/// plus flat in-vise spins.
pub const CANONICAL_FLIP_MODES: &[&str] = &[
    "none",
    "flip_front_to_back",
    "flip_left_to_right",
    "stand_right_up",
    "stand_left_up",
    "stand_front_up",
    "stand_back_up",
    "turn_90_cw",
    "turn_90_ccw",
    "turn_180",
];

/// Normalize a canonical plain-English `flip` value or legacy angle alias into its
/// canonical plain-English identifier. Returns `None` for unrecognized/typo values.
pub fn normalize_flip_mode(raw: &str) -> Option<&'static str> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "none" => Some("none"),
        "flip_front_to_back" | "180deg_about_x" | "flip_180_x" => Some("flip_front_to_back"),
        "flip_left_to_right" | "180deg_about_y" | "flip_180_y" => Some("flip_left_to_right"),
        "stand_right_up" | "-90deg_about_y" => Some("stand_right_up"),
        "stand_left_up" | "90deg_about_y" | "+90deg_about_y" => Some("stand_left_up"),
        "stand_front_up" | "90deg_about_x" | "+90deg_about_x" => Some("stand_front_up"),
        "stand_back_up" | "-90deg_about_x" => Some("stand_back_up"),
        "turn_90_cw" | "-90deg_about_z" => Some("turn_90_cw"),
        "turn_90_ccw" | "90deg_about_z" | "+90deg_about_z" | "rotate_90_z" => Some("turn_90_ccw"),
        "turn_180" | "180deg_about_z" | "flip_180_z" => Some("turn_180"),
        _ => None,
    }
}

/// Normalize a `flip` string, falling back to `"flip_front_to_back"` when omitted or unrecognized.
pub fn normalize_flip_mode_or_default(raw: Option<&str>) -> &'static str {
    raw.and_then(normalize_flip_mode)
        .unwrap_or("flip_front_to_back")
}

/// True when `raw` normalizes to `"flip_left_to_right"` (180° about Y: `x -> -x, y -> y`).
pub fn is_flip_about_y(raw: &str) -> bool {
    matches!(normalize_flip_mode(raw), Some("flip_left_to_right"))
}

/// Transform a 2D XY coordinate from the prior setup into the current setup for planar flips
/// (`flip_front_to_back`, `flip_left_to_right`) and flat table spins (`none`, `turn_90_cw`,
/// `turn_90_ccw`, `turn_180`).
pub fn transform_xy_for_flip(x: f64, y: f64, raw_flip: &str) -> (f64, f64) {
    match normalize_flip_mode(raw_flip).unwrap_or("flip_front_to_back") {
        "none" => (x, y),
        "flip_left_to_right" => (-x, y),
        "flip_front_to_back" => (x, -y),
        "turn_90_cw" => (y, -x),
        "turn_90_ccw" => (-y, x),
        "turn_180" => (-x, -y),
        _ => (x, y),
    }
}

/// Inverse of `transform_xy_for_flip`: maps a current-setup `(x, y)` coordinate back to the
/// prior setup's `(x, y)` frame (used when sampling Op 1 heightfields from Op 2).
pub fn inverse_transform_xy_for_flip(x: f64, y: f64, raw_flip: &str) -> (f64, f64) {
    match normalize_flip_mode(raw_flip).unwrap_or("flip_front_to_back") {
        "none" => (x, y),
        "flip_left_to_right" => (-x, y),
        "flip_front_to_back" => (x, -y),
        "turn_90_cw" => (-y, x),
        "turn_90_ccw" => (y, -x),
        "turn_180" => (-x, -y),
        _ => (x, y),
    }
}
