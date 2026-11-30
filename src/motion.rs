//! Controller-neutral MotionPlan, cycle-time estimator, and bidirectional SourceMap.

use serde::{Deserialize, Serialize};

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
