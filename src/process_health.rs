//! Physics-backed Process Health & Parameter Tuner engine for ClearNC Studio.
//!
//! Evaluates material-aware cutting windows (Vc, chip load / feed, DOC / stepdown),
//! coupled spindle power & load %, Euler-Bernoulli workpiece/tool deflection (µm),
//! material removal rate (MRR), per-operation cycle time, and Safe/Balanced/Fast presets
//! across Lathe, 3-Axis Mill, 5-Axis Mill, and Mill-Turn programs.

use std::collections::HashMap;
use std::f64::consts::PI;

use serde::{Deserialize, Serialize};

use crate::expander::{EvalVal, ExpandedOp, ExpandedProgram, ExpandedSetup};
use crate::machines::MachineProfile;
use crate::motion::MotionPlan;
use crate::turning_geom;
use crate::units::Dimension;

// ============================================================================
// Public JSON Report Types
// ============================================================================

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ParamGauge {
    pub label: String,
    pub unit: String,
    pub prog_value: f64,
    pub prog_unit: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub actual_vc_m_min: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub actual_rpm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub actual_fz_mm_tooth: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub secondary_text: Option<String>,
    pub opt_min: f64,
    pub opt_max: f64,
    pub scale_min: f64,
    pub scale_max: f64,
    /// `"optimal"` | `"low"` | `"high"` | `"risk"`
    pub status: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ParamPreset {
    pub speed: f64,
    pub speed_unit: String,
    pub feed: f64,
    pub feed_unit: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub doc: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub doc_unit: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ParamPresets {
    pub safe: ParamPreset,
    pub balanced: ParamPreset,
    pub fast: ParamPreset,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EditableFields {
    pub speed_key: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feed_key: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub doc_key: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ProcessHealthOp {
    pub setup_index: usize,
    pub setup_title: String,
    /// Optional workholding stage name (e.g. `"1A"` / `"1B"`) when multi-stage clamping is active; `None` on single-stage setups.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stage_name: Option<String>,
    pub step_index: usize,
    pub step_title: String,
    pub op_kind: String,
    /// Target contour or boundary name (e.g. `"boss_a"`, `"slot_l"`), populated when the op targets a contour/boundary.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub contour: Option<String>,
    pub tool_name: String,
    pub tool_summary: String,
    pub source_line: usize,
    /// 1-based operation index within its step.
    pub op_index: usize,
    pub speed: ParamGauge,
    pub feed: ParamGauge,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub doc: Option<ParamGauge>,
    pub spindle_load_pct: f64,
    pub power_kw: f64,
    pub machine_power_kw: f64,
    /// Required spindle torque at actual programmed RPM (N·m).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub req_torque_nm: Option<f64>,
    /// Available spindle torque at actual programmed RPM from constant-torque / constant-power curve (N·m).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub avail_torque_nm: Option<f64>,
    /// Available spindle power at actual programmed RPM (kW), linearly derated below base speed.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub avail_power_kw: Option<f64>,
    /// Spindle torque utilization `%` (`req_torque_nm / avail_torque_nm * 100`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub torque_load_pct: Option<f64>,
    /// `"optimal"` (<= 85%) | `"caution"` (85–100%) | `"risk"` (> 100%)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub torque_status: Option<String>,
    pub cutting_force_n: f64,
    /// Peak resultant cutting force (N) from first-principles `cutting_physics`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub peak_force_n: Option<f64>,
    /// Flute-root web-core von Mises stress (MPa) from `cutting_physics`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub von_mises_stress_mpa: Option<f64>,
    /// Flute-root cyclic allowable stress utilization `%` (`100.0 * von_mises / allowable`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stress_utilization_pct: Option<f64>,
    /// Volumetric chip-gullet packing `%` (`100.0 * gullet_packing_ratio`, safe `<= 35%`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gullet_packing_pct: Option<f64>,
    /// True when cutting speed falls inside the Built-Up Edge (BUE) cold-welding zone.
    #[serde(default)]
    pub in_bue_zone: bool,
    pub deflection_um: f64,
    /// `"optimal"` (<= 25 µm) | `"caution"` (25–50 µm) | `"risk"` (> 50 µm)
    pub deflection_status: String,
    /// Peak drill-shank torsional/buckling demand as % of fluted-core yield torque (`twist_drill` only — Issue #42).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drill_torsion_pct: Option<f64>,
    /// `"optimal"` (<= 50%) | `"caution"` (50–75%) | `"risk"` (> 75%)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drill_torsion_status: Option<String>,
    pub mrr_cm3_min: f64,
    pub est_cycle_s: f64,
    /// `"optimal"` | `"caution"` | `"risk"`
    pub overall_status: String,
    /// Concise 1-line inline reason summarizing why this operation is `"caution"` or `"risk"` (`None` when `"optimal"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub status_reason: Option<String>,
    pub summary_note: String,
    pub presets: ParamPresets,
    pub editable_fields: EditableFields,
    pub is_milling: bool,
    pub work_hardening: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_dia_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flutes: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nose_rad_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub auto_derived: Vec<crate::auto_params::AutoDerivedField>,
    /// Physics-validated Rapid / Feed / Spindle panel override envelope for shop-floor operator control.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub override_envelope: Option<OverrideEnvelope>,
}

/// First-principles validated machine-panel override envelope (Rapid %, Feed %, Spindle %)
/// computed directly from `cutting_physics`, chip-load rubbing bounds, BUE speed floor,
/// and the active machine's torque/power curve.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OverrideEnvelope {
    /// Recommended prove-out Rapid override `%` (e.g. `25`).
    pub rapid_prove_out_pct: u32,
    /// Max safe Rapid override `%` once prove-out approach is confirmed (`100`).
    pub rapid_max_pct: u32,
    /// Minimum safe Feed override `%` (above work-hardening rubbing floor `h_min`).
    pub feed_min_pct: u32,
    /// Recommended "make it safer" Feed override `%` (lowers force while staying above rubbing floor).
    pub feed_safer_pct: u32,
    /// Maximum safe Feed override `%` (bounded by flute-core stress, deflection, gullet & torque).
    pub feed_max_pct: u32,
    /// Minimum safe Spindle override `%` (bounded by BUE speed floor, `1/S%` chip-load spike & torque).
    pub spindle_min_pct: u32,
    /// Recommended "make it safer" Spindle override `%` (`100` in work-hardening stainless).
    pub spindle_safer_pct: u32,
    /// Maximum safe Spindle override `%` (bounded by `max_rpm`, `Vc_max`, and rubbing floor).
    pub spindle_max_pct: u32,
    /// True for synchronized pitch-locked cycles (`tap`, `thread`) where overrides must stay 100%.
    pub locked_100: bool,
    /// True when lowering Feed & Spindle together (e.g. 70% + 70%) keeps chip load 100% while triggering BUE.
    pub forbid_joint_spindle_drop: bool,
    /// Carbide BUE cold-welding floor in m/min when applicable (e.g. `45.0` for SUS304).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bue_floor_vc_m_min: Option<f64>,
    /// Kienzle chip-thickness exponent `mc` (`F ∝ fz^(1 - mc)`) for live interactive override scaling.
    pub kienzle_mc: f64,
    pub base_rpm: f64,
    pub base_feed_mm_min: f64,
    pub base_vc_m_min: f64,
    pub base_fz_mm: f64,
    pub fz_opt_min_mm: f64,
    pub fz_opt_max_mm: f64,
    pub vc_opt_max_m_min: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub base_stress_pct: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub base_force_n: Option<f64>,
    pub max_rpm: f64,
    /// Concise 1-line "make it safer" operator instruction.
    pub make_safer_tip: String,
    /// Concise 1-line "DO NOT DO" operator rule with physical reason.
    pub do_not_do: String,
}

/// Proactive cumulative tool-life / cut-distance advisory for work-hardening & abrasive alloys.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ToolLifeAdvisory {
    pub tool_name: String,
    pub tool_summary: String,
    pub substrate: String,
    pub material_family: String,
    /// Total accumulated engaged cutting path distance across the program (meters).
    pub total_cut_dist_m: f64,
    /// Total accumulated engaged in-cut machining time across the program (minutes).
    pub total_cut_min: f64,
    /// Recommended continuous cutting distance threshold before edge check / insert index (meters).
    pub threshold_dist_m: f64,
    /// Recommended continuous cutting time threshold before edge check / insert index (minutes).
    pub threshold_min: f64,
    /// `"info"` (1.0x–1.5x threshold) | `"warning"` (>= 1.5x threshold)
    pub severity: String,
    pub message: String,
    pub recommendation: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ProcessHealthReport {
    pub flavor: String,
    pub material_input: String,
    pub material_family: String,
    pub machine_name: String,
    pub machine_power_kw: f64,
    /// Machine spindle base speed (RPM) separating constant-torque and constant-power zones.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub machine_base_rpm: Option<f64>,
    /// Machine peak rated spindle torque in the constant-torque zone (N·m).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub machine_max_torque_nm: Option<f64>,
    /// `"optimal"` | `"caution"` | `"risk"`
    pub overall_status: String,
    pub optimal_count: usize,
    pub caution_count: usize,
    pub risk_count: usize,
    pub total_cycle_s: f64,
    pub peak_load_pct: f64,
    pub peak_deflection_um: f64,
    pub ops: Vec<ProcessHealthOp>,
    /// Proactive cumulative tool-life / cut-distance advisories for work-hardening & abrasive alloys.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tool_life_advisories: Vec<ToolLifeAdvisory>,
    /// Aggregated IPW engagement feed modulation telemetry when `engagement_feed_opt` ran.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub engagement_opt: Option<crate::setup_opt::EngagementModulationStats>,
    /// Concise human-readable summary note when `engagement_opt` is active.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub engagement_opt_summary: Option<String>,
}

/// Real 3-zone constant-torque / constant-power / field-weakening spindle output envelope.
#[derive(Debug, Clone, Copy)]
struct SpindleCurve {
    max_power_kw: f64,
    base_rpm: f64,
    max_torque_nm: f64,
    const_power_max_rpm: Option<f64>,
    supports_tsc: bool,
}

impl SpindleCurve {
    /// Returns `(avail_power_kw, avail_torque_nm)` at the programmed spindle `rpm` matching
    /// `MachineProfile::available_spindle_envelope(rpm)`.
    fn available_at_rpm(self, rpm: f64) -> (f64, f64) {
        let r = rpm.max(1.0);
        if r <= self.base_rpm {
            let avail_tq = self.max_torque_nm;
            let avail_kw = (avail_tq * r / 9549.3).min(self.max_power_kw);
            (avail_kw, avail_tq)
        } else if let Some(cp_rpm) = self
            .const_power_max_rpm
            .filter(|&cp| cp >= self.base_rpm && r > cp)
        {
            let avail_kw = self.max_power_kw * (cp_rpm / r);
            let avail_tq = 9549.3 * avail_kw / r;
            (avail_kw, avail_tq)
        } else {
            let avail_kw = self.max_power_kw;
            let avail_tq = 9549.3 * self.max_power_kw / r;
            (avail_kw, avail_tq)
        }
    }
}

// ============================================================================
// Material Families & Shop-Floor Operating Windows
// ============================================================================

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum MaterialFamily {
    Aluminum,
    Stainless,
    MildSteel,
    AlloySteel,
    Titanium,
    BrassCopper,
    CastIron,
    Polymer,
}

impl MaterialFamily {
    fn from_mechanics_name(name: &str) -> Self {
        match name {
            "Aluminum Alloy" => Self::Aluminum,
            "Stainless Steel" => Self::Stainless,
            "Alloy Steel" => Self::AlloySteel,
            "Titanium Alloy (Ti-6Al-4V)" => Self::Titanium,
            "Brass / Copper Alloy" => Self::BrassCopper,
            "Cast Iron" => Self::CastIron,
            "Engineering Polymer (Acetal/Delrin)" => Self::Polymer,
            _ => Self::MildSteel,
        }
    }

    fn mechanics_name(self) -> &'static str {
        match self {
            Self::Aluminum => "Aluminum Alloy",
            Self::Stainless => "Stainless Steel",
            Self::MildSteel => "Mild / Carbon Steel",
            Self::AlloySteel => "Alloy Steel",
            Self::Titanium => "Titanium Alloy (Ti-6Al-4V)",
            Self::BrassCopper => "Brass / Copper Alloy",
            Self::CastIron => "Cast Iron",
            Self::Polymer => "Engineering Polymer (Acetal/Delrin)",
        }
    }

    fn display_name(self) -> &'static str {
        match self {
            Self::Aluminum => "Aluminum Alloy",
            Self::Stainless => "Stainless Steel",
            Self::MildSteel => "Mild / Carbon Steel",
            Self::AlloySteel => "Alloy Steel",
            Self::Titanium => "Titanium",
            Self::BrassCopper => "Brass / Copper / Bronze",
            Self::CastIron => "Cast Iron",
            Self::Polymer => "Engineering Polymer",
        }
    }

    fn work_hardening(self) -> bool {
        matches!(self, Self::Stainless | Self::Titanium)
    }

    /// Dedicated indexable-carbide U-drill (`u_drill` / `indexable_drill`) cutting speed window `(opt_min, opt_max)` in m/min,
    /// gently derated when hole depth ratio `L/D > 3.5`.
    fn udrill_vc_window(self, ld_ratio: f64) -> (f64, f64) {
        let base = match self {
            Self::Aluminum => (180.0, 300.0),    // ~240 m/min nominal
            Self::MildSteel => (135.0, 205.0),   // ~170 m/min nominal (150–180)
            Self::AlloySteel => (125.0, 195.0),  // ~160 m/min nominal (150–180)
            Self::Stainless => (85.0, 135.0),    // ~110 m/min nominal (100–120)
            Self::CastIron => (140.0, 200.0),    // ~170 m/min nominal
            Self::Titanium => (35.0, 55.0),      // ~45 m/min nominal (40–50)
            Self::BrassCopper => (160.0, 280.0), // ~220 m/min nominal
            Self::Polymer => (150.0, 270.0),     // ~210 m/min nominal
        };
        let scale = if ld_ratio > 3.5 {
            (1.0 - 0.12 * ((ld_ratio - 3.5) / 1.5).clamp(0.0, 1.5)).clamp(0.78, 1.0)
        } else {
            1.0
        };
        ((base.0 * scale).round(), (base.1 * scale).round())
    }

    /// Dedicated indexable-carbide U-drill feed-per-rev window `(opt_min, opt_max)` in mm/rev (~0.06–0.14 mm/rev),
    /// scaled cleanly by diameter & material and gently derated at 4×D–5×D.
    fn udrill_fpr_window(self, tdia_mm: f64, ld_ratio: f64) -> (f64, f64) {
        let d_fac = (tdia_mm.max(10.0) / 20.0).powf(0.35).clamp(0.78, 1.30);
        let ld_fac = if ld_ratio > 3.5 {
            (1.0 - 0.15 * ((ld_ratio - 3.5) / 1.5).clamp(0.0, 1.5)).clamp(0.75, 1.0)
        } else {
            1.0
        };
        let (bmin, bmax) = match self {
            Self::Aluminum | Self::BrassCopper | Self::Polymer => (0.080, 0.145),
            Self::MildSteel | Self::CastIron => (0.070, 0.130),
            Self::AlloySteel => (0.060, 0.120),
            Self::Stainless => (0.055, 0.110),
            Self::Titanium => (0.050, 0.095),
        };
        let fmin = ((bmin * d_fac * ld_fac) * 1000.0).round() / 1000.0;
        let fmax = ((bmax * d_fac * ld_fac) * 1000.0).round() / 1000.0;
        (fmin.clamp(0.04, 0.16), fmax.clamp(0.07, 0.20))
    }

    /// Lathe coated-carbide (and HSS for center_drill/tap) cutting speed windows `(opt_min, opt_max)` in m/min.
    fn lathe_vc_window(self, op_kind: &str, is_hss: bool) -> (f64, f64) {
        let base = match (self, op_kind) {
            // Aluminum Alloy (6061/7075/2024)
            (Self::Aluminum, "turn_finish" | "bore_finish") => (240.0, 620.0),
            (Self::Aluminum, "bore_rough") => (180.0, 450.0),
            (Self::Aluminum, "face" | "back_face" | "turn_rough") => (200.0, 550.0),
            (Self::Aluminum, "groove") => (140.0, 320.0),
            (Self::Aluminum, "part_off") => (130.0, 280.0),
            (Self::Aluminum, "thread") => (70.0, 190.0),
            (Self::Aluminum, "center_drill") => (25.0, 55.0),
            (Self::Aluminum, "drill") => (55.0, 160.0),
            (Self::Aluminum, "ream") => (25.0, 65.0),
            (Self::Aluminum, "tap") => (10.0, 28.0),

            // Stainless Steel (304/316/17-4 — work-hardening sensitive)
            (Self::Stainless, "turn_finish" | "bore_finish") => (130.0, 210.0),
            (Self::Stainless, "bore_rough") => (90.0, 155.0),
            (Self::Stainless, "face" | "back_face" | "turn_rough") => (110.0, 185.0),
            (Self::Stainless, "groove") => (70.0, 115.0),
            (Self::Stainless, "part_off") => (65.0, 95.0),
            (Self::Stainless, "thread") => (40.0, 90.0),
            (Self::Stainless, "center_drill") => (10.0, 18.0),
            (Self::Stainless, "drill") => (25.0, 65.0),
            (Self::Stainless, "ream") => (8.0, 18.0),
            (Self::Stainless, "tap") => (4.0, 10.0),

            // Mild / Carbon Steel (EN8/1018/1045)
            (Self::MildSteel, "turn_finish" | "bore_finish") => (175.0, 300.0),
            (Self::MildSteel, "bore_rough") => (120.0, 215.0),
            (Self::MildSteel, "face" | "back_face" | "turn_rough") => (145.0, 260.0),
            (Self::MildSteel, "groove") => (90.0, 160.0),
            (Self::MildSteel, "part_off") => (85.0, 150.0),
            (Self::MildSteel, "thread") => (50.0, 120.0),
            (Self::MildSteel, "center_drill") => (16.0, 30.0),
            (Self::MildSteel, "drill") => (38.0, 95.0),
            (Self::MildSteel, "ream") => (12.0, 28.0),
            (Self::MildSteel, "tap") => (6.0, 15.0),

            // Alloy Steel (4140/4340)
            (Self::AlloySteel, "turn_finish" | "bore_finish") => (155.0, 265.0),
            (Self::AlloySteel, "bore_rough") => (105.0, 185.0),
            (Self::AlloySteel, "face" | "back_face" | "turn_rough") => (130.0, 225.0),
            (Self::AlloySteel, "groove") => (80.0, 145.0),
            (Self::AlloySteel, "part_off") => (75.0, 135.0),
            (Self::AlloySteel, "thread") => (45.0, 110.0),
            (Self::AlloySteel, "center_drill") => (14.0, 25.0),
            (Self::AlloySteel, "drill") => (30.0, 80.0),
            (Self::AlloySteel, "ream") => (10.0, 22.0),
            (Self::AlloySteel, "tap") => (5.0, 12.0),

            // Titanium (Ti-6Al-4V — heat & work-hardening sensitive)
            (Self::Titanium, "turn_finish" | "bore_finish") => (48.0, 88.0),
            (Self::Titanium, "bore_rough") => (35.0, 65.0),
            (Self::Titanium, "face" | "back_face" | "turn_rough") => (40.0, 75.0),
            (Self::Titanium, "groove") => (25.0, 50.0),
            (Self::Titanium, "part_off") => (25.0, 48.0),
            (Self::Titanium, "thread") => (18.0, 45.0),
            (Self::Titanium, "center_drill") => (6.0, 12.0),
            (Self::Titanium, "drill") => (12.0, 30.0),
            (Self::Titanium, "ream") => (5.0, 12.0),
            (Self::Titanium, "tap") => (3.0, 7.0),

            // Brass / Copper / Bronze
            (Self::BrassCopper, "turn_finish" | "bore_finish") => (200.0, 480.0),
            (Self::BrassCopper, "bore_rough") => (150.0, 350.0),
            (Self::BrassCopper, "face" | "back_face" | "turn_rough") => (170.0, 420.0),
            (Self::BrassCopper, "groove") => (115.0, 260.0),
            (Self::BrassCopper, "part_off") => (105.0, 240.0),
            (Self::BrassCopper, "thread") => (65.0, 170.0),
            (Self::BrassCopper, "center_drill") => (22.0, 45.0),
            (Self::BrassCopper, "drill") => (50.0, 135.0),
            (Self::BrassCopper, "ream") => (20.0, 52.0),
            (Self::BrassCopper, "tap") => (10.0, 25.0),

            // Cast Iron
            (Self::CastIron, "turn_finish" | "bore_finish") => (165.0, 280.0),
            (Self::CastIron, "bore_rough") => (115.0, 200.0),
            (Self::CastIron, "face" | "back_face" | "turn_rough") => (135.0, 240.0),
            (Self::CastIron, "groove") => (85.0, 150.0),
            (Self::CastIron, "part_off") => (80.0, 140.0),
            (Self::CastIron, "thread") => (45.0, 110.0),
            (Self::CastIron, "center_drill") => (15.0, 28.0),
            (Self::CastIron, "drill") => (35.0, 85.0),
            (Self::CastIron, "ream") => (12.0, 26.0),
            (Self::CastIron, "tap") => (6.0, 14.0),

            // Engineering Polymer (Delrin/Acetal/Nylon/PEEK)
            (Self::Polymer, "turn_finish" | "bore_finish") => (170.0, 460.0),
            (Self::Polymer, "bore_rough") => (120.0, 320.0),
            (Self::Polymer, "face" | "back_face" | "turn_rough") => (145.0, 390.0),
            (Self::Polymer, "groove") => (95.0, 240.0),
            (Self::Polymer, "part_off") => (85.0, 220.0),
            (Self::Polymer, "thread") => (55.0, 150.0),
            (Self::Polymer, "center_drill") => (20.0, 45.0),
            (Self::Polymer, "drill") => (42.0, 120.0),
            (Self::Polymer, "ream") => (18.0, 48.0),
            (Self::Polymer, "tap") => (8.0, 22.0),

            _ => (120.0, 220.0),
        };
        if is_hss && !matches!(op_kind, "center_drill" | "tap" | "ream") {
            (base.0 * 0.35, base.1 * 0.40)
        } else {
            base
        }
    }

    /// Lathe feed window `(opt_min, opt_max)` in mm/rev.
    fn lathe_feed_window(self, op_kind: &str, tool_dia_mm: f64) -> (f64, f64) {
        let d = tool_dia_mm.max(1.0);
        match op_kind {
            "center_drill" => match self {
                Self::Stainless | Self::Titanium => (
                    (0.0095 * d).clamp(0.015, 0.08),
                    (0.0175 * d).clamp(0.030, 0.14),
                ),
                Self::MildSteel | Self::AlloySteel | Self::CastIron => (
                    (0.011 * d).clamp(0.02, 0.10),
                    (0.022 * d).clamp(0.04, 0.18),
                ),
                _ => (
                    (0.014 * d).clamp(0.025, 0.12),
                    (0.028 * d).clamp(0.05, 0.22),
                ),
            },
            "drill" => match self {
                Self::Stainless | Self::Titanium => (
                    (0.008 * d).clamp(0.03, 0.18),
                    (0.018 * d).clamp(0.07, 0.32),
                ),
                Self::Aluminum | Self::BrassCopper | Self::Polymer => (
                    (0.012 * d).clamp(0.05, 0.25),
                    (0.030 * d).clamp(0.12, 0.48),
                ),
                _ => (
                    (0.010 * d).clamp(0.04, 0.22),
                    (0.024 * d).clamp(0.09, 0.38),
                ),
            },
            "ream" => (
                (0.015 * d).clamp(0.08, 0.25),
                (0.035 * d).clamp(0.18, 0.48),
            ),
            "turn_rough" => match self {
                Self::Aluminum | Self::BrassCopper | Self::Polymer => (0.18, 0.42),
                Self::Stainless => (0.15, 0.28),
                Self::Titanium => (0.12, 0.24),
                _ => (0.18, 0.35),
            },
            "face" | "back_face" => match self {
                Self::Aluminum | Self::BrassCopper | Self::Polymer => (0.14, 0.34),
                Self::Stainless => (0.12, 0.24),
                Self::Titanium => (0.10, 0.20),
                _ => (0.14, 0.28),
            },
            "turn_finish" => match self {
                Self::Aluminum | Self::BrassCopper | Self::Polymer => (0.08, 0.20),
                Self::Stainless | Self::Titanium => (0.06, 0.14),
                _ => (0.07, 0.16),
            },
            "bore_rough" => match self {
                Self::Aluminum | Self::BrassCopper | Self::Polymer => (0.14, 0.30),
                Self::Stainless | Self::Titanium => (0.10, 0.20),
                _ => (0.12, 0.24),
            },
            "bore_finish" => match self {
                Self::Aluminum | Self::BrassCopper | Self::Polymer => (0.06, 0.16),
                Self::Stainless | Self::Titanium => (0.05, 0.12),
                _ => (0.06, 0.14),
            },
            "groove" => match self {
                Self::Aluminum | Self::BrassCopper | Self::Polymer => (0.06, 0.16),
                Self::Stainless | Self::Titanium => (0.04, 0.10),
                _ => (0.05, 0.12),
            },
            "part_off" => match self {
                Self::Aluminum | Self::BrassCopper | Self::Polymer => (0.06, 0.16),
                Self::Stainless | Self::Titanium => (0.04, 0.10),
                _ => (0.05, 0.12),
            },
            _ => (0.08, 0.22),
        }
    }

    /// Lathe DOC window `(opt_min, opt_max)` in mm.
    fn lathe_doc_window(self, op_kind: &str, nose_rad_mm: f64) -> (f64, f64) {
        let nr = nose_rad_mm.max(0.2);
        match op_kind {
            "turn_rough" => {
                let min_doc = if self.work_hardening() {
                    (nr * 1.15).max(0.85)
                } else {
                    (nr * 0.9).max(0.75)
                };
                let max_doc: f64 = match self {
                    Self::Aluminum | Self::BrassCopper | Self::Polymer => 4.0,
                    Self::Stainless => 2.5,
                    Self::Titanium => 2.0,
                    Self::AlloySteel => 2.8,
                    _ => 3.2,
                };
                (min_doc, max_doc.max(min_doc + 0.6))
            }
            "face" | "back_face" => {
                let min_doc = if self.work_hardening() {
                    (nr * 0.95).max(0.6)
                } else {
                    0.5
                };
                let max_doc: f64 = match self {
                    Self::Aluminum | Self::BrassCopper | Self::Polymer => 3.0,
                    Self::Stainless | Self::Titanium => 2.0,
                    _ => 2.5,
                };
                (min_doc, max_doc.max(min_doc + 0.5))
            }
            "bore_rough" => {
                let min_doc = if self.work_hardening() {
                    (nr * 1.0).max(0.6)
                } else {
                    0.5
                };
                let max_doc: f64 = match self {
                    Self::Aluminum | Self::BrassCopper | Self::Polymer => 2.5,
                    Self::Stainless | Self::Titanium => 1.5,
                    _ => 2.0,
                };
                (min_doc, max_doc.max(min_doc + 0.4))
            }
            "groove" => (0.8, 3.0),
            "drill" => (2.0, 12.0),
            _ => (0.5, 2.5),
        }
    }

    /// Milling surface speed windows `(opt_min, opt_max)` in m/min, accounting for
    /// tool substrate (`hss`, `hss_co`, `carbide`, `coated_carbide`, `indexable_carbide`)
    /// and coolant delivery (`external` vs `tsc`).
    fn mill_vc_window(self, op_kind: &str, substrate: &str, is_tsc: bool) -> (f64, f64) {
        if op_kind == "thread_mill" {
            let base = crate::thread_mill::thread_mill_vc_window(self.mechanics_name(), is_tsc);
            return match substrate {
                "hss" => (base.0 * 0.28, base.1 * 0.34),
                "hss_oxide" => (base.0 * 0.31, base.1 * 0.38),
                "hss_co" => (base.0 * 0.35, base.1 * 0.42),
                "superhard" => (base.0 * 1.4, base.1 * 1.8),
                _ => base,
            };
        }
        let base = match (self, op_kind) {
            // Aluminum Alloy
            (Self::Aluminum, "face_mill") => (220.0, 750.0),
            (Self::Aluminum, "spot_drill" | "drill" | "cross_drill" | "axial_drill" | "countersink") => (55.0, 180.0),
            (Self::Aluminum, "ream" | "bore") => (25.0, 70.0),
            (Self::Aluminum, "tap") => (10.0, 30.0),
            (Self::Aluminum, "chamfer" | "edge_break" | "engrave") => (110.0, 420.0),
            (Self::Aluminum, "t_slot") => (50.0, 180.0),
            (Self::Aluminum, _) => (140.0, 480.0),

            // Stainless Steel (realistic external-flood vs TSC windows)
            (Self::Stainless, "face_mill") => if is_tsc { (85.0, 145.0) } else { (75.0, 115.0) },
            (Self::Stainless, "spot_drill" | "drill" | "cross_drill" | "axial_drill" | "countersink") => {
                // Plain uncoated M2 HSS (`hss`), steam-oxide HSS (`hss_oxide`), and HSS-Co (`hss_co`)
                // have dedicated shop-floor verified external-flood vs TSC limits in austenitic stainless steel (Issues #42, #43).
                if substrate == "hss" {
                    return if is_tsc { (6.5, 10.0) } else { (5.5, 9.0) };
                }
                if substrate == "hss_oxide" {
                    return if is_tsc { (7.0, 11.0) } else { (5.5, 9.5) };
                }
                if substrate == "hss_co" {
                    return if is_tsc { (10.0, 15.0) } else { (8.0, 13.0) };
                }
                if is_tsc { (32.0, 60.0) } else { (25.0, 45.0) }
            }
            (Self::Stainless, "ream" | "bore") => (8.0, 20.0),
            (Self::Stainless, "tap") => (4.0, 10.0),
            (Self::Stainless, "chamfer" | "edge_break" | "engrave") => if is_tsc { (55.0, 120.0) } else { (45.0, 95.0) },
            (Self::Stainless, "t_slot") => if is_tsc { (30.0, 70.0) } else { (24.0, 55.0) },
            (Self::Stainless, _) => if is_tsc { (60.0, 115.0) } else { (50.0, 88.0) },

            // Mild / Carbon Steel
            (Self::MildSteel, "face_mill") => (125.0, 250.0),
            (Self::MildSteel, "spot_drill" | "drill" | "cross_drill" | "axial_drill" | "countersink") => (38.0, 95.0),
            (Self::MildSteel, "ream" | "bore") => (12.0, 28.0),
            (Self::MildSteel, "tap") => (6.0, 15.0),
            (Self::MildSteel, "chamfer" | "edge_break" | "engrave") => (85.0, 190.0),
            (Self::MildSteel, "t_slot") => (40.0, 110.0),
            (Self::MildSteel, _) => (90.0, 190.0),

            // Alloy Steel
            (Self::AlloySteel, "face_mill") => (100.0, 210.0),
            (Self::AlloySteel, "spot_drill" | "drill" | "cross_drill" | "axial_drill" | "countersink") => (30.0, 80.0),
            (Self::AlloySteel, "ream" | "bore") => (10.0, 24.0),
            (Self::AlloySteel, "tap") => (5.0, 12.0),
            (Self::AlloySteel, "chamfer" | "edge_break" | "engrave") => (70.0, 160.0),
            (Self::AlloySteel, "t_slot") => (35.0, 90.0),
            (Self::AlloySteel, _) => (75.0, 155.0),

            // Titanium
            (Self::Titanium, "face_mill") => (38.0, 85.0),
            (Self::Titanium, "spot_drill" | "drill" | "cross_drill" | "axial_drill" | "countersink") => (12.0, 30.0),
            (Self::Titanium, "ream" | "bore") => (5.0, 12.0),
            (Self::Titanium, "tap") => (3.0, 7.0),
            (Self::Titanium, "chamfer" | "edge_break" | "engrave") => (28.0, 68.0),
            (Self::Titanium, "t_slot") => (16.0, 42.0),
            (Self::Titanium, _) => (30.0, 65.0),

            // Brass / Copper / Bronze
            (Self::BrassCopper, "face_mill") => (190.0, 560.0),
            (Self::BrassCopper, "spot_drill" | "drill" | "cross_drill" | "axial_drill" | "countersink") => (50.0, 145.0),
            (Self::BrassCopper, "ream" | "bore") => (20.0, 55.0),
            (Self::BrassCopper, "tap") => (10.0, 25.0),
            (Self::BrassCopper, "chamfer" | "edge_break" | "engrave") => (110.0, 360.0),
            (Self::BrassCopper, "t_slot") => (50.0, 160.0),
            (Self::BrassCopper, _) => (130.0, 380.0),

            // Cast Iron
            (Self::CastIron, "face_mill") => (110.0, 230.0),
            (Self::CastIron, "spot_drill" | "drill" | "cross_drill" | "axial_drill" | "countersink") => (35.0, 85.0),
            (Self::CastIron, "ream" | "bore") => (12.0, 26.0),
            (Self::CastIron, "tap") => (6.0, 14.0),
            (Self::CastIron, "chamfer" | "edge_break" | "engrave") => (80.0, 180.0),
            (Self::CastIron, "t_slot") => (40.0, 100.0),
            (Self::CastIron, _) => (85.0, 175.0),

            // Engineering Polymer
            (Self::Polymer, "face_mill") => (150.0, 520.0),
            (Self::Polymer, "spot_drill" | "drill" | "cross_drill" | "axial_drill" | "countersink") => (40.0, 130.0),
            (Self::Polymer, "ream" | "bore") => (18.0, 50.0),
            (Self::Polymer, "tap") => (8.0, 22.0),
            (Self::Polymer, "chamfer" | "edge_break" | "engrave") => (95.0, 360.0),
            (Self::Polymer, "t_slot") => (45.0, 160.0),
            (Self::Polymer, _) => (115.0, 380.0),
        };
        if matches!(op_kind, "tap" | "ream") {
            return base;
        }
        match substrate {
            "hss" => (base.0 * 0.28, base.1 * 0.34),
            "hss_oxide" => (base.0 * 0.31, base.1 * 0.38),
            "hss_co" => (base.0 * 0.35, base.1 * 0.42),
            "superhard" => (base.0 * 1.4, base.1 * 1.8),
            _ => base,
        }
    }

    fn mill_hole_fpr_window(
        self,
        op_kind: &str,
        tdia_mm: f64,
        substrate: &str,
        is_gummy_mild: bool,
    ) -> (f64, f64) {
        let d = tdia_mm.max(1.0);
        if matches!(self, Self::Stainless)
            && matches!(op_kind, "drill" | "cross_drill" | "axial_drill")
            && matches!(substrate, "hss" | "hss_oxide")
        {
            let (opt_min, opt_max, _, _, _) = plain_hss_stainless_drill_fpr_limits(d);
            return (opt_min, opt_max);
        }
        if matches!(self, Self::MildSteel)
            && is_gummy_mild
            && matches!(op_kind, "drill" | "cross_drill" | "axial_drill")
            && matches!(substrate, "hss" | "hss_oxide" | "hss_co")
        {
            // Ductile low-carbon steel (E250 / IS2062 / 1018 / A36) with HSS twist drills:
            // thin feed forms long bird's-nest ribbons; firmer mm/rev curls & snaps chips cleanly
            // (~0.12-0.19 mm/rev for Ø8mm, midpoint ~0.155 mm/rev).
            return (
                (0.015 * d).clamp(0.06, 0.22),
                (0.024 * d).clamp(0.11, 0.36),
            );
        }
        if op_kind == "spot_drill"
            && matches!(self, Self::Stainless | Self::Titanium)
            && !matches!(substrate, "hss" | "hss_oxide" | "hss_co")
        {
            let (lo, hi) = self.lathe_feed_window("drill", d);
            return (round3(lo * 0.55), round3(hi * 0.55));
        }
        self.lathe_feed_window(if op_kind == "ream" { "ream" } else { "drill" }, d)
    }

    fn mill_peck_window(
        self,
        tdia_mm: f64,
        substrate: &str,
        is_tsc: bool,
        is_gummy_mild: bool,
    ) -> (f64, f64) {
        let d = tdia_mm.max(1.0);
        if matches!(self, Self::Stainless | Self::Titanium) {
            if matches!(substrate, "hss" | "hss_oxide") && !is_tsc {
                // Plain / steam-oxide M2 HSS in external-flood Stainless/Titanium (Issue #43):
                // Strict <= 0.25×D with diameter caps (<= 1.5mm for Ø<=7mm, <= 1.8mm for Ø8–10mm).
                // Lower bound 0.12×D avoids false "Too Slow" warnings on safe Q1.2 @ Ø9.0 (0.133×D).
                let p_min = (d * 0.12).max(0.5);
                let mut p_max = (d * 0.25).max(0.8);
                if d <= 7.0 {
                    p_max = p_max.min(1.5);
                } else if d <= 10.0 {
                    p_max = p_max.min(1.8);
                }
                (p_min.min(p_max), p_max.max(p_min + 0.1))
            } else if matches!(substrate, "hss" | "hss_oxide" | "hss_co") {
                ((d * 0.20).max(0.5), (d * 0.60).max(1.5))
            } else if is_tsc {
                ((d * 0.50).max(1.5), (d * 2.0).max(4.0))
            } else {
                ((d * 0.30).max(0.8), (d * 1.0).max(2.0))
            }
        } else if matches!(self, Self::MildSteel)
            && is_gummy_mild
            && matches!(substrate, "hss" | "hss_oxide" | "hss_co")
            && !is_tsc
        {
            // Ductile low-carbon steel (E250 / IS2062 / 1018 / A36) with external-flood HSS:
            // short chip-break pecks (0.20-0.45xD) prevent long stringy ribbons wrapping around flutes.
            ((d * 0.20).max(0.8), (d * 0.45).max(1.5))
        } else {
            ((d * 0.4).max(1.0), (d * 2.5).max(4.0))
        }
    }

    /// Milling chip-load window `(fz_min, fz_max)` in mm/tooth for rotating cutters.
    /// Delegates to the single shared source of truth in `turning_geom::milling_chip_load_bounds`.
    fn mill_fz_window(self, op_kind: &str, tool_type: &str, tdia_mm: f64) -> (f64, f64) {
        let b = turning_geom::milling_chip_load_bounds(self.mechanics_name(), op_kind, tool_type, tdia_mm);
        (b.opt_min, b.opt_max)
    }

    /// Milling axial stepdown `ap` window `(opt_min, opt_max)` in mm.
    fn mill_ap_window(self, op_kind: &str, tdia_mm: f64) -> (f64, f64) {
        let d = tdia_mm.max(1.0);
        match op_kind {
            "face_mill" => match self {
                Self::Aluminum | Self::BrassCopper | Self::Polymer => (0.5, 4.0),
                Self::Stainless | Self::Titanium => (0.4, 2.0),
                _ => (0.5, 3.0),
            },
            "slot" | "keyway" => {
                let (kmin, kmax) = match self {
                    Self::Aluminum | Self::BrassCopper | Self::Polymer => (0.15, 0.85),
                    Self::Stainless | Self::Titanium => (0.12, 0.45),
                    _ => (0.15, 0.65),
                };
                ((kmin * d).max(0.4), (kmax * d).max(1.2))
            }
            "profile_outside" | "profile_inside" | "surface_finish" | "mill_flat" | "polygon" => {
                let (kmin, kmax) = match self {
                    Self::Aluminum | Self::BrassCopper | Self::Polymer => (0.20, 2.2),
                    Self::Stainless | Self::Titanium => (0.15, 1.25),
                    _ => (0.20, 1.6),
                };
                ((kmin * d).max(0.5), (kmax * d).max(2.0))
            }
            _ => {
                // pocket, rest_pocket, level_rough
                let (kmin, kmax) = match self {
                    Self::Aluminum | Self::BrassCopper | Self::Polymer => (0.15, 1.0),
                    Self::Stainless | Self::Titanium => (0.12, 0.55),
                    _ => (0.15, 0.75),
                };
                ((kmin * d).max(0.5), (kmax * d).max(1.5))
            }
        }
    }
}

// ============================================================================
// Main Public Entry Point
// ============================================================================

/// Evaluate process health, physics loads, operating windows, and presets across a compiled program.
pub fn evaluate_process_health(
    prog: &ExpandedProgram,
    machine: Option<&MachineProfile>,
    plan: Option<&MotionPlan>,
) -> ProcessHealthReport {
    let mech = turning_geom::material_mechanics(&prog.material);
    let fam = MaterialFamily::from_mechanics_name(mech.name);
    let is_lathe_flavor = prog.flavor == "lathe";
    let default_kw = if is_lathe_flavor { 11.0 } else { 15.0 };
    let dsl_power_kw = q_val(prog.machine.get("spindle_power_kw"), &[Dimension::Count]);
    let machine_power_kw = dsl_power_kw
        .unwrap_or_else(|| machine.map(|m| m.rated_spindle_power_kw()).unwrap_or(default_kw));
    let dsl_base_rpm = q_val(
        prog.machine.get("base_rpm"),
        &[Dimension::SpindleSpeed, Dimension::Count],
    );
    let machine_base_rpm = dsl_base_rpm.unwrap_or_else(|| {
        machine
            .map(|m| m.spindle_base_rpm())
            .unwrap_or(if is_lathe_flavor { 500.0 } else { 1800.0 })
    });
    let dsl_max_torque_nm = q_val(prog.machine.get("max_torque_nm"), &[Dimension::Count]);
    let machine_max_torque_nm = dsl_max_torque_nm.unwrap_or_else(|| {
        if dsl_power_kw.is_some() || dsl_base_rpm.is_some() {
            9549.3 * machine_power_kw / machine_base_rpm.max(100.0)
        } else {
            machine
                .map(|m| m.rated_max_torque_nm())
                .unwrap_or_else(|| 9549.3 * machine_power_kw / machine_base_rpm.max(100.0))
        }
    });
    let machine_const_power_max_rpm = if dsl_power_kw.is_some() || dsl_base_rpm.is_some() {
        None
    } else {
        machine.and_then(|m| m.spindle_const_power_max_rpm())
    };
    let machine_supports_tsc = machine.map_or(true, |m| m.options.tsc_on_mcode.is_some());
    let spindle_curve = SpindleCurve {
        max_power_kw: machine_power_kw.max(0.5),
        base_rpm: machine_base_rpm.max(100.0),
        max_torque_nm: machine_max_torque_nm.max(1.0),
        const_power_max_rpm: machine_const_power_max_rpm,
        supports_tsc: machine_supports_tsc,
    };
    let machine_name = machine
        .map(|m| m.name.clone())
        .unwrap_or_else(|| match prog.flavor.as_str() {
            "lathe" => "Default CNC Lathe".into(),
            "mill_5axis" => "Default 5-Axis Mill".into(),
            "mill_turn" => "Default Mill-Turn Center".into(),
            _ => "Default 3-Axis VMC".into(),
        });

    let machine_max_rpm: f64 = machine
        .map(|m| m.kinematics.max_spindle_rpm as f64)
        .filter(|&r| r > 100.0)
        .unwrap_or(if is_lathe_flavor { 4000.0 } else { 12000.0 });

    let (op_times_by_line, op_times_by_step) = match plan {
        Some(p) => estimate_op_cycle_times(p, 15000.0, 6.0),
        None => (HashMap::new(), HashMap::new()),
    };

    let mut ops: Vec<ProcessHealthOp> = Vec::new();
    let mut seen_keys: HashMap<(usize, usize, String, usize, String, String), usize> = HashMap::new();

    for setup in &prog.setups {
        let mut lathe_ctx = LatheSetupContext::from_setup(prog, setup);
        let setup_max_rpm = q_val(setup.safety.get("max_spindle"), &[Dimension::SpindleSpeed])
            .unwrap_or(machine_max_rpm)
            .min(machine_max_rpm);
        let stage_names: Vec<String> = crate::workholding_stages::extract_stage_config(&setup.workholding)
            .filter(|cfg| cfg.stages.len() >= 2)
            .map(|cfg| cfg.stages.into_iter().map(|s| s.name).collect())
            .unwrap_or_default();

        for step in &setup.steps {
            let mut step_op_idx: usize = 0;
            for op in &step.ops {
                // Track live tailstock state across ops in lathe / mill-turn setups
                if op.kind == "tailstock" {
                    if let Some(act) = op.fields.get("action").and_then(EvalVal::as_str) {
                        match act {
                            "engage" | "advance" | "in" => lathe_ctx.tailstock_active = true,
                            "retract" | "out" => lathe_ctx.tailstock_active = false,
                            _ => {}
                        }
                    }
                    continue;
                }
                if matches!(
                    op.kind.as_str(),
                    "dwell" | "optional_stop" | "clamp_swap" | "datum_pickup" | "reclamp" | "locate_datum"
                        | "bar_stop" | "check_tool"
                        | "raw_toolpath" | "sampled_5axis" | "sub_spindle_transfer" | "bar_pull"
                ) {
                    continue;
                }

                let tool_name = op
                    .fields
                    .get("tool")
                    .and_then(EvalVal::as_str)
                    .unwrap_or("")
                    .to_string();
                let mc_contour_key = op
                    .fields
                    .get("_mc_contour")
                    .and_then(EvalVal::as_str)
                    .unwrap_or("")
                    .to_string();
                let dedup_key = (
                    setup.index,
                    step.index,
                    op.kind.clone(),
                    op.span.line,
                    tool_name.clone(),
                    mc_contour_key,
                );
                if seen_keys.contains_key(&dedup_key) {
                    // Already evaluated this source operation (e.g., expanded via mirror/bolt_circle/repeat)
                    continue;
                }

                // Track roughing allowance so following turn_finish / bore_finish knows its DOC
                if op.kind == "turn_rough" {
                    if let Some(ld) = q_val(op.fields.get("leave_dia"), &[Dimension::Length, Dimension::Diameter]) {
                        lathe_ctx.last_od_leave_rad = Some((ld * 0.5).max(0.05));
                    }
                } else if op.kind == "bore_rough" {
                    if let Some(ld) = q_val(op.fields.get("leave_dia"), &[Dimension::Length, Dimension::Diameter]) {
                        lathe_ctx.last_id_leave_rad = Some((ld * 0.5).max(0.05));
                    }
                }

                let tool = prog.tools.get(&tool_name);
                let is_milling_op = classify_is_milling_op(&prog.flavor, &op.kind, tool);

                let plan_cycle_s = op_times_by_line
                    .get(&(setup.index, step.index, op.kind.clone(), op.span.line))
                    .copied()
                    .or_else(|| {
                        op_times_by_step
                            .get(&(setup.index, step.index, op.kind.clone()))
                            .copied()
                    });

                let evaluated = if is_milling_op {
                    evaluate_milling_op(
                        prog,
                        setup,
                        step.index,
                        &step.title,
                        op,
                        &tool_name,
                        tool,
                        fam,
                        &mech,
                        spindle_curve,
                        setup_max_rpm,
                        plan_cycle_s,
                    )
                } else {
                    evaluate_lathe_op(
                        prog,
                        setup,
                        &lathe_ctx,
                        step.index,
                        &step.title,
                        op,
                        &tool_name,
                        tool,
                        fam,
                        &mech,
                        spindle_curve,
                        setup_max_rpm,
                        plan_cycle_s,
                    )
                };

                if let Some(mut health_op) = evaluated {
                    step_op_idx += 1;
                    health_op.op_index = step_op_idx;
                    health_op.stage_name = resolve_op_stage_name(&stage_names, &step.title, op);
                    let idx = ops.len();
                    seen_keys.insert(dedup_key, idx);
                    ops.push(health_op);
                }

                // Track turned OD profiles after evaluating so earlier ops (e.g. initial facing)
                // evaluate stiffness against the actual unmachined bar stock diameter.
                if matches!(op.kind.as_str(), "turn_rough" | "turn_finish") {
                    if let Some(pname) = op.fields.get("profile").and_then(EvalVal::as_str) {
                        if !lathe_ctx.turned_od_profiles.iter().any(|p| p == pname) {
                            lathe_ctx.turned_od_profiles.push(pname.to_string());
                        }
                    }
                }
            }
        }
    }

    let optimal_count = ops.iter().filter(|o| o.overall_status == "optimal").count();
    let caution_count = ops.iter().filter(|o| o.overall_status == "caution").count();
    let risk_count = ops.iter().filter(|o| o.overall_status == "risk").count();

    let overall_status = if risk_count > 0 {
        "risk"
    } else if caution_count > 0 {
        "caution"
    } else {
        "optimal"
    }
    .to_string();

    let peak_load_pct = ops
        .iter()
        .map(|o| o.spindle_load_pct)
        .fold(0.0_f64, f64::max);
    let peak_deflection_um = ops
        .iter()
        .map(|o| o.deflection_um)
        .fold(0.0_f64, f64::max);

    let total_cycle_s = plan
        .map(|p| p.estimate_cycle_seconds(15000.0, 6.0))
        .unwrap_or_else(|| ops.iter().map(|o| o.est_cycle_s).sum());

    let tool_life_advisories = compute_tool_life_advisories(prog, fam, plan, &ops);

    let mut engagement_agg = crate::setup_opt::EngagementModulationStats::default();
    if let Some(p) = plan {
        for s in &p.setups {
            if let Some(ref eo) = s.engagement_opt {
                engagement_agg.accumulate(eo);
            }
        }
    }
    let engagement_opt = (engagement_agg.cutting_moves_evaluated > 0).then_some(engagement_agg);
    let engagement_opt_summary = engagement_opt.as_ref().map(|eo| {
        format!(
            "Engagement feed modulation: {} moves evaluated ({} decelerated, {} RCT-boosted, scale {:.2}x-{:.2}x, peak ae {:.2}mm)",
            eo.cutting_moves_evaluated,
            eo.moves_decelerated,
            eo.moves_boosted_rct,
            eo.min_feed_scale,
            eo.max_feed_scale,
            eo.peak_engagement_mm
        )
    });

    ProcessHealthReport {
        flavor: prog.flavor.clone(),
        material_input: prog.material.clone(),
        material_family: fam.display_name().to_string(),
        machine_name,
        machine_power_kw: round1(machine_power_kw),
        machine_base_rpm: Some(machine_base_rpm.round()),
        machine_max_torque_nm: Some(round1(machine_max_torque_nm)),
        overall_status,
        optimal_count,
        caution_count,
        risk_count,
        total_cycle_s: round1(total_cycle_s),
        peak_load_pct: round1(peak_load_pct),
        peak_deflection_um: round1(peak_deflection_um),
        ops,
        tool_life_advisories,
        engagement_opt,
        engagement_opt_summary,
    }
}

// ============================================================================
// Lathe Operation Evaluator
// ============================================================================

struct LatheSetupContext {
    is_hex_bar: bool,
    stock_dia: f64,
    stock_stiffness_dia: f64,
    jaw_face_z: f64,
    tailstock_active: bool,
    steady_rest: bool,
    last_od_leave_rad: Option<f64>,
    last_id_leave_rad: Option<f64>,
    turned_od_profiles: Vec<String>,
}

impl LatheSetupContext {
    fn from_setup(prog: &ExpandedProgram, setup: &ExpandedSetup) -> Self {
        let stock_spec = turning_geom::resolve_turning_stock(&prog.stock, 40.0);
        let stock_dia = stock_spec.envelope_dia_mm.max(5.0);
        let stock_stiffness_dia = stock_spec.stiffness_eq_dia_mm.max(5.0);
        let jaw_face_z = q_val(setup.workholding.get("jaw_face_z"), &[Dimension::Length])
            .unwrap_or_else(|| {
                -q_val(prog.stock.get("stick_out"), &[Dimension::Length])
                    .or_else(|| q_val(prog.stock.get("length"), &[Dimension::Length]))
                    .unwrap_or(80.0)
            });
        let tailstock_active = setup
            .workholding
            .get("tailstock_active")
            .and_then(EvalVal::as_bool)
            .unwrap_or(false);
        let steady_rest = setup
            .workholding
            .get("steady_rest")
            .and_then(EvalVal::as_bool)
            .unwrap_or(false);
        Self {
            is_hex_bar: stock_spec.is_hex_bar,
            stock_dia,
            stock_stiffness_dia,
            jaw_face_z,
            tailstock_active,
            steady_rest,
            last_od_leave_rad: None,
            last_id_leave_rad: None,
            turned_od_profiles: Vec::new(),
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn evaluate_lathe_op(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    ctx: &LatheSetupContext,
    step_index: usize,
    step_title: &str,
    op: &ExpandedOp,
    tool_name: &str,
    tool: Option<&HashMap<String, EvalVal>>,
    fam: MaterialFamily,
    mech: &turning_geom::MaterialMechanics,
    spindle_curve: SpindleCurve,
    max_rpm: f64,
    plan_cycle_s: Option<f64>,
) -> Option<ProcessHealthOp> {
    let machine_power_kw = spindle_curve.max_power_kw;
    let kind = op.kind.as_str();
    let speed_qty = op.fields.get("speed").and_then(EvalVal::as_qty)?;
    let is_hss = tool.is_some_and(tool_is_hss);
    let is_udrill = tool.is_some_and(tool_is_udrill);
    let nose_rad = tool
        .and_then(|t| q_val(t.get("nose_rad"), &[Dimension::Length]))
        .unwrap_or_else(|| {
            if is_udrill || matches!(kind, "turn_finish" | "bore_finish") {
                0.4
            } else {
                0.8
            }
        });
    let tool_dia = tool
        .and_then(|t| q_val(t.get("dia"), &[Dimension::Diameter, Dimension::Length]))
        .unwrap_or(10.0);
    let udrill_ld = if is_udrill {
        let dep = if kind == "drill" {
            q_val(op.fields.get("depth"), &[Dimension::Length]).unwrap_or(tool_dia * 2.0)
        } else {
            op.fields
                .get("profile")
                .and_then(EvalVal::as_str)
                .and_then(|pn| prog.profiles.get(pn))
                .and_then(|p| p.segments.iter().map(|s| s.z_mm.abs()).reduce(f64::max))
                .unwrap_or(tool_dia * 2.0)
        };
        dep / tool_dia.max(1.0)
    } else {
        2.0
    };
    let blade_width = tool
        .and_then(|t| q_val(t.get("width"), &[Dimension::Length]))
        .unwrap_or(3.0);

    // Determine effective cutting diameter for Vc <-> RPM conversion
    let ref_dia = match kind {
        "center_drill" => (tool_dia * 1.9).max(2.0),
        "drill" | "ream" => tool_dia.max(1.0),
        "tap" => parse_thread_spec(
            op.fields
                .get("spec")
                .or_else(|| tool.and_then(|t| t.get("spec")))
                .and_then(EvalVal::as_str),
        )
        .map(|(d, _)| d)
        .unwrap_or(tool_dia.max(6.0)),
        "thread" => parse_thread_spec(op.fields.get("spec").and_then(EvalVal::as_str))
            .map(|(d, _)| d)
            .unwrap_or(ctx.stock_dia),
        "part_off" => {
            let at_z = q_val(op.fields.get("at_z"), &[Dimension::Length]).unwrap_or(ctx.jaw_face_z + 10.0);
            infer_live_od_at_z(prog, ctx, at_z)
        }
        "groove" => {
            let z_s = q_val(op.fields.get("z_start"), &[Dimension::Length]).unwrap_or(-20.0);
            infer_live_od_at_z(prog, ctx, z_s)
        }
        "face" | "back_face" => infer_live_od_at_z(prog, ctx, 0.0),
        "bore_rough" | "bore_finish" => infer_profile_avg_dia(prog, op).unwrap_or((ctx.stock_dia * 0.5).max(12.0)),
        _ => infer_profile_avg_dia(prog, op).unwrap_or(ctx.stock_dia),
    };

    // Resolve programmed speed, actual Vc & RPM
    let (speed_prog_val, speed_prog_unit, actual_vc, actual_rpm) = match speed_qty.dimension {
        Dimension::SurfaceSpeed => {
            let vc = speed_qty.value.max(0.1);
            let rpm = ((1000.0 * vc) / (PI * ref_dia.max(1.0))).min(max_rpm);
            (vc, "m/min".to_string(), vc, rpm)
        }
        Dimension::SpindleSpeed => {
            let rpm = speed_qty.value.max(1.0);
            let vc = (PI * ref_dia.max(1.0) * rpm) / 1000.0;
            (rpm, "rpm".to_string(), vc, rpm)
        }
        _ => return None,
    };

    // Speed window in m/min, then converted to prog_unit so gauge & slider share exact units
    let (vc_opt_min, vc_opt_max) = if is_udrill && matches!(kind, "drill" | "bore_rough" | "bore_finish") {
        fam.udrill_vc_window(udrill_ld)
    } else {
        fam.lathe_vc_window(kind, is_hss)
    };
    let (spd_opt_min, spd_opt_max) = if speed_prog_unit == "rpm" {
        let mut rmin = (1000.0 * vc_opt_min) / (PI * ref_dia.max(1.0));
        let mut rmax = (1000.0 * vc_opt_max) / (PI * ref_dia.max(1.0));
        rmax = rmax.min(max_rpm);
        if rmin > rmax * 0.85 {
            // Never above rmax: a low `max_spindle` (e.g. 250 rpm) would otherwise invert the
            // window and make the preset builder's `clamp(min, max)` panic.
            rmin = (rmax * 0.55).max(80.0).min(rmax);
        }
        (round_rpm(rmin), round_rpm(rmax))
    } else {
        (vc_opt_min, vc_opt_max)
    };

    let (mut speed_status, mut speed_note) = evaluate_band(
        speed_prog_val,
        spd_opt_min,
        spd_opt_max,
        "Cutting speed",
        fam.display_name(),
    );

    // Special shop-floor diagnostics for speed
    if kind == "part_off" && actual_vc < 45.0 && fam.work_hardening() && !is_hss {
        speed_status = "low".to_string();
        speed_note = Some(format!(
            "Part-off speed ({actual_vc:.0} m/min) is below 45 m/min — carbide built-up edge & blade chatter risk in {}",
            fam.display_name()
        ));
    } else if kind == "part_off" && speed_status == "low" {
        speed_note = Some(format!(
            "Part-off speed ({actual_vc:.0} m/min) is below optimal ({vc_opt_min:.0}–{vc_opt_max:.0} m/min) — built-up edge risk"
        ));
    } else if kind == "center_drill" && matches!(speed_status.as_str(), "high" | "risk") {
        speed_note = Some(format!(
            "Center-drill speed ({actual_vc:.1} m/min at Ø{ref_dia:.1}mm countersink) exceeds {} window ({vc_opt_min:.0}–{vc_opt_max:.0} m/min) — edge burnout risk",
            fam.display_name()
        ));
    }

    let speed_secondary = if speed_prog_unit == "rpm" {
        Some(format!(
            "{actual_vc:.1} m/min (opt {vc_opt_min:.0}–{vc_opt_max:.0} m/min)"
        ))
    } else {
        Some(format!("≈ {:.0} rpm @ Ø{ref_dia:.1}mm", actual_rpm))
    };

    let (spd_smin, spd_smax) = gauge_scale(speed_prog_val, spd_opt_min, spd_opt_max, 0.0);
    let speed_gauge = ParamGauge {
        label: "Cutting Speed".into(),
        unit: speed_prog_unit.clone(),
        prog_value: round2(speed_prog_val),
        prog_unit: speed_prog_unit.clone(),
        actual_vc_m_min: Some(round1(actual_vc)),
        actual_rpm: Some(actual_rpm.round()),
        actual_fz_mm_tooth: None,
        secondary_text: speed_secondary,
        opt_min: round2(spd_opt_min),
        opt_max: round2(spd_opt_max),
        scale_min: round2(spd_smin),
        scale_max: round2(spd_smax),
        status: speed_status,
        note: speed_note,
    };

    // Resolve Feed
    let is_pitch_locked = matches!(kind, "thread" | "tap");
    let feed_qty = op.fields.get("feed").and_then(EvalVal::as_qty);
    let (feed_prog_val, feed_prog_unit, fpr, feed_opt_min, feed_opt_max, feed_status, feed_note, feed_secondary) =
        if is_pitch_locked {
            let spec = op
                .fields
                .get("spec")
                .and_then(EvalVal::as_str)
                .or_else(|| tool.and_then(|t| t.get("spec")).and_then(EvalVal::as_str));
            let pitch = parse_thread_spec(spec).map(|(_, p)| p).unwrap_or(1.5);
            (
                pitch,
                "mm/rev".to_string(),
                pitch,
                (pitch * 0.95).max(0.2),
                pitch * 1.05,
                "optimal".to_string(),
                None,
                Some("Pitch-locked to thread spec".to_string()),
            )
        } else if let Some(fq) = feed_qty {
            let (fmin_rev, fmax_rev) = if is_udrill && matches!(kind, "drill" | "bore_rough" | "bore_finish") {
                fam.udrill_fpr_window(tool_dia, udrill_ld)
            } else {
                fam.lathe_feed_window(kind, tool_dia)
            };
            let (fp_val, fp_unit, f_rev, fopt_min, fopt_max) = match fq.dimension {
                Dimension::FeedPerRev => (fq.value, "mm/rev".to_string(), fq.value, fmin_rev, fmax_rev),
                Dimension::FeedPerMin => {
                    let rev = fq.value / actual_rpm.max(1.0);
                    (
                        fq.value,
                        "mm/min".to_string(),
                        rev,
                        round_feed_min(fmin_rev * actual_rpm),
                        round_feed_min(fmax_rev * actual_rpm),
                    )
                }
                _ => (fq.value, "mm/rev".to_string(), fq.value, fmin_rev, fmax_rev),
            };
            let (mut f_st, mut f_nt) = evaluate_band(fp_val, fopt_min, fopt_max, "Feed", fam.display_name());
            if kind == "center_drill" && matches!(f_st.as_str(), "high" | "risk") {
                f_nt = Some(format!(
                    "Aggressive feed ({f_rev:.3} mm/rev) for Ø{tool_dia:.2}mm pilot in {} (opt {fmin_rev:.3}–{fmax_rev:.3}) — high tip snap risk",
                    fam.display_name()
                ));
            } else if fam.work_hardening() && f_st == "low" && matches!(kind, "turn_rough" | "turn_finish" | "bore_rough" | "bore_finish" | "face") {
                f_nt = Some(format!(
                    "Feed ({f_rev:.3} mm/rev) too light for {} — rubbing & work-hardening risk",
                    fam.display_name()
                ));
            }
            if matches!(kind, "turn_finish" | "bore_finish") && nose_rad > 0.05 && f_st == "optimal" {
                let ra = turning_geom::theoretical_turning_ra_um(f_rev, nose_rad);
                if ra > 6.3 {
                    f_st = "high".to_string();
                    f_nt = Some(format!(
                        "Finish feed produces theoretical Ra ≈ {ra:.1} µm on R{nose_rad:.1}mm nose"
                    ));
                }
            }
            let sec = if matches!(kind, "turn_finish" | "bore_finish") && nose_rad > 0.05 {
                let ra = turning_geom::theoretical_turning_ra_um(f_rev, nose_rad);
                Some(format!("Est. Ra ≈ {ra:.2} µm (R{nose_rad:.1}mm)"))
            } else if fp_unit == "mm/min" {
                Some(format!("{f_rev:.3} mm/rev (opt {fmin_rev:.3}–{fmax_rev:.3})"))
            } else {
                None
            };
            (fp_val, fp_unit, f_rev, fopt_min, fopt_max, f_st, f_nt, sec)
        } else {
            let (fmin_rev, fmax_rev) = if is_udrill && matches!(kind, "drill" | "bore_rough" | "bore_finish") {
                fam.udrill_fpr_window(tool_dia, udrill_ld)
            } else {
                fam.lathe_feed_window(kind, tool_dia)
            };
            let mid = 0.5 * (fmin_rev + fmax_rev);
            (mid, "mm/rev".to_string(), mid, fmin_rev, fmax_rev, "optimal".to_string(), None, None)
        };

    let (fd_smin, fd_smax) = gauge_scale(feed_prog_val, feed_opt_min, feed_opt_max, 0.0);
    let feed_gauge = ParamGauge {
        label: "Feed Rate".into(),
        unit: feed_prog_unit.clone(),
        prog_value: round3(feed_prog_val),
        prog_unit: feed_prog_unit.clone(),
        actual_vc_m_min: None,
        actual_rpm: None,
        actual_fz_mm_tooth: None,
        secondary_text: feed_secondary,
        opt_min: round3(feed_opt_min),
        opt_max: round3(feed_opt_max),
        scale_min: round3(fd_smin),
        scale_max: round3(fd_smax),
        status: feed_status,
        note: feed_note,
    };

    // Resolve DOC / Peck gauge
    let doc_field_key = if op.fields.contains_key("doc") {
        Some("doc")
    } else if op.fields.contains_key("peck") && matches!(kind, "groove" | "drill") {
        Some("peck")
    } else {
        None
    };

    let mut doc_gauge: Option<ParamGauge> = None;
    let mut eff_doc_mm: f64 = match kind {
        "part_off" | "groove" => blade_width,
        "drill" => tool_dia * 0.5,
        "center_drill" => (tool_dia * 0.5).max(1.0),
        "turn_finish" => ctx.last_od_leave_rad.unwrap_or(0.35),
        "bore_finish" => ctx.last_id_leave_rad.unwrap_or(0.25),
        "thread" => q_val(op.fields.get("first_pass"), &[Dimension::Length]).unwrap_or(0.25),
        _ => 1.0,
    };

    if let Some(dk) = doc_field_key {
        if let Some(doc_val) = q_val(op.fields.get(dk), &[Dimension::Length]) {
            if dk == "doc" {
                eff_doc_mm = doc_val;
            }
            let (d_opt_min, d_opt_max) = fam.lathe_doc_window(kind, nose_rad);
            let hole_depth = q_val(op.fields.get("depth"), &[Dimension::Length]).unwrap_or(0.0);
            let (mut d_st, mut d_nt) = if dk == "peck" && is_udrill {
                if hole_depth <= 1e-6 || doc_val < hole_depth - 1e-6 {
                    (
                        "high".to_string(),
                        Some("Pecking chips/breaks indexable U-drill inserts — omit peck and use continuous feed with through-spindle coolant".to_string()),
                    )
                } else {
                    ("optimal".to_string(), None)
                }
            } else {
                evaluate_band(doc_val, d_opt_min, d_opt_max, "Depth of cut", fam.display_name())
            };

            // Crucial Stainless/Titanium rubbing check: doc < nose_rad * 0.85
            if dk == "doc"
                && !is_udrill
                && matches!(kind, "turn_rough" | "turn_finish" | "bore_rough" | "bore_finish" | "face" | "back_face")
                && nose_rad > 0.05
                && doc_val < nose_rad * 0.85 - 1e-6
            {
                if fam.work_hardening() {
                    d_st = "low".to_string();
                    d_nt = Some("DOC smaller than insert nose radius — radial push-off & work-hardening risk".to_string());
                } else if d_st == "low" {
                    d_nt = Some("DOC smaller than insert nose radius — radial push-off & poor chip breaking".to_string());
                }
            }

            // Also warn on turn_rough if leave_dia leaves less than half the nose radius radially
            if kind == "turn_rough" && fam.work_hardening() && d_nt.is_none() {
                if let Some(ld) = q_val(op.fields.get("leave_dia"), &[Dimension::Length, Dimension::Diameter]) {
                    if ld * 0.5 < nose_rad * 0.5 - 1e-6 {
                        d_nt = Some(format!(
                            "Finish allowance ({:.2}mm radial) is smaller than 50% of R{nose_rad:.1}mm nose — finish pass may rub",
                            ld * 0.5
                        ));
                    }
                }
            }

            let (d_smin, d_smax) = gauge_scale(doc_val, d_opt_min, d_opt_max, 0.0);
            doc_gauge = Some(ParamGauge {
                label: if dk == "peck" { "Peck Depth".into() } else { "Depth of Cut".into() },
                unit: "mm".into(),
                prog_value: round2(doc_val),
                prog_unit: "mm".into(),
                actual_vc_m_min: None,
                actual_rpm: None,
                actual_fz_mm_tooth: None,
                secondary_text: if dk == "doc" && nose_rad > 0.05 {
                    Some(format!("Insert nose R{nose_rad:.1}mm"))
                } else {
                    None
                },
                opt_min: round2(d_opt_min),
                opt_max: round2(d_opt_max),
                scale_min: round2(d_smin),
                scale_max: round2(d_smax),
                status: d_st,
                note: d_nt,
            });
        }
    }

    // Coupled Physics: Power, Force, MRR, Beam Deflection
    let (power_kw, mrr_cm3_min, cutting_force_n) = if kind == "tap" {
        let tap_spec = op
            .fields
            .get("spec")
            .or_else(|| tool.and_then(|t| t.get("spec")))
            .and_then(EvalVal::as_str);
        let tap_pitch = parse_thread_spec(tap_spec)
            .map(|(_, p)| p)
            .unwrap_or_else(|| fpr.max(0.25));
        let (p, mrr) = turning_geom::estimate_tapping_power_and_mrr(
            mech.specific_cutting_force_n_mm2,
            ref_dia,
            tap_pitch,
            actual_rpm,
            0.80,
        );
        let f_cut = if actual_vc > 0.5 {
            (p * 0.80 * 60_000.0) / actual_vc
        } else {
            0.0
        };
        (p, mrr, f_cut)
    } else {
        let power_vc = if matches!(kind, "drill" | "center_drill") {
            actual_vc * 0.5
        } else {
            actual_vc
        };
        let p = turning_geom::estimate_turning_power_kw(
            mech.specific_cutting_force_n_mm2,
            eff_doc_mm,
            fpr,
            power_vc,
            0.80,
        );
        let f_cut = if is_udrill && kind == "drill" {
            // U-drill net tangential cutting force (~0.5 * kc * R * fn) + axial thrust (~0.45 * kc * R * fn)
            0.50 * mech.specific_cutting_force_n_mm2 * eff_doc_mm * fpr
        } else {
            mech.specific_cutting_force_n_mm2 * eff_doc_mm * fpr
        };
        let mrr = if matches!(kind, "drill" | "center_drill" | "ream") {
            (PI * tool_dia * tool_dia * 0.25) * (fpr * actual_rpm) / 1000.0
        } else {
            eff_doc_mm * fpr * actual_vc
        };
        (p, mrr, f_cut)
    };
    let power_load_pct = (power_kw / machine_power_kw.max(0.5)) * 100.0;
    let (avail_power_kw, avail_torque_nm) = spindle_curve.available_at_rpm(actual_rpm);
    let req_torque_nm = 9549.3 * power_kw / actual_rpm.max(1.0);
    let torque_load_pct = (req_torque_nm / avail_torque_nm.max(0.5)) * 100.0;
    let torque_status = torque_load_band(torque_load_pct);
    let spindle_load_pct = power_load_pct.max(torque_load_pct);

    let deflection_um = if is_udrill && matches!(kind, "drill" | "bore_rough" | "bore_finish") {
        // Alloy-steel U-drill body Euler-Bernoulli cantilever deflection (`d_core ≈ 0.78*D`, `E = 210 GPa`)
        let d_core = (0.78 * tool_dia).max(2.0);
        let inertia_mm4 = (PI * d_core.powi(4) / 64.0).max(1e-6);
        let depth_mm = (udrill_ld * tool_dia).max(tool_dia * 2.0);
        let l_eff = (depth_mm * 0.65).max(tool_dia * 2.0);
        let f_rad = if kind == "drill" {
            0.03 * cutting_force_n
        } else {
            0.35 * cutting_force_n
        };
        ((f_rad * l_eff.powi(3)) / (3.0 * 210_000.0 * inertia_mm4)) * 1000.0
    } else if matches!(kind, "drill" | "center_drill" | "ream" | "tap") {
        0.0
    } else {
        evaluate_lathe_op_deflection_um(prog, ctx, op, eff_doc_mm, fpr, mech)
    };
    let deflection_status = deflection_band(deflection_um, kind);

    let est_cycle_s = plan_cycle_s.unwrap_or_else(|| {
        let len = estimate_lathe_cut_len_mm(prog, op, ctx);
        let feed_mm_min = (fpr * actual_rpm).max(5.0);
        let passes = if matches!(kind, "turn_rough" | "bore_rough") { 3.0 } else { 1.0 };
        (passes * (len / feed_mm_min) * 60.0 + 3.0).max(1.0)
    });

    // Presets (Safe / Balanced / Fast) guaranteed in exact prog_unit, capping BOTH spindle load & deflection
    let presets = build_lathe_presets(
        &speed_gauge,
        &feed_gauge,
        doc_gauge.as_ref(),
        doc_field_key == Some("doc"),
        is_pitch_locked,
        actual_rpm,
        ref_dia,
        max_rpm,
        fam,
        kind,
        tool_dia,
        mech.specific_cutting_force_n_mm2,
        spindle_curve,
        eff_doc_mm,
        fpr,
        deflection_um,
    );

    let (mut overall_status, mut summary_note) = synthesize_op_summary(
        &speed_gauge,
        &feed_gauge,
        doc_gauge.as_ref(),
        power_load_pct,
        deflection_um,
        kind,
    );
    apply_spindle_torque_envelope_status(
        &mut overall_status,
        &mut summary_note,
        req_torque_nm,
        avail_torque_nm,
        torque_load_pct,
        actual_rpm,
        spindle_curve.base_rpm,
        power_load_pct,
    );

    let status_reason = build_status_reason(
        &overall_status,
        &summary_note,
        kind,
        false,
        fam.display_name(),
        &speed_gauge,
        &feed_gauge,
        doc_gauge.as_ref(),
        power_load_pct,
        Some(torque_load_pct),
        Some(torque_status),
        deflection_um,
        deflection_status,
        None,
        None,
    );

    let override_envelope = Some(build_lathe_override_envelope(
        kind,
        is_pitch_locked,
        fam,
        actual_rpm,
        actual_vc,
        fpr,
        &speed_gauge,
        &feed_gauge,
        torque_load_pct,
        power_load_pct,
        max_rpm,
        cutting_force_n,
    ));

    Some(ProcessHealthOp {
        setup_index: setup.index,
        setup_title: setup.title.clone(),
        stage_name: None,
        step_index,
        step_title: step_title.to_string(),
        op_kind: kind.to_string(),
        contour: None,
        tool_name: tool_name.to_string(),
        tool_summary: summarize_tool(tool_name, tool),
        source_line: op.span.line,
        op_index: op.op_index,
        speed: speed_gauge,
        feed: feed_gauge,
        doc: doc_gauge,
        spindle_load_pct: round1(spindle_load_pct),
        power_kw: round2(power_kw),
        machine_power_kw: round1(machine_power_kw),
        req_torque_nm: Some(round1(req_torque_nm)),
        avail_torque_nm: Some(round1(avail_torque_nm)),
        avail_power_kw: Some(round2(avail_power_kw)),
        torque_load_pct: Some(round1(torque_load_pct)),
        torque_status: Some(torque_status.to_string()),
        cutting_force_n: cutting_force_n.round(),
        peak_force_n: None,
        von_mises_stress_mpa: None,
        stress_utilization_pct: None,
        gullet_packing_pct: None,
        in_bue_zone: false,
        deflection_um: round1(deflection_um),
        deflection_status: deflection_status.to_string(),
        drill_torsion_pct: None,
        drill_torsion_status: None,
        mrr_cm3_min: round2(mrr_cm3_min),
        est_cycle_s: round1(est_cycle_s),
        overall_status,
        status_reason,
        summary_note,
        presets,
        editable_fields: EditableFields {
            speed_key: "speed".into(),
            feed_key: if is_pitch_locked { None } else { Some("feed".into()) },
            doc_key: doc_field_key.map(str::to_string),
        },
        is_milling: false,
        work_hardening: fam.work_hardening(),
        tool_dia_mm: Some(round2(ref_dia)),
        flutes: None,
        nose_rad_mm: Some(round2(nose_rad)),
        auto_derived: Vec::new(),
        override_envelope,
    })
}

/// Same fixed-pinned tailstock / cantilever Euler-Bernoulli beam model used in `validator.rs`,
/// tracking live turned OD by sequence order and accounting for facing's axial-dominant cut load.
fn evaluate_lathe_op_deflection_um(
    prog: &ExpandedProgram,
    ctx: &LatheSetupContext,
    op: &ExpandedOp,
    doc_mm: f64,
    feed_mm_rev: f64,
    mech: &turning_geom::MaterialMechanics,
) -> f64 {
    let mut candidates: Vec<(f64, f64, f64)> = Vec::new(); // (z_mm, live_od, bore_mm)
    let kind = op.kind.as_str();
    let is_facing = matches!(kind, "face" | "back_face");

    if let Some(pname) = op.fields.get("profile").and_then(EvalVal::as_str) {
        if let Some(prof) = prog.profiles.get(pname) {
            for seg in &prof.segments {
                // Skip centerline start points (e.g. `start dia 0mm, z 0mm`) so cantilevered
                // turning doesn't evaluate stiffness against a phantom thin needle.
                if seg.dia_mm < 1.0 {
                    continue;
                }
                let od = if prof.side == "id" {
                    infer_live_stiffness_od_at_z(prog, ctx, seg.z_mm)
                } else if ctx.is_hex_bar {
                    seg.dia_mm.min(ctx.stock_stiffness_dia).max(4.0)
                } else {
                    seg.dia_mm.max(4.0)
                };
                let bore = if prof.side == "id" {
                    (seg.dia_mm * 0.9).min(od * 0.9)
                } else {
                    0.0
                };
                candidates.push((seg.z_mm, od, bore));
            }
        }
    }

    if candidates.is_empty() {
        let z = match kind {
            "part_off" => q_val(op.fields.get("at_z"), &[Dimension::Length]).unwrap_or(ctx.jaw_face_z + 10.0),
            "groove" => q_val(op.fields.get("z_start"), &[Dimension::Length]).unwrap_or(-20.0),
            "thread" => q_val(op.fields.get("z_start"), &[Dimension::Length]).unwrap_or(-5.0),
            _ => 0.0,
        };
        let od = infer_live_stiffness_od_at_z(prog, ctx, z);
        candidates.push((z, od, 0.0));
    }

    let total_span = candidates
        .iter()
        .map(|&(z, _, _)| (z - ctx.jaw_face_z).max(0.0))
        .fold(0.0_f64, f64::max)
        .max((0.0 - ctx.jaw_face_z).max(0.0));

    // Facing feeds radially inward across the face: primary thrust reaction goes axially into
    // the chuck/spindle bearing (pure compression), while only a smaller lateral component
    // excites cantilever chatter rather than 2x OD diameter taper.
    let lateral_force_scale = if is_facing { 0.55 } else { 1.0 };

    let mut worst_mm = 0.0_f64;
    for &(z_mm, live_od, bore_mm) in &candidates {
        let overhang = (z_mm - ctx.jaw_face_z).max(0.0);
        if overhang <= 1e-3 || live_od < 1.0 {
            continue;
        }
        let mut defl_mm = if ctx.tailstock_active && total_span > 1e-3 {
            let u = (overhang / total_span).clamp(0.0, 1.0);
            let pos_scale = turning_geom::tailstock_compliance_scale(u);
            let r = turning_geom::evaluate_lathe_beam_deflection(
                total_span,
                live_od,
                bore_mm,
                doc_mm,
                feed_mm_rev,
                mech,
                true,
            );
            r.deflection_mm * pos_scale
        } else {
            turning_geom::evaluate_lathe_beam_deflection(
                overhang,
                live_od,
                bore_mm,
                doc_mm,
                feed_mm_rev,
                mech,
                false,
            )
            .deflection_mm
        };
        defl_mm *= lateral_force_scale;
        if ctx.steady_rest {
            defl_mm *= 0.2;
        }
        if defl_mm > worst_mm {
            worst_mm = defl_mm;
        }
    }
    worst_mm * 1000.0
}

// ============================================================================
// Milling Operation Evaluator (3-axis / 5-axis / Mill-Turn Live Tools)
// ============================================================================

#[allow(clippy::too_many_arguments)]
fn evaluate_milling_op(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    step_index: usize,
    step_title: &str,
    op: &ExpandedOp,
    tool_name: &str,
    tool: Option<&HashMap<String, EvalVal>>,
    fam: MaterialFamily,
    mech: &turning_geom::MaterialMechanics,
    spindle_curve: SpindleCurve,
    max_rpm: f64,
    plan_cycle_s: Option<f64>,
) -> Option<ProcessHealthOp> {
    let machine_power_kw = spindle_curve.max_power_kw;
    let kind = op.kind.as_str();
    let speed_qty = op.fields.get("speed").and_then(EvalVal::as_qty)?;
    let substrate = tool.map(tool_substrate_class).unwrap_or("carbide");
    let is_hss = matches!(substrate, "hss" | "hss_oxide" | "hss_co");
    let is_tsc = spindle_curve.supports_tsc && is_tsc_coolant(op, tool);

    let tdia = tool
        .and_then(|t| q_val(t.get("dia"), &[Dimension::Diameter, Dimension::Length]))
        .or_else(|| {
            parse_thread_spec(
                op.fields
                    .get("spec")
                    .or_else(|| tool.and_then(|t| t.get("spec")))
                    .and_then(EvalVal::as_str),
            )
            .map(|(d, _)| d)
        })
        .unwrap_or(10.0)
        .max(0.5);

    let tool_type = tool
        .and_then(|t| t.get("type"))
        .and_then(EvalVal::as_str)
        .unwrap_or("");
    let is_udrill = is_udrill_type(tool_type);
    let udrill_hole_ld = if is_udrill {
        let dep = q_val(op.fields.get("depth"), &[Dimension::Length])
            .or_else(|| {
                match (
                    q_val(op.fields.get("z_top"), &[Dimension::Length]),
                    q_val(op.fields.get("z_bottom"), &[Dimension::Length]),
                ) {
                    (Some(zt), Some(zb)) => Some((zt - zb).abs()),
                    _ => None,
                }
            })
            .unwrap_or(tdia * 2.0);
        dep / tdia.max(1.0)
    } else {
        2.0
    };

    let flutes = tool
        .and_then(|t| t.get("flutes"))
        .and_then(EvalVal::as_qty)
        .map(|q| q.value)
        .unwrap_or_else(|| turning_geom::default_milling_flutes(kind))
        .max(1.0);

    let is_orbital_csk = kind == "countersink"
        && tool.is_some_and(|t| crate::validator::is_orbital_countersink_op(op, t));
    let is_helical_bore = tool.is_some_and(|t| crate::validator::is_helical_bore_op(op, t));
    // Issue #46 Item #10: Detect zero-stock helical bore spring pass (`pilot_dia >= dia - 0.05`)
    let is_zero_stock_bore_spring = is_helical_bore
        && match (
            q_val(op.fields.get("dia"), &[Dimension::Length, Dimension::Diameter]),
            q_val(op.fields.get("pilot_dia"), &[Dimension::Length, Dimension::Diameter]),
        ) {
            (Some(bdia), Some(pdia)) => pdia >= bdia - 0.05,
            _ => false,
        };
    let physics_kind = if is_orbital_csk {
        "edge_break"
    } else if is_helical_bore {
        "profile_inside"
    } else {
        kind
    };

    // Effective diameter for chamfer/edge_break/engrave/orbital countersink
    let eff_dia = if physics_kind == "engrave" {
        tool.map_or(1.0, |t| crate::engrave_tslot::engrave_effective_dia_mm(op, t))
    } else if matches!(physics_kind, "chamfer" | "edge_break") {
        (tdia * 0.75).max(1.5)
    } else {
        tdia
    };

    let (speed_prog_val, speed_prog_unit, actual_vc, actual_rpm) = match speed_qty.dimension {
        Dimension::SpindleSpeed => {
            let rpm = speed_qty.value.max(1.0);
            let vc = (PI * eff_dia * rpm) / 1000.0;
            (rpm, "rpm".to_string(), vc, rpm)
        }
        Dimension::SurfaceSpeed => {
            let vc = speed_qty.value.max(0.1);
            let rpm = ((1000.0 * vc) / (PI * eff_dia)).min(max_rpm);
            (vc, "m/min".to_string(), vc, rpm)
        }
        _ => return None,
    };

    let is_plain_hss_stainless_drill = matches!(fam, MaterialFamily::Stainless)
        && matches!(physics_kind, "drill" | "spot_drill" | "cross_drill" | "axial_drill" | "countersink")
        && matches!(substrate, "hss" | "hss_oxide")
        && !is_tsc;
    let prior_pilot_dia = if physics_kind == "drill" && is_plain_hss_stainless_drill {
        prior_pilot_drill_dia_mm(prog, setup, op, tdia)
    } else {
        None
    };

    let (vc_opt_min, mut vc_opt_max) = if is_udrill && matches!(physics_kind, "drill" | "cross_drill" | "axial_drill") {
        fam.udrill_vc_window(udrill_hole_ld)
    } else {
        fam.mill_vc_window(physics_kind, substrate, is_tsc)
    };
    if is_plain_hss_stainless_drill && prior_pilot_dia.is_some() {
        vc_opt_max = if substrate == "hss_oxide" { 8.0 } else { 7.5 };
    }
    let (spd_opt_min, spd_opt_max) = if speed_prog_unit == "rpm" {
        let mut rmin = (1000.0 * vc_opt_min) / (PI * eff_dia);
        let mut rmax = (1000.0 * vc_opt_max) / (PI * eff_dia);
        rmax = rmax.min(max_rpm);
        if rmin > rmax * 0.80 {
            // Small cutter on standard VMC spindle ceiling — don't falsely mark "too slow"
            // Never above rmax: a low `max_spindle` (e.g. 250 rpm) would otherwise invert the
            // window and make the preset builder's `clamp(min, max)` panic.
            rmin = (rmax * 0.55).max(300.0).min(rmax);
        }
        (round_rpm(rmin), round_rpm(rmax))
    } else {
        (vc_opt_min, vc_opt_max)
    };

    let (speed_status, speed_note) = if is_plain_hss_stainless_drill {
        let warn_vc = vc_opt_max;
        let risk_vc = if prior_pilot_dia.is_some() {
            if substrate == "hss_oxide" { 11.5 } else { 10.5 }
        } else if substrate == "hss_oxide" {
            13.0
        } else {
            12.0
        };
        if actual_vc > risk_vc + 1e-6 {
            (
                "risk".to_string(),
                Some(format!(
                    "Surface speed {actual_vc:.1} m/min exceeds {risk_vc:.1} m/min risk ceiling for {substrate} in {} — severe edge burning / chip welding risk",
                    fam.display_name()
                )),
            )
        } else if actual_vc > warn_vc + 1e-6 {
            let note = if let Some(pdia) = prior_pilot_dia {
                format!(
                    "Surface speed {actual_vc:.1} m/min exceeds {warn_vc:.1} m/min when enlarging Ø{pdia:.1}mm pilot hole with {substrate} in {} — outer corners overheat rapidly (recommend 6.0–{warn_vc:.1} m/min)",
                    fam.display_name()
                )
            } else {
                format!(
                    "Surface speed {actual_vc:.1} m/min exceeds {warn_vc:.1} m/min safe limit for {substrate} in {} — accelerated outer-corner wear / chip welding",
                    fam.display_name()
                )
            };
            ("high".to_string(), Some(note))
        } else if actual_vc < vc_opt_min * 0.97 {
            (
                "low".to_string(),
                Some(format!(
                    "Surface speed {actual_vc:.1} m/min below optimal {vc_opt_min:.1}–{warn_vc:.1} m/min {substrate} window in {}",
                    fam.display_name()
                )),
            )
        } else {
            ("optimal".to_string(), None)
        }
    } else {
        let (mut st, mut nt) = evaluate_band(
            speed_prog_val,
            spd_opt_min,
            spd_opt_max,
            "Spindle speed",
            fam.display_name(),
        );
        // Issue #42: External-flood HSS/HSS-Co drilling in stainless/titanium burns edges rapidly above
        // 1.35× optimal Vc (e.g. >17.5 m/min for HSS-Co); evaluate directly on `actual_vc` so 10-RPM
        // rounding never downgrades 18 m/min from Risk to Caution.
        if matches!(fam, MaterialFamily::Stainless | MaterialFamily::Titanium)
            && matches!(physics_kind, "drill" | "spot_drill" | "cross_drill" | "axial_drill" | "countersink")
            && is_hss
            && !is_tsc
            && actual_vc > vc_opt_max * 1.35
        {
            st = "risk".to_string();
            nt = Some(format!(
                "Surface speed {actual_vc:.1} m/min significantly exceeds {vc_opt_min:.0}–{vc_opt_max:.0} m/min external-flood {substrate} {} window — rapid edge dulling & BUE seizure risk",
                fam.display_name()
            ));
        }
        (st, nt)
    };

    let speed_secondary = if speed_prog_unit == "rpm" {
        if vc_opt_max < 20.0 {
            Some(format!(
                "Vc {actual_vc:.1} m/min (opt {vc_opt_min:.1}–{vc_opt_max:.1} m/min)"
            ))
        } else {
            Some(format!(
                "Vc {actual_vc:.0} m/min (opt {vc_opt_min:.0}–{vc_opt_max:.0} m/min)"
            ))
        }
    } else {
        Some(format!("≈ {:.0} rpm @ Ø{eff_dia:.1}mm", actual_rpm))
    };

    let (spd_smin, spd_smax) = gauge_scale(speed_prog_val, spd_opt_min, spd_opt_max, 0.0);
    let speed_gauge = ParamGauge {
        label: "Spindle Speed".into(),
        unit: speed_prog_unit.clone(),
        prog_value: round1(speed_prog_val),
        prog_unit: speed_prog_unit.clone(),
        actual_vc_m_min: Some(round1(actual_vc)),
        actual_rpm: Some(actual_rpm.round()),
        actual_fz_mm_tooth: None,
        secondary_text: speed_secondary,
        opt_min: round1(spd_opt_min),
        opt_max: round1(spd_opt_max),
        scale_min: round1(spd_smin),
        scale_max: round1(spd_smax),
        status: speed_status,
        note: speed_note,
    };

    // Feed & Chip Load (fz)
    let is_pitch_locked = kind == "tap";
    let is_hole_op = matches!(physics_kind, "drill" | "spot_drill" | "countersink" | "ream" | "bore" | "cross_drill" | "axial_drill");
    let feed_qty = op.fields.get("feed").and_then(EvalVal::as_qty);

    let (
        feed_prog_val,
        feed_prog_unit,
        vf_mm_min,
        actual_fz,
        feed_opt_min,
        feed_opt_max,
        feed_status,
        feed_note,
        feed_secondary,
    ) = if is_pitch_locked {
        let spec = op
            .fields
            .get("spec")
            .or_else(|| tool.and_then(|t| t.get("spec")))
            .and_then(EvalVal::as_str);
        let pitch = parse_thread_spec(spec).map(|(_, p)| p).unwrap_or(1.0);
        let vf = pitch * actual_rpm;
        (
            round1(vf),
            "mm/min".to_string(),
            vf,
            None,
            round1(vf * 0.95),
            round1(vf * 1.05),
            "optimal".to_string(),
            None,
            Some(format!("Pitch-locked ({pitch:.2} mm/rev)")),
        )
    } else if let Some(fq) = feed_qty {
        if is_hole_op {
            let (fpr_min, fpr_max) = if is_udrill && matches!(kind, "drill" | "cross_drill" | "axial_drill") {
                fam.udrill_fpr_window(tdia, udrill_hole_ld)
            } else {
                let is_gummy_mild = turning_geom::is_low_carbon_gummy_steel(&prog.material);
                fam.mill_hole_fpr_window(kind, tdia, substrate, is_gummy_mild)
            };
            let round_hole_feed = |v: f64| -> f64 {
                if v < 60.0 {
                    v.round().max(5.0)
                } else {
                    round_feed_min(v)
                }
            };
            let (fp_val, fp_unit, vf, fpr, opt_lo, opt_hi) = match fq.dimension {
                Dimension::FeedPerMin => (
                    fq.value,
                    "mm/min".to_string(),
                    fq.value,
                    fq.value / actual_rpm.max(1.0),
                    round_hole_feed(fpr_min * actual_rpm),
                    round_hole_feed(fpr_max * actual_rpm),
                ),
                Dimension::FeedPerRev => (
                    fq.value,
                    "mm/rev".to_string(),
                    fq.value * actual_rpm,
                    fq.value,
                    fpr_min,
                    fpr_max,
                ),
                _ => (
                    fq.value,
                    "mm/min".to_string(),
                    fq.value,
                    fq.value / actual_rpm.max(1.0),
                    round_hole_feed(fpr_min * actual_rpm),
                    round_hole_feed(fpr_max * actual_rpm),
                ),
            };
            let (f_st, f_nt) = if is_plain_hss_stainless_drill
                && matches!(kind, "drill" | "cross_drill" | "axial_drill")
                && tdia >= 2.0
            {
                let (opt_min, opt_max, low_lim, warn_lim, risk_lim) =
                    plain_hss_stainless_drill_fpr_limits(tdia);
                if fpr > risk_lim + 1e-6 {
                    (
                        "risk".to_string(),
                        Some(format!(
                            "Drill feed ({fpr:.3} mm/rev) exceeds {risk_lim:.3} mm/rev risk limit for {substrate} Ø{tdia:.1}mm in {} — severe outer-corner heat, chip welding, and torsional snap risk",
                            fam.display_name()
                        )),
                    )
                } else if fpr > warn_lim + 1e-6 {
                    (
                        "high".to_string(),
                        Some(format!(
                            "Drill feed ({fpr:.3} mm/rev) exceeds {warn_lim:.3} mm/rev safe limit for {substrate} Ø{tdia:.1}mm in {} — outer-corner heat / chip welding risk (target {opt_min:.2}–{opt_max:.2} mm/rev)",
                            fam.display_name()
                        )),
                    )
                } else if fpr < low_lim - 1e-6 {
                    (
                        "low".to_string(),
                        Some(format!(
                            "Drill feed ({fpr:.3} mm/rev) below {low_lim:.3} mm/rev minimum for {substrate} Ø{tdia:.1}mm in {} — rubbing, work-hardening, and stringy gummy ribbons",
                            fam.display_name()
                        )),
                    )
                } else {
                    ("optimal".to_string(), None)
                }
            } else {
                let (mut st, mut nt) = evaluate_band(fp_val, opt_lo, opt_hi, "Drill feed", fam.display_name());
                // Issue #42: Deep stainless/titanium holes (>= 2.5×D) with external-flood HSS-Co
                // running light feed produce gummy ribbons that pack spiral flutes.
                let hole_depth_for_ld = q_val(op.fields.get("depth"), &[Dimension::Length]).unwrap_or(0.0);
                let is_deep_ss_hssco = kind == "drill"
                    && matches!(fam, MaterialFamily::Stainless | MaterialFamily::Titanium)
                    && substrate == "hss_co"
                    && !is_tsc
                    && tdia >= 3.0
                    && hole_depth_for_ld >= tdia * 2.5 - 1e-6;
                let light_fpr_floor = (0.0145 * tdia).clamp(0.045, 0.095);
                if is_deep_ss_hssco && fpr < light_fpr_floor - 1e-6 && st == "optimal" {
                    st = "low".to_string();
                    nt = Some(format!(
                        "Light feed ({fpr:.3} mm/rev) in {:.1}×D deep {} hole produces gummy ribbons & BUE flute packing — raise feed to >= {:.3} mm/rev",
                        hole_depth_for_ld / tdia,
                        fam.display_name(),
                        light_fpr_floor
                    ));
                }
                (st, nt)
            };
            let spot_suffix = if kind == "spot_drill" {
                let dep = q_val(op.fields.get("depth"), &[Dimension::Length]).unwrap_or(0.0);
                let ang = tool
                    .and_then(|t| q_val(t.get("angle"), &[Dimension::Angle]))
                    .unwrap_or(90.0);
                if dep > 0.0 {
                    let s_dia = (2.0 * dep * (ang.to_radians() * 0.5).tan()).min(tdia);
                    format!(" · spot Ø{s_dia:.2}mm ({ang:.0}°)")
                } else {
                    String::new()
                }
            } else {
                String::new()
            };
            let sec = Some(format!(
                "{fpr:.3} mm/rev (opt {fpr_min:.3}–{fpr_max:.3}){spot_suffix}"
            ));
            (fp_val, fp_unit, vf, None, opt_lo, opt_hi, f_st, f_nt, sec)
        } else {
            let (fz_min, fz_max) = fam.mill_fz_window(kind, tool_type, tdia);
            let (fp_val, fp_unit, vf, fz, opt_lo, opt_hi) = match fq.dimension {
                Dimension::FeedPerMin => {
                    let fz_v = fq.value / (actual_rpm.max(1.0) * flutes);
                    (
                        fq.value,
                        "mm/min".to_string(),
                        fq.value,
                        fz_v,
                        round_feed_min(fz_min * actual_rpm * flutes),
                        round_feed_min(fz_max * actual_rpm * flutes),
                    )
                }
                Dimension::FeedPerTooth => (
                    fq.value,
                    "mm/tooth".to_string(),
                    fq.value * actual_rpm * flutes,
                    fq.value,
                    fz_min,
                    fz_max,
                ),
                Dimension::FeedPerRev => (
                    fq.value,
                    "mm/rev".to_string(),
                    fq.value * actual_rpm,
                    fq.value / flutes,
                    round3(fz_min * flutes),
                    round3(fz_max * flutes),
                ),
                _ => {
                    let fz_v = fq.value / (actual_rpm.max(1.0) * flutes);
                    (
                        fq.value,
                        "mm/min".to_string(),
                        fq.value,
                        fz_v,
                        round_feed_min(fz_min * actual_rpm * flutes),
                        round_feed_min(fz_max * actual_rpm * flutes),
                    )
                }
            };
            let (f_st, mut f_nt) = evaluate_band(fp_val, opt_lo, opt_hi, "Feed / chip load", fam.display_name());
            if fam.work_hardening() && f_st == "low" {
                f_nt = Some(format!(
                    "Chip load ({fz:.4} mm/tooth) too light for {} — cutter rubs and work-hardens wall",
                    fam.display_name()
                ));
            }
            let sec = Some(format!(
                "fz {fz:.3} mm/tooth (opt {fz_min:.3}–{fz_max:.3})"
            ));
            (fp_val, fp_unit, vf, Some(round4(fz)), opt_lo, opt_hi, f_st, f_nt, sec)
        }
    } else {
        let (fz_min, fz_max) = fam.mill_fz_window(kind, tool_type, tdia);
        let mid_fz = 0.5 * (fz_min + fz_max);
        let vf = mid_fz * actual_rpm * flutes;
        (
            round_feed_min(vf),
            "mm/min".to_string(),
            vf,
            Some(round4(mid_fz)),
            round_feed_min(fz_min * actual_rpm * flutes),
            round_feed_min(fz_max * actual_rpm * flutes),
            "optimal".to_string(),
            None,
            None,
        )
    };

    let (fd_smin, fd_smax) = gauge_scale(feed_prog_val, feed_opt_min, feed_opt_max, 0.0);
    let feed_gauge = ParamGauge {
        label: if is_hole_op { "Plunge Feed".into() } else { "Feed Rate".into() },
        unit: feed_prog_unit.clone(),
        prog_value: if feed_prog_unit == "mm/min" {
            round1(feed_prog_val)
        } else {
            round3(feed_prog_val)
        },
        prog_unit: feed_prog_unit.clone(),
        actual_vc_m_min: None,
        actual_rpm: None,
        actual_fz_mm_tooth: actual_fz,
        secondary_text: feed_secondary,
        opt_min: if feed_prog_unit == "mm/min" {
            round1(feed_opt_min)
        } else {
            round3(feed_opt_min)
        },
        opt_max: if feed_prog_unit == "mm/min" {
            round1(feed_opt_max)
        } else {
            round3(feed_opt_max)
        },
        scale_min: round2(fd_smin),
        scale_max: round2(fd_smax),
        status: feed_status,
        note: feed_note,
    };

    let troch_peel_ae = crate::adaptive_mill::effective_pocket_ae_mm(prog, Some(setup), op, tdia);
    let prior_inside_ae = prior_internal_rough_ae_mm(prog, setup, op);
    let prior_outside_lw = if kind == "profile_outside" {
        crate::adaptive_mill::prior_profile_outside_cleared_lw(setup, op, None)
    } else {
        None
    };
    let profile_outside_overhang = if kind == "profile_outside" {
        crate::adaptive_mill::profile_outside_overhang_mm(prog, Some(setup), op, prior_outside_lw)
    } else {
        0.0
    };
    let tm_phys = (kind == "thread_mill")
        .then(|| crate::thread_mill::evaluate_thread_mill_physics(op, tool, &prog.material));
    // Nominal radial engagement ae (accounting for true stock overhang + corners on profile_outside!)
    let nominal_ae_mm = match op.fields.get("step_over").and_then(EvalVal::as_qty) {
        Some(q) if q.dimension == Dimension::Percent => tdia * (q.value / 100.0),
        Some(q) if q.dimension == Dimension::Length => q.value,
        _ => match kind {
            "slot" | "keyway" => tdia,
            "pocket" => troch_peel_ae.unwrap_or(tdia * 0.50),
            "face_mill" => {
                let cap_frac = tool
                    .and_then(|t| t.get("max_step_over"))
                    .and_then(EvalVal::as_qty)
                    .map(|q| {
                        if q.dimension == Dimension::Percent {
                            (q.value / 100.0).clamp(0.10, 0.90)
                        } else if q.dimension == Dimension::Length && tdia > 0.5 {
                            (q.value / tdia).clamp(0.10, 0.90)
                        } else {
                            0.75
                        }
                    })
                    .unwrap_or(0.75);
                tdia * cap_frac.min(0.75)
            }
            "thread_mill" => tm_phys.map_or((tdia * 0.12).max(0.3), |p| p.ae_mm),
            "profile_outside" => {
                if profile_outside_overhang > 1e-4
                    && profile_outside_overhang <= tdia * 0.15 + 1e-6
                {
                    profile_outside_overhang.max(0.05)
                } else {
                    let (eff_ae, _) = profile_outside_radial_engagement_mm(prog, op, tdia, tool);
                    eff_ae
                }
            }
            "profile_inside" | "surface_finish" => {
                if is_zero_stock_bore_spring {
                    0.05
                } else {
                    prior_inside_ae.unwrap_or_else(|| {
                        q_val(op.fields.get("leave_wall"), &[Dimension::Length])
                            .filter(|&w| w > 0.05)
                            .unwrap_or((tdia * 0.08).clamp(0.25, 1.0))
                    })
                }
            }
            "bore" if is_zero_stock_bore_spring => 0.05,
            "chamfer" | "edge_break" => q_val(op.fields.get("size"), &[Dimension::Length]).unwrap_or(0.6),
            _ => tdia * 0.45,
        },
    };
    // Peak worst-case radial engagement: closed pockets experience 100% full-width slotting
    // on their opening pass EXCEPT narrow work-hardening slots cleared with trochoidal peeling.
    let ae_mm = if kind == "pocket" {
        troch_peel_ae.unwrap_or_else(|| tdia.max(nominal_ae_mm))
    } else {
        nominal_ae_mm
    };

    // Axial Stepdown (step_down / peck) — coupled with actual radial engagement ae and L/D stickout!
    let doc_key = if op.fields.contains_key("step_down") {
        Some("step_down")
    } else if op.fields.contains_key("peck") && matches!(kind, "drill" | "cross_drill" | "axial_drill") {
        Some("peck")
    } else {
        None
    };

    let cut_span_z = if kind == "face_mill" {
        match (
            q_val(op.fields.get("from_z"), &[Dimension::Length]),
            q_val(op.fields.get("to_z"), &[Dimension::Length]),
        ) {
            (Some(fz), Some(tz)) => Some((fz - tz).abs()).filter(|&d| d > 1e-4),
            _ => None,
        }
    } else {
        match (
            q_val(op.fields.get("z_top"), &[Dimension::Length]),
            q_val(op.fields.get("z_bottom"), &[Dimension::Length]),
        ) {
            (Some(zt), Some(zb)) => Some((zt - zb).abs()).filter(|&d| d > 1e-4),
            _ => None,
        }
    };

    let is_solid_endmill_tool = tool.is_some_and(crate::adaptive_mill::tool_is_solid_endmill);
    let is_indexable_fm_tool = tool.is_some_and(crate::adaptive_mill::tool_is_indexable_face_mill);
    let stickout_ld = if (matches!(kind, "face_mill" | "pocket") && is_indexable_fm_tool) || is_hole_op {
        1.0
    } else {
        let reach_mm = tool
            .and_then(|t| q_val(t.get("reach"), &[Dimension::Length]))
            .or_else(|| {
                tool.and_then(|t| q_val(t.get("flute_len"), &[Dimension::Length]))
                    .map(|fl| fl * 1.15)
            })
            .unwrap_or(tdia * 2.5);
        (reach_mm / tdia.max(0.5)).max(1.0)
    };

    let mut doc_gauge: Option<ParamGauge> = None;
    let mut is_solid_endmill_facing = false;
    let mut is_hem_face_mill = false;
    let prof_strategy = if kind == "profile_outside" {
        crate::adaptive_mill::parse_profile_strategy(op.fields.get("strategy"))
            .unwrap_or(crate::adaptive_mill::ProfileStrategy::Auto)
    } else {
        crate::adaptive_mill::ProfileStrategy::Auto
    };
    let is_hem_profile_outside = kind == "profile_outside"
        && is_solid_endmill_tool
        && prof_strategy != crate::adaptive_mill::ProfileStrategy::Conventional
        && ae_mm <= tdia * 0.25 + 1e-6
        && (prof_strategy == crate::adaptive_mill::ProfileStrategy::Hem
            || (profile_outside_overhang >= tdia * 0.25 - 1e-6
                && ae_mm <= tdia * 0.22 + 1e-6
                && cut_span_z.is_some_and(|z| z >= 3.0 - 1e-6 && z >= 0.40 * tdia - 1e-6)));
    let is_light_outside_finish_skim = kind == "profile_outside"
        && !is_hem_profile_outside
        && is_solid_endmill_tool
        && prof_strategy != crate::adaptive_mill::ProfileStrategy::Conventional
        && profile_outside_overhang > 1e-4
        && profile_outside_overhang <= tdia * 0.15 + 1e-6
        && ae_mm <= tdia * 0.15 + 1e-6;
    let profile_outside_rct_active = is_hem_profile_outside
        && op
            .fields
            .get("chip_thinning")
            .and_then(EvalVal::as_bool)
            .unwrap_or(true);
    let pocket_strategy = if kind == "pocket" {
        crate::adaptive_mill::parse_pocket_strategy(op.fields.get("strategy"))
            .unwrap_or(crate::adaptive_mill::PocketStrategy::Auto)
    } else {
        crate::adaptive_mill::PocketStrategy::Auto
    };
    let is_open_pocket = kind == "pocket"
        && crate::adaptive_mill::is_geom_open_pocket(prog, setup, op, tdia);
    let is_pocket_low_ae_hem = kind == "pocket"
        && troch_peel_ae.is_some_and(|ae| {
            ae <= tdia
                * if pocket_strategy.is_explicit_low_ae() {
                    0.25
                } else {
                    0.20
                }
                + 1e-6
        });
    let pocket_rct_active = is_pocket_low_ae_hem
        && op
            .fields
            .get("chip_thinning")
            .and_then(EvalVal::as_bool)
            .unwrap_or(
                pocket_strategy.is_explicit_adaptive()
                    || (pocket_strategy == crate::adaptive_mill::PocketStrategy::Auto
                        && fam.work_hardening()
                        && ae_mm <= tdia * 0.20 + 1e-6),
            );
    let mut ap_mm = if let Some(p) = tm_phys {
        p.ap_mm
    } else {
        q_val(op.fields.get("step_down"), &[Dimension::Length])
            .map(|sd| cut_span_z.map_or(sd, |span| sd.min(span)))
            .or_else(|| q_val(op.fields.get("size"), &[Dimension::Length]))
            .unwrap_or_else(|| if is_hole_op { tdia * 0.5 } else { (tdia * 0.25).min(2.0) })
    };

    if let Some(dk) = doc_key {
        if let Some(raw_val) = q_val(op.fields.get(dk), &[Dimension::Length]) {
            let val = if dk == "step_down" {
                let eff = cut_span_z.map_or(raw_val, |span| raw_val.min(span));
                ap_mm = eff;
                eff
            } else {
                raw_val
            };
            let (mut ap_min, mut ap_max) = if dk == "peck" {
                let is_gummy_mild = turning_geom::is_low_carbon_gummy_steel(&prog.material);
                let (pmin, mut pmax) = fam.mill_peck_window(tdia, substrate, is_tsc, is_gummy_mild);
                // Issue #42: Deep blind stainless holes (>= 2.5×D) with external-flood HSS/HSS-Co
                // pack flutes above 0.30×D; tighten ceiling so Q2.6 on Ø6.5 (0.40×D) is flagged.
                let hole_depth_pk = q_val(op.fields.get("depth"), &[Dimension::Length]).unwrap_or(0.0);
                if matches!(fam, MaterialFamily::Stainless | MaterialFamily::Titanium)
                    && is_hss
                    && !is_tsc
                    && hole_depth_pk >= tdia * 2.5 - 1e-6
                {
                    pmax = pmax.min((tdia * 0.28).max(pmin + 0.1));
                }
                (pmin, pmax)
            } else {
                let ap_kind = if kind == "pocket" && is_indexable_fm_tool {
                    "face_mill"
                } else {
                    kind
                };
                fam.mill_ap_window(ap_kind, tdia)
            };
            is_solid_endmill_facing = dk == "step_down"
                && kind == "face_mill"
                && is_solid_endmill_tool;
            let fm_strategy = if kind == "face_mill" {
                crate::adaptive_mill::parse_face_mill_strategy(op.fields.get("strategy"))
                    .unwrap_or(crate::adaptive_mill::FaceMillStrategy::Auto)
            } else {
                crate::adaptive_mill::FaceMillStrategy::Auto
            };
            is_hem_face_mill = is_solid_endmill_facing
                && fm_strategy != crate::adaptive_mill::FaceMillStrategy::Conventional
                && ae_mm <= tdia * 0.25 + 1e-6
                && (fm_strategy == crate::adaptive_mill::FaceMillStrategy::Hem
                    || ae_mm <= tdia * 0.22 + 1e-6);
            let fm_explicit_corner_rad = if dk == "step_down" && kind == "face_mill" && fam.work_hardening() {
                tool.and_then(|t| {
                    q_val(t.get("corner_rad"), &[Dimension::Length])
                        .or_else(|| q_val(t.get("corner_radius"), &[Dimension::Length]))
                        .or_else(|| q_val(t.get("nose_rad"), &[Dimension::Length]))
                })
                .filter(|&r| r > 1e-4)
            } else {
                None
            };
            if is_solid_endmill_facing {
                // Solid carbide / HSS flat or bull-nose endmill facing: sharp ground bottom flutes
                // shear cleanly down to 0.10mm (or explicit `corner_rad` if declared).
                ap_min = fm_explicit_corner_rad.unwrap_or(0.10);
                ap_max = ap_max.max(ap_min + 0.5);
            } else if let Some(cr) = fm_explicit_corner_rad {
                ap_min = ap_min.max(cr);
                ap_max = ap_max.max(ap_min + 0.5);
            }
            // Couple allowable ap_max with actual peak radial engagement ae (including
            // closed-pocket 100% full-slot opening passes, low-engagement HEM trochoidal
            // peeling, post-pocket light wall finishing) and L/D stickout!
            let is_low_ae_hem = dk == "step_down"
                && (is_zero_stock_bore_spring
                    || is_hem_face_mill
                    || is_hem_profile_outside
                    || is_light_outside_finish_skim
                    || is_pocket_low_ae_hem
                    || prior_inside_ae.is_some_and(|ae| ae <= tdia * 0.15));
            if is_low_ae_hem {
                let flute_len = tool
                    .and_then(|t| q_val(t.get("flute_len"), &[Dimension::Length]))
                    .unwrap_or(tdia * 2.0);
                let hem_cap = if is_zero_stock_bore_spring {
                    (flute_len * 0.95).min(tdia * 2.5)
                } else if is_hem_face_mill {
                    (flute_len * 0.85).min(tdia * 2.0)
                } else if (is_pocket_low_ae_hem && is_open_pocket)
                    || is_hem_profile_outside
                    || is_light_outside_finish_skim
                {
                    (flute_len * 0.85).min(tdia * 2.5)
                } else {
                    (flute_len * 0.92).min(tdia * 2.2)
                };
                ap_max = ap_max.max(hem_cap);
            } else if dk == "step_down"
                && matches!(kind, "profile_outside" | "pocket" | "slot" | "keyway")
                && ae_mm > tdia * 0.18
            {
                let is_full_slot = ae_mm >= tdia * 0.85;
                let rough_cap = if is_full_slot {
                    match fam {
                        MaterialFamily::Stainless | MaterialFamily::Titanium => (tdia * 0.30).max(0.8),
                        MaterialFamily::MildSteel | MaterialFamily::AlloySteel | MaterialFamily::CastIron => (tdia * 0.55).max(1.5),
                        _ => (tdia * 0.90).max(2.0),
                    }
                } else {
                    match fam {
                        MaterialFamily::Stainless | MaterialFamily::Titanium => (tdia * 0.45).max(1.5),
                        MaterialFamily::MildSteel | MaterialFamily::AlloySteel | MaterialFamily::CastIron => (tdia * 0.75).max(2.0),
                        _ => (tdia * 1.10).max(2.5),
                    }
                };
                ap_max = ap_max.min(rough_cap);
            }
            if dk == "step_down" && stickout_ld > 3.0 {
                let derate = (3.0 / stickout_ld).clamp(0.45, 1.0);
                if is_solid_endmill_facing {
                    ap_min = (ap_min * derate).min(ap_min).max(0.10);
                } else {
                    ap_min = (ap_min * derate).max((tdia * 0.08).max(0.25));
                }
                ap_max = (ap_max * derate).max(ap_min + 0.15);
            }
            let hole_depth = q_val(op.fields.get("depth"), &[Dimension::Length])
                .or_else(|| {
                    match (
                        q_val(op.fields.get("z_top"), &[Dimension::Length]),
                        q_val(op.fields.get("z_bottom"), &[Dimension::Length]),
                    ) {
                        (Some(zt), Some(zb)) => Some((zt - zb).abs()),
                        _ => None,
                    }
                })
                .unwrap_or(0.0);
            let (d_st, d_nt) = if dk == "peck" && is_udrill {
                if hole_depth <= 1e-6 || val < hole_depth - 1e-6 {
                    (
                        "high".to_string(),
                        Some("Pecking chips/breaks indexable U-drill inserts — omit peck and use continuous feed with through-spindle coolant".to_string()),
                    )
                } else {
                    ("optimal".to_string(), None)
                }
            } else if dk == "peck"
                && matches!(fam, MaterialFamily::Stainless | MaterialFamily::Titanium)
                && matches!(substrate, "hss" | "hss_oxide")
                && !is_tsc
            {
                let risk_q = (tdia * 0.40).max(ap_max * 1.25);
                if val > risk_q + 1e-6 {
                    (
                        "risk".to_string(),
                        Some(format!(
                            "Peck depth ({val:.2}mm = {:.2}×D) exceeds 0.40×D ({risk_q:.2}mm) for {substrate} in {} — severe flute-gullet packing & chip-welding risk (use <= {ap_max:.2}mm with G83 full retract)",
                            val / tdia,
                            fam.display_name()
                        )),
                    )
                } else if val > ap_max + 1e-6 {
                    (
                        "high".to_string(),
                        Some(format!(
                            "Peck depth ({val:.2}mm = {:.2}×D) exceeds {ap_max:.2}mm limit for {substrate} in {} — flute-packing / chip-welding risk (recommend <= {ap_max:.2}mm with G83 full retract)",
                            val / tdia,
                            fam.display_name()
                        )),
                    )
                } else if val < ap_min * 0.97 {
                    (
                        "low".to_string(),
                        Some(format!(
                            "Peck depth ({val:.2}mm) below optimal {ap_min:.2}–{ap_max:.2}mm window for {substrate} in {}",
                            fam.display_name()
                        )),
                    )
                } else {
                    ("optimal".to_string(), None)
                }
            } else if is_solid_endmill_facing && fam.work_hardening() && val < ap_min - 1e-6 {
                let note = if let Some(cr) = fm_explicit_corner_rad {
                    format!(
                        "Shallow facing skim ({val:.2}mm) with solid endmill '{tool_name}' is below corner radius R{cr:.2}mm in work-hardening {} — may rub instead of shearing cleanly (recommend >= {cr:.2}mm)",
                        fam.display_name()
                    )
                } else {
                    format!(
                        "Shallow facing skim ({val:.2}mm) with solid endmill '{tool_name}' in work-hardening {} may rub instead of shearing cleanly (recommend >= {ap_min:.2}mm)",
                        fam.display_name()
                    )
                };
                ("low".to_string(), Some(note))
            } else if let Some(cr) = fm_explicit_corner_rad.filter(|&cr| val < cr - 1e-6) {
                (
                    "low".to_string(),
                    Some(format!(
                        "Axial depth of cut ({val:.2}mm) is below insert nose radius R{cr:.2}mm in work-hardening {} — insert tip may plow/rub instead of shearing cleanly (recommend >= {cr:.2}mm)",
                        fam.display_name()
                    )),
                )
            } else {
                evaluate_band(val, ap_min, ap_max, if dk == "peck" { "Peck depth" } else { "Stepdown" }, fam.display_name())
            };
            let (d_smin, d_smax) = gauge_scale(val, ap_min, ap_max, 0.0);
            doc_gauge = Some(ParamGauge {
                label: if dk == "peck" { "Peck Depth".into() } else { "Axial Stepdown".into() },
                unit: "mm".into(),
                prog_value: round2(val),
                prog_unit: "mm".into(),
                actual_vc_m_min: None,
                actual_rpm: None,
                actual_fz_mm_tooth: None,
                secondary_text: Some(format!("{:.0}% of Ø{tdia:.1}mm tool", (val / tdia) * 100.0)),
                opt_min: round2(ap_min),
                opt_max: round2(ap_max),
                scale_min: round2(d_smin),
                scale_max: round2(d_smax),
                status: d_st,
                note: d_nt,
            });
        }
    }

    // Coupled Physics: Milling Spindle Power, Force, MRR, Endmill Cantilever Deflection
    let (power_kw, mrr_cm3_min) = if is_pitch_locked {
        let tap_spec = op
            .fields
            .get("spec")
            .or_else(|| tool.and_then(|t| t.get("spec")))
            .and_then(EvalVal::as_str);
        let tap_pitch = parse_thread_spec(tap_spec)
            .map(|(_, p)| p)
            .unwrap_or_else(|| (vf_mm_min / actual_rpm.max(1.0)).max(0.25));
        turning_geom::estimate_tapping_power_and_mrr(
            mech.specific_cutting_force_n_mm2,
            tdia,
            tap_pitch,
            actual_rpm,
            0.80,
        )
    } else if is_hole_op {
        let fpr = vf_mm_min / actual_rpm.max(1.0);
        let p = turning_geom::estimate_turning_power_kw(
            mech.specific_cutting_force_n_mm2,
            tdia * 0.5,
            fpr,
            actual_vc * 0.5,
            0.80,
        );
        let mrr = (PI * tdia * tdia * 0.25) * vf_mm_min / 1000.0;
        (p, mrr)
    } else {
        let phys_rct = if is_hem_face_mill || pocket_rct_active || profile_outside_rct_active {
            crate::adaptive_mill::compute_rct_factor(ae_mm, tdia)
        } else {
            1.0
        };
        let eff_vf = vf_mm_min * phys_rct;
        let p = turning_geom::estimate_milling_power_kw(
            mech.specific_cutting_force_n_mm2,
            ap_mm,
            ae_mm,
            eff_vf,
            0.80,
        );
        let mrr = (ap_mm * nominal_ae_mm * eff_vf) / 1000.0;
        (p, mrr)
    };

    let power_load_pct = (power_kw / machine_power_kw.max(0.5)) * 100.0;
    let (avail_power_kw, avail_torque_nm) = spindle_curve.available_at_rpm(actual_rpm);
    let avail_power_load_pct = (power_kw / avail_power_kw.max(0.1)) * 100.0;
    let req_torque_nm = 9549.3 * power_kw / actual_rpm.max(1.0);
    let torque_load_pct = (req_torque_nm / avail_torque_nm.max(0.5)) * 100.0;
    let torque_status = torque_load_band(torque_load_pct);
    let spindle_load_pct = avail_power_load_pct.max(torque_load_pct);
    let cutting_force_n = if actual_vc > 0.5 {
        (power_kw * 0.80 * 60_000.0) / actual_vc
    } else {
        0.0
    };

    // First-principles cutting_physics mechanics (flute-root von Mises core stress, peak force,
    // gullet packing, BUE zone, and spot-drill cone/chisel thrust).
    let mut peak_force_n: Option<f64> = None;
    let mut von_mises_stress_mpa: Option<f64> = None;
    let mut stress_utilization_pct: Option<f64> = None;
    let mut gullet_packing_pct: Option<f64> = None;
    let mut in_bue_zone = false;
    let mut spot_margin_rub_advisory: Option<String> = None;

    let mut mill_phys_rep: Option<crate::cutting_physics::MillingMechanicsReport> = None;
    if is_solid_endmill_tool
        && !is_hole_op
        && !is_pitch_locked
        && !matches!(
            physics_kind,
            "chamfer" | "edge_break" | "engrave" | "thread_mill" | "t_slot"
        )
    {
        if let Some(tool_map) = tool {
            let mat_phys = crate::cutting_physics::MaterialPhysics::lookup(
                &prog.material,
                prog.hardness_hb,
            );
            let flute_len = q_val(tool_map.get("flute_len"), &[Dimension::Length])
                .unwrap_or(tdia * 2.0);
            let is_genuine_low_ae_hem = (is_hem_face_mill
                || is_pocket_low_ae_hem
                || is_hem_profile_outside
                || is_light_outside_finish_skim
                || prior_inside_ae.is_some_and(|ae| ae <= tdia * 0.15))
                && ae_mm <= tdia * 0.25 + 1e-6;
            let eff_flute_len = if is_genuine_low_ae_hem {
                flute_len.min(ap_mm.max(tdia * 1.6))
            } else {
                flute_len
            };
            let tool_spec = crate::auto_params::build_tool_mechanics_spec(
                tool_map,
                tdia,
                flutes,
                eff_flute_len,
            );
            let cut_dir = setup
                .safety
                .get("cut_direction")
                .and_then(EvalVal::as_str)
                .unwrap_or("climb");
            let phys_rct = if is_hem_face_mill || pocket_rct_active || profile_outside_rct_active {
                crate::adaptive_mill::compute_rct_factor(ae_mm, tdia)
            } else {
                1.0
            };
            let eff_vf = vf_mm_min * phys_rct;
            let eng = if ae_mm >= tdia * 0.85 - 1e-6 {
                crate::cutting_physics::EngagementState::full_slot(tdia, ap_mm)
            } else if cut_dir == "conventional" {
                crate::cutting_physics::EngagementState::from_ae_conv(tdia, ae_mm, ap_mm)
            } else {
                crate::cutting_physics::EngagementState::from_ae_climb(tdia, ae_mm, ap_mm)
            };
            let mrep = crate::cutting_physics::evaluate_milling_mechanics_at_feed(
                &mat_phys,
                &tool_spec,
                &eng,
                actual_rpm,
                eff_vf,
                is_tsc,
            );
            peak_force_n = Some(round1(mrep.peak_fxy_n));
            von_mises_stress_mpa = Some(round1(mrep.von_mises_stress_mpa));
            stress_utilization_pct = Some(round1(mrep.stress_utilization_pct));
            gullet_packing_pct = Some(round1(mrep.gullet_packing_ratio * 100.0));
            in_bue_zone = mrep.in_bue_zone;
            mill_phys_rep = Some(mrep);
        }
    } else if kind == "spot_drill" {
        if let Some(tool_map) = tool {
            let mat_phys = crate::cutting_physics::MaterialPhysics::lookup(
                &prog.material,
                prog.hardness_hb,
            );
            let spot_sub = crate::auto_params::resolve_physics_tool_substrate(tool_map);
            let spot_ang = q_val(tool_map.get("angle"), &[Dimension::Angle])
                .unwrap_or(if tool_type == "center_drill" { 60.0 } else { 90.0 });
            let spot_tip = q_val(
                tool_map.get("tip_dia"),
                &[Dimension::Length, Dimension::Diameter],
            )
            .or_else(|| {
                q_val(
                    tool_map.get("tip_rad"),
                    &[Dimension::Length, Dimension::Radius],
                )
                .map(|r| 2.0 * r)
            })
            .unwrap_or(0.0);
            let spot_dep = q_val(op.fields.get("depth"), &[Dimension::Length]).unwrap_or(0.0);
            let fpr = vf_mm_min / actual_rpm.max(1.0);
            let spot_spec =
                crate::cutting_physics::AxialDrillSpec::spot_drill(tdia, spot_ang, spot_sub)
                    .with_tip_flat_dia(spot_tip);
            let srep = crate::cutting_physics::evaluate_spot_and_drill_mechanics(
                &mat_phys,
                &spot_spec,
                spot_dep,
                actual_rpm,
                fpr,
                None,
            );
            peak_force_n = Some(round1(srep.axial_thrust_fz_n));
            if tool_type == "spot_drill" && srep.margin_rub_excess_mm > 0.02 {
                spot_margin_rub_advisory = Some(format!(
                    "Spot drill depth ({spot_dep:.2}mm) exceeds cutting cone height ({:.2}mm) — cylindrical margin rub & fracture risk",
                    srep.h_cone_mm
                ));
            }
        }
    }

    // Euler-Bernoulli endmill / U-drill cantilever deflection: delta = F_r * L^3 / (3 * E * I)
    let deflection_um = if is_udrill && matches!(kind, "drill" | "cross_drill" | "axial_drill") {
        let d_core = (0.78 * tdia).max(2.0);
        let inertia_mm4 = (PI * d_core.powi(4) / 64.0).max(1e-6);
        let depth_mm = (udrill_hole_ld * tdia).max(tdia * 2.0);
        let l_eff = (depth_mm * 0.65).max(tdia * 2.0);
        let radial_force_n = 0.03 * cutting_force_n;
        ((radial_force_n * l_eff.powi(3)) / (3.0 * 210_000.0 * inertia_mm4)) * 1000.0
    } else if is_hole_op || is_pitch_locked {
        0.0
    } else {
        let e_mpa = if is_hss { 210_000.0 } else { 580_000.0 }; // HSS vs solid carbide
        let stickout_mm = tool
            .and_then(|t| q_val(t.get("reach"), &[Dimension::Length]))
            .or_else(|| {
                tool.and_then(|t| q_val(t.get("flute_len"), &[Dimension::Length]))
                    .map(|fl| fl * 1.35)
            })
            .unwrap_or_else(|| (tdia * 3.0).clamp(18.0, 55.0));

        let is_hem_distributed = is_solid_endmill_hem_distributed_load(
            kind,
            is_solid_endmill_tool,
            is_hem_face_mill,
            tdia,
            ae_mm,
            ap_mm,
        );
        let (d_eff, l_eff) = if kind == "face_mill" && !is_solid_endmill_tool {
            // Rigid shell arbor
            ((tdia * 0.55).max(22.0), (stickout_mm * 0.65).min(35.0))
        } else if is_hem_distributed {
            // Distributed deep-flute HEM side-peel load centroid sits ap/2 up from the tip.
            (tdia * 0.80, (stickout_mm - 0.5 * ap_mm).max(stickout_mm * 0.60))
        } else if let Some(p) = tm_phys {
            // Thread mill relieved neck core diameter
            (p.effective_neck_dia_mm, stickout_mm)
        } else {
            // Fluted endmill core is ~0.80 * D
            (tdia * 0.80, stickout_mm)
        };
        let inertia_mm4 = (PI * d_eff.powi(4) / 64.0).max(1e-6);
        // Low-immersion climb HEM side-peeling exerts a lower radial/tangential force ratio (~0.45)
        // than wide-immersion conventional facing or full-width slotting (~0.65).
        let radial_force_n = (if is_hem_distributed { 0.45 } else { 0.65 }) * cutting_force_n;
        let defl_mm = (radial_force_n * l_eff.powi(3)) / (3.0 * e_mpa * inertia_mm4);
        defl_mm * 1000.0
    };
    let deflection_status = deflection_band(deflection_um, kind);

    // Issue #42: Twist-drill shank torsional breakage & Euler thrust-buckling safety check
    // (separate from spindle-kW % so a Ø6.5mm drill snapping at 1% spindle load never shows Green Optimal).
    let (drill_torsion_pct, drill_torsion_status, deep_drill_advisory): (Option<f64>, Option<String>, Option<String>) =
        if matches!(kind, "drill" | "cross_drill" | "axial_drill")
            && matches!(tool_type, "" | "twist_drill")
            && tdia >= 1.0
        {
            let fpr = vf_mm_min / actual_rpm.max(1.0);
            let hole_depth = q_val(op.fields.get("depth"), &[Dimension::Length]).unwrap_or(tdia * 2.0);
            let ld_ratio = hole_depth / tdia.max(0.5);
            let peck_ratio = q_val(op.fields.get("peck"), &[Dimension::Length])
                .map(|q| q / tdia)
                .unwrap_or(ld_ratio);

            // Shaw/Sandvik twist-drill cutting torque: M_c = kc * f * D^2 / 8000 (N·m)
            let t_cut_nm = (mech.specific_cutting_force_n_mm2 * fpr * tdia * tdia) / 8000.0;
            let mut k_pack = 1.35f64;
            if fam.work_hardening() && !is_tsc && ld_ratio >= 2.5 {
                if peck_ratio > 0.30 {
                    k_pack *= 1.0 + ((peck_ratio - 0.25) * 3.0).clamp(0.0, 1.8);
                }
                if actual_vc > vc_opt_max {
                    k_pack *= 1.0 + ((actual_vc / vc_opt_max.max(1.0)) - 1.0) * 1.4;
                }
                let light_fpr_floor = (0.0145 * tdia).clamp(0.045, 0.095);
                if is_hss && fpr < light_fpr_floor {
                    k_pack *= 1.35;
                }
            } else if peck_ratio > 1.5 && ld_ratio >= 3.0 && !is_tsc {
                k_pack *= 1.35;
            }
            let t_eff_nm = t_cut_nm * k_pack;

            // Fluted 2-flute twist-drill effective torsional core diameter (~0.50*D)
            let d_core = 0.50 * tdia;
            let wp_mm3 = (PI * d_core.powi(3)) / 16.0;
            let tau_y_mpa = match substrate {
                "hss" | "hss_oxide" => 720.0,
                "hss_co" => 820.0,
                _ => 950.0,
            };
            let t_yield_nm = ((tau_y_mpa * wp_mm3) / 1000.0).max(0.05);
            let torsion_pct = (t_eff_nm / t_yield_nm) * 100.0;

            // Slender-drill Euler thrust buckling check
            let e_mpa = if is_hss { 210_000.0 } else { 580_000.0 };
            let stickout_mm = tool
                .and_then(|t| q_val(t.get("reach"), &[Dimension::Length]))
                .unwrap_or((hole_depth + tdia * 2.0).max(tdia * 4.0));
            let i_core = (PI * d_core.powi(4)) / 64.0;
            let p_cr_n = ((2.0 * PI * PI * e_mpa * i_core) / (stickout_mm * stickout_mm).max(1.0)).max(10.0);
            let f_thrust_n = 0.55 * mech.specific_cutting_force_n_mm2 * fpr * tdia * 0.5 * k_pack;
            let buckling_pct = (f_thrust_n / p_cr_n) * 100.0;

            let peak_pct = torsion_pct.max(buckling_pct);
            let t_status = if peak_pct > 75.0 {
                "risk"
            } else if peak_pct > 50.0 {
                "caution"
            } else {
                "optimal"
            };

            let tip_angle = tool
                .and_then(|t| q_val(t.get("angle"), &[Dimension::Angle]))
                .unwrap_or(118.0);
            let missing_spot_note = if matches!(fam, MaterialFamily::Stainless | MaterialFamily::Titanium)
                && kind == "drill"
                && tdia >= 6.0
                && ld_ratio >= 2.5
                && tip_angle <= 125.0
                && !has_prior_spot_or_pilot_drill(prog, setup, op, tdia)
            {
                Some(format!(
                    "Deep {ld_ratio:.1}×D Ø{tdia:.1}mm {} hole ({tip_angle:.0}° point) lacks prior spot_drill/pilot — dead chisel-edge thrust & BUE wander risk",
                    fam.display_name()
                ))
            } else {
                None
            };

            (Some(round1(peak_pct)), Some(t_status.to_string()), missing_spot_note)
        } else {
            (None, None, None)
        };

    let est_cycle_s = plan_cycle_s.unwrap_or_else(|| {
        let approx_dist = 180.0;
        ((approx_dist / vf_mm_min.max(20.0)) * 60.0 + 3.0).max(1.0)
    });

    // Presets (Safe / Balanced / Fast) with coupled RPM <-> Feed in mm/min, capping BOTH spindle load & deflection!
    let cur_fz = vf_mm_min / (actual_rpm * flutes).max(1.0);
    let presets = build_milling_presets(
        &speed_gauge,
        &feed_gauge,
        doc_gauge.as_ref(),
        doc_key == Some("step_down"),
        is_pitch_locked,
        turning_geom::is_low_carbon_gummy_steel(&prog.material),
        is_hole_op,
        fam,
        substrate,
        kind,
        tool_type,
        tdia,
        eff_dia,
        flutes,
        ae_mm,
        max_rpm,
        mech.specific_cutting_force_n_mm2,
        spindle_curve,
        ap_mm,
        cur_fz,
        deflection_um,
    );

    let (mut overall_status, mut summary_note) = synthesize_op_summary(
        &speed_gauge,
        &feed_gauge,
        doc_gauge.as_ref(),
        power_load_pct,
        deflection_um,
        kind,
    );
    apply_spindle_torque_envelope_status(
        &mut overall_status,
        &mut summary_note,
        req_torque_nm,
        avail_torque_nm,
        torque_load_pct,
        actual_rpm,
        spindle_curve.base_rpm,
        power_load_pct,
    );
    if let (Some(tpct), Some(ref tst)) = (drill_torsion_pct, &drill_torsion_status) {
        if tst == "risk" {
            overall_status = "risk".to_string();
            if summary_note == "All parameters inside optimal window" || speed_gauge.status != "risk" {
                summary_note = format!(
                    "Drill-shank torsional/flute-packing load ({tpct:.0}% of yield) exceeds 75% safe limit — high drill breakage risk"
                );
            }
        } else if tst == "caution" && overall_status == "optimal" {
            overall_status = "caution".to_string();
            summary_note = format!(
                "Elevated drill-shank torsional load ({tpct:.0}% of yield) — watch chip evacuation & flute packing"
            );
        }
    }
    if let Some(note) = spot_margin_rub_advisory {
        overall_status = "risk".to_string();
        summary_note = note;
    }
    if let (Some(spct), Some(smpa)) = (stress_utilization_pct, von_mises_stress_mpa) {
        if spct > 125.0 || (spct > 100.0 && in_bue_zone) {
            overall_status = "risk".to_string();
            summary_note = format!(
                "Flute-root core stress ({smpa:.0} MPa = {spct:.0}% of cyclic allowable{}) — high flute snap risk",
                if in_bue_zone { " + BUE cold-welding zone" } else { "" }
            );
        } else if spct > 100.0 {
            if overall_status == "optimal" {
                overall_status = "caution".to_string();
            }
            if summary_note == "All parameters inside optimal window" {
                summary_note = format!(
                    "Elevated flute-root core stress ({smpa:.0} MPa = {spct:.0}% of cyclic fatigue limit) — reduce stepdown or chip load"
                );
            }
        }
    }
    if in_bue_zone && fam.work_hardening() {
        if overall_status == "optimal" {
            overall_status = "caution".to_string();
        }
        if summary_note == "All parameters inside optimal window" {
            summary_note = format!(
                "Surface speed ({actual_vc:.1} m/min) is inside {} Built-Up Edge (BUE) cold-welding zone — raise RPM",
                fam.display_name()
            );
        }
    }
    if let Some(note) = deep_drill_advisory {
        if overall_status == "optimal" {
            overall_status = "caution".to_string();
            summary_note = note;
        }
    }

    let mut status_reason = build_status_reason(
        &overall_status,
        &summary_note,
        kind,
        is_solid_endmill_facing,
        fam.display_name(),
        &speed_gauge,
        &feed_gauge,
        doc_gauge.as_ref(),
        power_load_pct,
        Some(torque_load_pct),
        Some(torque_status),
        deflection_um,
        deflection_status,
        drill_torsion_pct,
        drill_torsion_status.as_deref(),
    );
    if let (Some(spct), Some(smpa)) = (stress_utilization_pct, von_mises_stress_mpa) {
        if spct > 125.0 || (spct > 100.0 && in_bue_zone) {
            status_reason = Some(format!("Core stress {spct:.0}% ({smpa:.0} MPa)"));
        } else if spct > 100.0 && status_reason.as_deref() == Some("Parameter caution") {
            status_reason = Some(format!("Core stress {spct:.0}% ({smpa:.0} MPa)"));
        }
    }

    let override_envelope = Some(build_mill_override_envelope(
        prog,
        kind,
        is_pitch_locked,
        is_hss,
        fam,
        actual_rpm,
        actual_vc,
        vf_mm_min,
        flutes,
        actual_fz.unwrap_or_else(|| vf_mm_min / (actual_rpm.max(1.0) * flutes.max(1.0))),
        &speed_gauge,
        &feed_gauge,
        vc_opt_min,
        vc_opt_max,
        spindle_curve,
        torque_load_pct,
        power_load_pct,
        drill_torsion_pct,
        stress_utilization_pct,
        peak_force_n.or(Some(cutting_force_n.round())),
        max_rpm,
        mill_phys_rep.as_ref(),
    ));

    Some(ProcessHealthOp {
        setup_index: setup.index,
        setup_title: setup.title.clone(),
        stage_name: None,
        step_index,
        step_title: step_title.to_string(),
        op_kind: kind.to_string(),
        contour: op
            .fields
            .get("_mc_contour")
            .and_then(EvalVal::as_str)
            .or_else(|| {
                op.fields
                    .get("contour")
                    .or_else(|| op.fields.get("boundary"))
                    .and_then(EvalVal::as_str)
                    .filter(|s| !s.starts_with("__"))
            })
            .map(str::to_string),
        tool_name: tool_name.to_string(),
        tool_summary: summarize_tool(tool_name, tool),
        source_line: op.span.line,
        op_index: op.op_index,
        speed: speed_gauge,
        feed: feed_gauge,
        doc: doc_gauge,
        spindle_load_pct: round1(spindle_load_pct),
        power_kw: round2(power_kw),
        machine_power_kw: round1(machine_power_kw),
        req_torque_nm: Some(round1(req_torque_nm)),
        avail_torque_nm: Some(round1(avail_torque_nm)),
        avail_power_kw: Some(round2(avail_power_kw)),
        torque_load_pct: Some(round1(torque_load_pct)),
        torque_status: Some(torque_status.to_string()),
        cutting_force_n: cutting_force_n.round(),
        peak_force_n,
        von_mises_stress_mpa,
        stress_utilization_pct,
        gullet_packing_pct,
        in_bue_zone,
        deflection_um: round1(deflection_um),
        deflection_status: deflection_status.to_string(),
        drill_torsion_pct,
        drill_torsion_status,
        mrr_cm3_min: round2(mrr_cm3_min),
        est_cycle_s: round1(est_cycle_s),
        overall_status,
        status_reason,
        summary_note,
        presets,
        editable_fields: EditableFields {
            speed_key: "speed".into(),
            feed_key: if is_pitch_locked { None } else { Some("feed".into()) },
            doc_key: doc_key.map(str::to_string),
        },
        is_milling: true,
        work_hardening: fam.work_hardening(),
        tool_dia_mm: Some(round2(tdia)),
        flutes: Some(flutes),
        nose_rad_mm: None,
        auto_derived: Vec::new(),
        override_envelope,
    })
}

#[allow(clippy::too_many_arguments)]
fn build_mill_override_envelope(
    prog: &ExpandedProgram,
    kind: &str,
    is_pitch_locked: bool,
    is_hss: bool,
    fam: MaterialFamily,
    actual_rpm: f64,
    actual_vc: f64,
    vf_mm_min: f64,
    flutes: f64,
    base_fz: f64,
    speed_gauge: &ParamGauge,
    feed_gauge: &ParamGauge,
    vc_opt_min: f64,
    vc_opt_max: f64,
    spindle_curve: SpindleCurve,
    torque_load_pct: f64,
    power_load_pct: f64,
    drill_torsion_pct: Option<f64>,
    base_stress_pct: Option<f64>,
    base_force_n: Option<f64>,
    max_rpm: f64,
    mill_phys_rep: Option<&crate::cutting_physics::MillingMechanicsReport>,
) -> OverrideEnvelope {
    let mat_phys = crate::cutting_physics::MaterialPhysics::lookup(&prog.material, prog.hardness_hb);
    let bue_sub = if is_hss {
        crate::cutting_physics::ToolSubstrate::Hss
    } else {
        crate::cutting_physics::ToolSubstrate::CoatedCarbide
    };
    let phys_bue_min_vc = mat_phys.vc_window_m_min(bue_sub).0;
    let is_axial_hole = matches!(
        kind,
        "tap" | "ream" | "spot_drill" | "center_drill" | "drill" | "cross_drill" | "axial_drill"
    );
    let bue_floor_vc = if fam.work_hardening() && !is_hss && !is_axial_hole {
        Some(round1(phys_bue_min_vc))
    } else {
        None
    };
    let fz_opt_min = (feed_gauge.opt_min / (actual_rpm.max(1.0) * flutes.max(1.0))).max(0.004);
    let fz_opt_max = (feed_gauge.opt_max / (actual_rpm.max(1.0) * flutes.max(1.0))).max(fz_opt_min * 1.2);

    if is_pitch_locked {
        return OverrideEnvelope {
            rapid_prove_out_pct: 25,
            rapid_max_pct: 100,
            feed_min_pct: 100,
            feed_safer_pct: 100,
            feed_max_pct: 100,
            spindle_min_pct: 100,
            spindle_safer_pct: 100,
            spindle_max_pct: 100,
            locked_100: true,
            forbid_joint_spindle_drop: false,
            bue_floor_vc_m_min: None,
            kienzle_mc: round2(mat_phys.mc_exponent),
            base_rpm: actual_rpm.round(),
            base_feed_mm_min: round1(vf_mm_min),
            base_vc_m_min: round1(actual_vc),
            base_fz_mm: (base_fz * 10000.0).round() / 10000.0,
            fz_opt_min_mm: (fz_opt_min * 10000.0).round() / 10000.0,
            fz_opt_max_mm: (fz_opt_max * 10000.0).round() / 10000.0,
            vc_opt_max_m_min: round1(vc_opt_max),
            base_stress_pct,
            base_force_n,
            max_rpm: max_rpm.round(),
            make_safer_tip: "Rapid 25% on approach · Keep Feed & Spindle locked at 100% (synchronized pitch).".into(),
            do_not_do: "DO NOT change Feed or Spindle override during tapping — breaks tap immediately.".into(),
        };
    }

    // 1. Feed Override Sweep (50..=150% in 5% steps at Spindle = 100%)
    let rub_fz_floor = if fam.work_hardening() && !matches!(kind, "chamfer" | "edge_break" | "engrave") {
        fz_opt_min * 0.90
    } else {
        base_fz * 0.50
    };
    let mut feed_min_pct: u32 = 100;
    for pct in (50u32..=100).step_by(5) {
        let fz_p = base_fz * (pct as f64 / 100.0);
        if fz_p >= rub_fz_floor - 1e-6 {
            feed_min_pct = pct;
            break;
        }
    }
    let kienzle_exp = (1.0 - mat_phys.mc_exponent).clamp(0.5, 1.0);
    let (akw_100, atq_100) = spindle_curve.available_at_rpm(actual_rpm);
    let feed_pct_ok = |pct: u32| -> bool {
        let scale = pct as f64 / 100.0;
        let force_scale = scale.powf(kienzle_exp);
        if let Some(mrep) = mill_phys_rep {
            mrep.stress_utilization_pct * force_scale <= 100.0
                && mrep.gullet_packing_ratio * scale <= 0.35
                && mrep.peak_torque_nm * force_scale <= 0.85 * atq_100
                && mrep.cutting_power_kw * force_scale <= 0.85 * akw_100
        } else {
            let scaled_f = vf_mm_min * scale;
            let tq_ok = torque_load_pct * force_scale <= 85.0 && power_load_pct * scale <= 85.0;
            let drill_ok = drill_torsion_pct.map_or(true, |dt| dt * force_scale <= 75.0);
            let cap_ok = if kind == "spot_drill" {
                pct <= 110
            } else {
                scaled_f <= feed_gauge.opt_max * 1.15
            };
            tq_ok && drill_ok && cap_ok
        }
    };
    // Binary search on 5% grid [10..=30] -> [50%..=150%] (monotonically decreasing pass with pct)
    let mut lo_f: u32 = 10;
    let mut hi_f: u32 = 30;
    let mut feed_max_pct: u32 = feed_min_pct;
    if feed_pct_ok(150) {
        feed_max_pct = 150;
    } else if feed_pct_ok(50) {
        while lo_f < hi_f {
            let mid = (lo_f + hi_f + 1) / 2;
            if feed_pct_ok(mid * 5) {
                lo_f = mid;
            } else {
                hi_f = mid - 1;
            }
        }
        feed_max_pct = lo_f * 5;
    }
    feed_max_pct = feed_max_pct.max(feed_min_pct);
    let feed_safer_pct = if feed_max_pct < 100 {
        feed_max_pct
    } else if feed_min_pct >= 90 {
        feed_min_pct
    } else {
        let mid = ((feed_min_pct + 100) / 2 + 2) / 5 * 5;
        mid.clamp(feed_min_pct, 90)
    };

    // 2. Spindle Override Sweep via binary search on 5% grid [10..=20] -> [50%..=100%]
    let spindle_min_ok = |pct: u32| -> bool {
        let scale = pct as f64 / 100.0;
        let rpm_s = actual_rpm * scale;
        let vc_s = actual_vc * scale;
        let fz_ratio = 1.0 / scale.max(0.1);
        let fz_s = base_fz * fz_ratio;
        let bue_ok = bue_floor_vc.map_or(true, |bue| vc_s >= bue - 0.1);
        if !bue_ok {
            return false;
        }
        let force_scale = fz_ratio.powf(kienzle_exp);
        if let Some(mrep) = mill_phys_rep {
            if vc_s < phys_bue_min_vc - 0.1 || mrep.in_bue_zone {
                return false;
            }
            let (akw, atq) = spindle_curve.available_at_rpm(rpm_s);
            mrep.stress_utilization_pct * force_scale <= 100.0
                && mrep.gullet_packing_ratio * fz_ratio <= 0.35
                && mrep.peak_torque_nm * force_scale <= 0.85 * atq
                && mrep.cutting_power_kw * force_scale * scale <= 0.85 * akw
        } else {
            let vc_floor = bue_floor_vc.unwrap_or(vc_opt_min * 0.75);
            let fz_ok = fz_s <= fz_opt_max * 1.15;
            let tq_ok = torque_load_pct * force_scale <= 85.0;
            vc_s >= vc_floor - 0.1 && fz_ok && tq_ok
        }
    };
    let mut spindle_min_pct: u32 = 100;
    if spindle_min_ok(100) {
        let mut lo_s: u32 = 10;
        let mut hi_s: u32 = 20;
        while lo_s < hi_s {
            let mid = (lo_s + hi_s) / 2;
            if spindle_min_ok(mid * 5) {
                hi_s = mid;
            } else {
                lo_s = mid + 1;
            }
        }
        spindle_min_pct = lo_s * 5;
    }

    let mut spindle_max_pct: u32 = 100;
    for pct in (100u32..=120).step_by(5) {
        let scale = pct as f64 / 100.0;
        let rpm_s = actual_rpm * scale;
        let vc_s = actual_vc * scale;
        let fz_s = base_fz / scale;
        let rpm_ok = rpm_s <= max_rpm + 1e-6;
        let vc_ok = vc_s <= vc_opt_max * 1.15 + 0.5;
        let fz_ok = !fam.work_hardening() || fz_s >= rub_fz_floor * 0.90;
        if rpm_ok && vc_ok && fz_ok {
            spindle_max_pct = pct;
        }
    }
    let spindle_safer_pct: u32 = if fam.work_hardening() {
        100
    } else {
        100.min(spindle_max_pct)
    };
    let forbid_joint_spindle_drop = fam.work_hardening() && bue_floor_vc.is_some();

    let safer_stress_note = base_stress_pct
        .map(|s| {
            let est = s * (feed_safer_pct as f64 / 100.0).powf(1.0 - mat_phys.mc_exponent);
            format!(" (stress {:.0}% -> {:.0}%)", s, est)
        })
        .unwrap_or_default();

    let make_safer_tip = if fam.work_hardening() {
        format!(
            "Rapid 25% on approach · Keep Spindle 100% · Lower Feed to {feed_safer_pct}%{safer_stress_note}."
        )
    } else {
        format!(
            "Rapid 25% on approach · Lower Feed to {feed_safer_pct}%{safer_stress_note} · Keep Spindle {spindle_safer_pct}%."
        )
    };

    let do_not_do = if forbid_joint_spindle_drop {
        let bue = bue_floor_vc.unwrap_or(45.0);
        format!(
            "DO NOT drop Spindle < {spindle_min_pct}% ({} BUE < {bue:.0} m/min), DO NOT drop Feed & Spindle together (70%+70% keeps chip load 100% + triggers BUE), DO NOT push Feed > {feed_max_pct}%.",
            fam.display_name()
        )
    } else if kind == "spot_drill" {
        format!(
            "DO NOT exceed Feed > {feed_max_pct}% (chips spot cone tip) or drop Spindle < {spindle_min_pct}%."
        )
    } else {
        format!(
            "DO NOT push Feed > {feed_max_pct}% (tool load limit), DO NOT drop Feed < {feed_min_pct}% (rubbing), DO NOT drop Spindle < {spindle_min_pct}%."
        )
    };

    OverrideEnvelope {
        rapid_prove_out_pct: 25,
        rapid_max_pct: 100,
        feed_min_pct,
        feed_safer_pct,
        feed_max_pct,
        spindle_min_pct,
        spindle_safer_pct,
        spindle_max_pct,
        locked_100: false,
        forbid_joint_spindle_drop,
        bue_floor_vc_m_min: bue_floor_vc,
        kienzle_mc: round2(mat_phys.mc_exponent),
        base_rpm: actual_rpm.round(),
        base_feed_mm_min: round1(vf_mm_min),
        base_vc_m_min: round1(actual_vc),
        base_fz_mm: (base_fz * 10000.0).round() / 10000.0,
        fz_opt_min_mm: (fz_opt_min * 10000.0).round() / 10000.0,
        fz_opt_max_mm: (fz_opt_max * 10000.0).round() / 10000.0,
        vc_opt_max_m_min: round1(vc_opt_max.max(speed_gauge.opt_max.min(vc_opt_max * 1.2))),
        base_stress_pct,
        base_force_n,
        max_rpm: max_rpm.round(),
        make_safer_tip,
        do_not_do,
    }
}

#[allow(clippy::too_many_arguments)]
fn build_lathe_override_envelope(
    kind: &str,
    is_pitch_locked: bool,
    fam: MaterialFamily,
    actual_rpm: f64,
    actual_vc: f64,
    fpr: f64,
    speed_gauge: &ParamGauge,
    feed_gauge: &ParamGauge,
    torque_load_pct: f64,
    power_load_pct: f64,
    max_rpm: f64,
    cutting_force_n: f64,
) -> OverrideEnvelope {
    let bue_floor_vc = if fam.work_hardening() && !is_pitch_locked {
        Some(45.0)
    } else {
        None
    };
    if is_pitch_locked {
        return OverrideEnvelope {
            rapid_prove_out_pct: 25,
            rapid_max_pct: 100,
            feed_min_pct: 100,
            feed_safer_pct: 100,
            feed_max_pct: 100,
            spindle_min_pct: 100,
            spindle_safer_pct: 100,
            spindle_max_pct: 100,
            locked_100: true,
            forbid_joint_spindle_drop: false,
            bue_floor_vc_m_min: None,
            kienzle_mc: 0.25,
            base_rpm: actual_rpm.round(),
            base_feed_mm_min: round1(fpr * actual_rpm),
            base_vc_m_min: round1(actual_vc),
            base_fz_mm: (fpr * 10000.0).round() / 10000.0,
            fz_opt_min_mm: (feed_gauge.opt_min * 10000.0).round() / 10000.0,
            fz_opt_max_mm: (feed_gauge.opt_max * 10000.0).round() / 10000.0,
            vc_opt_max_m_min: round1(speed_gauge.opt_max),
            base_stress_pct: None,
            base_force_n: Some(cutting_force_n.round()),
            max_rpm: max_rpm.round(),
            make_safer_tip: "Rapid 25% on approach · Keep Feed & Spindle locked at 100% (synchronized thread pitch).".into(),
            do_not_do: "DO NOT change Feed or Spindle override during threading/tapping.".into(),
        };
    }
    let feed_min_pct: u32 = if fam.work_hardening() { 75 } else { 60 };
    let max_load = torque_load_pct.max(power_load_pct).max(1.0);
    let feed_max_pct: u32 = ((((85.0 / max_load) * 100.0 / 5.0).floor().clamp(0.0, 200.0)) as u32 * 5)
        .clamp(feed_min_pct, 130);
    let feed_safer_pct = if feed_max_pct < 100 { feed_max_pct } else { 85.max(feed_min_pct) };
    let spindle_min_pct: u32 = if let Some(bue) = bue_floor_vc {
        ((((bue / actual_vc.max(1.0)) * 100.0 / 5.0).ceil().clamp(0.0, 200.0)) as u32 * 5).clamp(70, 100)
    } else {
        80
    };
    let spindle_max_pct: u32 = if actual_rpm > 1.0 {
        ((((max_rpm / actual_rpm) * 100.0 / 5.0).floor().clamp(0.0, 200.0)) as u32 * 5).clamp(100, 120)
    } else {
        110
    };
    OverrideEnvelope {
        rapid_prove_out_pct: 25,
        rapid_max_pct: 100,
        feed_min_pct,
        feed_safer_pct,
        feed_max_pct,
        spindle_min_pct,
        spindle_safer_pct: 100,
        spindle_max_pct,
        locked_100: false,
        forbid_joint_spindle_drop: fam.work_hardening(),
        bue_floor_vc_m_min: bue_floor_vc,
        kienzle_mc: 0.25,
        base_rpm: actual_rpm.round(),
        base_feed_mm_min: round1(fpr * actual_rpm),
        base_vc_m_min: round1(actual_vc),
        base_fz_mm: (fpr * 10000.0).round() / 10000.0,
        fz_opt_min_mm: (feed_gauge.opt_min * 10000.0).round() / 10000.0,
        fz_opt_max_mm: (feed_gauge.opt_max * 10000.0).round() / 10000.0,
        vc_opt_max_m_min: round1(speed_gauge.opt_max),
        base_stress_pct: None,
        base_force_n: Some(cutting_force_n.round()),
        max_rpm: max_rpm.round(),
        make_safer_tip: format!("Rapid 25% on approach · Keep Spindle 100% · Lower Feed to {feed_safer_pct}% ({kind})."),
        do_not_do: if fam.work_hardening() {
            format!("DO NOT drop Spindle < {spindle_min_pct}% (BUE zone) or drop Feed < {feed_min_pct}% (work-hardening).")
        } else {
            format!("DO NOT exceed Feed > {feed_max_pct}% or drop Spindle < {spindle_min_pct}%.")
        },
    }
}

// ============================================================================
// Preset Generators
// ============================================================================

#[allow(clippy::too_many_arguments)]
fn build_lathe_presets(
    speed_g: &ParamGauge,
    feed_g: &ParamGauge,
    doc_g: Option<&ParamGauge>,
    doc_editable: bool,
    is_pitch_locked: bool,
    _actual_rpm: f64,
    ref_dia: f64,
    max_rpm: f64,
    fam: MaterialFamily,
    kind: &str,
    tool_dia: f64,
    kc: f64,
    spindle_curve: SpindleCurve,
    cur_eff_doc_mm: f64,
    cur_fpr: f64,
    cur_deflection_um: f64,
) -> ParamPresets {
    let defl_per_doc_fpr = if cur_deflection_um > 1e-6 && cur_eff_doc_mm > 1e-6 && cur_fpr > 1e-6 {
        cur_deflection_um / (cur_eff_doc_mm * cur_fpr)
    } else {
        0.0
    };
    let (warn_um, _risk_um) = deflection_thresholds(kind);

    let make = |frac: f64, power_cap_frac: f64, defl_cap_frac: f64| -> ParamPreset {
        let raw_spd = lerp(speed_g.opt_min, speed_g.opt_max, frac);
        let spd = if speed_g.prog_unit == "rpm" {
            round_rpm(raw_spd).clamp(speed_g.opt_min, speed_g.opt_max)
        } else {
            round_vc(raw_spd).clamp(speed_g.opt_min, speed_g.opt_max)
        };
        let (eff_vc, eff_rpm) = if speed_g.prog_unit == "rpm" {
            ((PI * ref_dia * spd) / 1000.0, spd)
        } else {
            (spd, ((1000.0 * spd) / (PI * ref_dia.max(1.0))).min(max_rpm))
        };

        let (fmin_rev, fmax_rev) = fam.lathe_feed_window(kind, tool_dia);
        let mut fpr = if is_pitch_locked {
            feed_g.prog_value
        } else {
            lerp(fmin_rev, fmax_rev, frac)
        };

        let mut doc_opt = doc_g.map(|dg| round_doc(lerp(dg.opt_min, dg.opt_max, frac)).clamp(dg.opt_min, dg.opt_max));
        let mut clamped_for_defl = false;

        // 1) Clamp doc/feed gently if cutting power would exceed target spindle load
        if !is_pitch_locked {
            if let Some(d) = doc_opt {
                if doc_editable {
                    let p = turning_geom::estimate_turning_power_kw(kc, d, fpr, eff_vc, 0.80);
                    let (avail_kw, _) = spindle_curve.available_at_rpm(eff_rpm);
                    let limit_kw = avail_kw * power_cap_frac;
                    if p > limit_kw && p > 0.01 {
                        let ratio = (limit_kw / p).clamp(0.45, 1.0);
                        let dg = doc_g.unwrap();
                        let new_d = round_doc((d * ratio).max(dg.opt_min)).clamp(dg.opt_min, dg.opt_max);
                        doc_opt = Some(new_d);
                        let p2 = turning_geom::estimate_turning_power_kw(kc, new_d, fpr, eff_vc, 0.80);
                        if p2 > limit_kw && p2 > 0.01 {
                            fpr = (fpr * (limit_kw / p2)).clamp(fmin_rev, fmax_rev);
                        }
                    }
                }
            }

            // 2) Clamp doc first, then feed, if predicted beam deflection exceeds target green cap
            if defl_per_doc_fpr > 0.0 {
                let defl_cap = warn_um * defl_cap_frac;
                let cur_d = if doc_editable {
                    doc_opt.unwrap_or(cur_eff_doc_mm)
                } else {
                    cur_eff_doc_mm
                };
                if defl_per_doc_fpr * cur_d * fpr > defl_cap {
                    clamped_for_defl = true;
                    if doc_editable {
                        if let Some(dg) = doc_g {
                            let target_d = (defl_cap / (defl_per_doc_fpr * fpr.max(1e-6)))
                                .clamp(dg.opt_min, dg.opt_max);
                            let stepped_d = ((target_d * 20.0).floor() / 20.0).clamp(dg.opt_min, dg.opt_max);
                            doc_opt = Some(stepped_d);
                        }
                    }
                    let cur_d2 = if doc_editable {
                        doc_opt.unwrap_or(cur_eff_doc_mm)
                    } else {
                        cur_eff_doc_mm
                    };
                    if defl_per_doc_fpr * cur_d2 * fpr > defl_cap {
                        let target_f = (defl_cap / (defl_per_doc_fpr * cur_d2.max(1e-6)))
                            .clamp(fmin_rev, fmax_rev);
                        fpr = ((target_f * 200.0).floor() / 200.0).clamp(fmin_rev, fmax_rev);
                    }
                }
            }
        }

        let feed_val = if is_pitch_locked {
            feed_g.prog_value
        } else if feed_g.prog_unit == "mm/min" {
            if clamped_for_defl {
                let raw_f = fpr * eff_rpm;
                ((raw_f / 5.0).floor() * 5.0).max(fmin_rev * eff_rpm).max(5.0)
            } else {
                round_feed_min(fpr * eff_rpm)
            }
        } else if clamped_for_defl {
            round3(fpr).clamp(fmin_rev, fmax_rev)
        } else {
            round_fpr(fpr).clamp(fmin_rev, fmax_rev)
        };

        ParamPreset {
            speed: round2(spd),
            speed_unit: speed_g.prog_unit.clone(),
            feed: round3(feed_val),
            feed_unit: feed_g.prog_unit.clone(),
            doc: doc_opt.map(round2),
            doc_unit: doc_g.map(|dg| dg.prog_unit.clone()),
        }
    };

    ParamPresets {
        safe: make(0.22, 0.55, 0.72),
        balanced: make(0.50, 0.68, 0.92),
        fast: make(0.82, 0.82, 0.98),
    }
}

#[allow(clippy::too_many_arguments)]
fn build_milling_presets(
    speed_g: &ParamGauge,
    feed_g: &ParamGauge,
    doc_g: Option<&ParamGauge>,
    step_down_editable: bool,
    is_pitch_locked: bool,
    is_gummy_mild: bool,
    is_hole_op: bool,
    fam: MaterialFamily,
    substrate: &str,
    kind: &str,
    tool_type: &str,
    tdia: f64,
    eff_dia: f64,
    flutes: f64,
    ae_mm: f64,
    max_rpm: f64,
    kc: f64,
    spindle_curve: SpindleCurve,
    cur_ap_mm: f64,
    cur_fz: f64,
    cur_deflection_um: f64,
) -> ParamPresets {
    let defl_per_ap_fz = if !is_hole_op && cur_deflection_um > 1e-6 && cur_ap_mm > 1e-6 && cur_fz > 1e-6 {
        cur_deflection_um / (cur_ap_mm * cur_fz)
    } else {
        0.0
    };
    let (warn_um, _risk_um) = deflection_thresholds(kind);

    let make = |frac: f64, power_cap_frac: f64, defl_cap_frac: f64| -> ParamPreset {
        let raw_spd = lerp(speed_g.opt_min, speed_g.opt_max, frac);
        let spd = if speed_g.prog_unit == "rpm" {
            round_rpm(raw_spd).clamp(speed_g.opt_min, speed_g.opt_max)
        } else {
            round_vc(raw_spd).clamp(speed_g.opt_min, speed_g.opt_max)
        };
        let eff_rpm = if speed_g.prog_unit == "rpm" {
            spd
        } else {
            ((1000.0 * spd) / (PI * eff_dia.max(0.5))).min(max_rpm)
        };

        let mut doc_opt = doc_g.map(|dg| round_doc(lerp(dg.opt_min, dg.opt_max, frac)).clamp(dg.opt_min, dg.opt_max));

        let feed_val = if is_pitch_locked {
            feed_g.prog_value
        } else if is_hole_op {
            let (fpr_min, fpr_max) = fam.mill_hole_fpr_window(kind, tdia, substrate, is_gummy_mild);
            let fpr = lerp(fpr_min, fpr_max, frac);
            if feed_g.prog_unit == "mm/rev" {
                round_fpr(fpr).clamp(fpr_min, fpr_max)
            } else {
                let raw_f = fpr * eff_rpm;
                if raw_f < 60.0 {
                    raw_f.round().max(5.0)
                } else {
                    round_feed_min(raw_f)
                }
            }
        } else {
            let (fz_min, fz_max) = fam.mill_fz_window(kind, tool_type, tdia);
            let mut fz = lerp(fz_min, fz_max, frac);
            let mut clamped_for_defl = false;

            // 1) Clamp stepdown/chip load if cutting power exceeds target spindle load
            if step_down_editable {
                if let Some(d) = doc_opt {
                    let vf = fz * eff_rpm * flutes;
                    let p = turning_geom::estimate_milling_power_kw(kc, d, ae_mm, vf, 0.80);
                    let (avail_kw, _) = spindle_curve.available_at_rpm(eff_rpm);
                    let limit_kw = avail_kw * power_cap_frac;
                    if p > limit_kw && p > 0.01 {
                        let dg = doc_g.unwrap();
                        let new_d = round_doc((d * (limit_kw / p)).max(dg.opt_min)).clamp(dg.opt_min, dg.opt_max);
                        doc_opt = Some(new_d);
                        let p2 = turning_geom::estimate_milling_power_kw(kc, new_d, ae_mm, vf, 0.80);
                        if p2 > limit_kw && p2 > 0.01 {
                            fz = (fz * (limit_kw / p2)).clamp(fz_min, fz_max);
                        }
                    }
                }
            }

            // 2) Clamp stepdown first, then chip load (feed), if predicted tool deflection exceeds green cap
            if defl_per_ap_fz > 0.0 {
                let defl_cap = warn_um * defl_cap_frac;
                let cur_d = if step_down_editable {
                    doc_opt.unwrap_or(cur_ap_mm)
                } else {
                    cur_ap_mm
                };
                if defl_per_ap_fz * cur_d * fz > defl_cap {
                    clamped_for_defl = true;
                    if step_down_editable {
                        if let Some(dg) = doc_g {
                            let target_d = (defl_cap / (defl_per_ap_fz * fz.max(1e-6)))
                                .clamp(dg.opt_min, dg.opt_max);
                            let stepped_d = ((target_d * 20.0).floor() / 20.0).clamp(dg.opt_min, dg.opt_max);
                            doc_opt = Some(stepped_d);
                        }
                    }
                    let cur_d2 = if step_down_editable {
                        doc_opt.unwrap_or(cur_ap_mm)
                    } else {
                        cur_ap_mm
                    };
                    if defl_per_ap_fz * cur_d2 * fz > defl_cap {
                        let target_fz = (defl_cap / (defl_per_ap_fz * cur_d2.max(1e-6)))
                            .clamp(fz_min, fz_max);
                        fz = ((target_fz * 1000.0).floor() / 1000.0).clamp(fz_min, fz_max);
                    }
                }
            }

            match feed_g.prog_unit.as_str() {
                "mm/tooth" => round3(fz).clamp(fz_min, fz_max),
                "mm/rev" => round3(fz * flutes),
                _ => {
                    let raw_vf = fz * eff_rpm * flutes;
                    if clamped_for_defl {
                        let min_vf = fz_min * eff_rpm * flutes;
                        ((raw_vf / 5.0).floor() * 5.0).max(min_vf).max(10.0)
                    } else {
                        round_feed_min(raw_vf)
                    }
                }
            }
        };

        ParamPreset {
            speed: round1(spd),
            speed_unit: speed_g.prog_unit.clone(),
            feed: if feed_g.prog_unit == "mm/min" {
                round1(feed_val)
            } else {
                round3(feed_val)
            },
            feed_unit: feed_g.prog_unit.clone(),
            doc: doc_opt.map(round2),
            doc_unit: doc_g.map(|dg| dg.prog_unit.clone()),
        }
    };

    ParamPresets {
        safe: make(0.22, 0.55, 0.72),
        balanced: make(0.50, 0.68, 0.92),
        fast: make(0.82, 0.82, 0.98),
    }
}

// ============================================================================
// MotionPlan Per-Operation Cycle Time Attribution
// ============================================================================

#[allow(clippy::type_complexity)]
fn estimate_op_cycle_times(
    plan: &MotionPlan,
    rapid_mm_min: f64,
    tool_change_s: f64,
) -> (
    HashMap<(usize, usize, String, usize), f64>,
    HashMap<(usize, usize, String), f64>,
) {
    let mut by_line: HashMap<(usize, usize, String, usize), f64> = HashMap::new();
    let mut by_step: HashMap<(usize, usize, String), f64> = HashMap::new();

    for setup in &plan.setups {
        let (mut cx, mut cy, mut cz) = (0.0, 0.0, 0.0);
        let mut cur_feed = 300.0;
        let mut cur_rpm = 1000.0;
        for mv in &setup.moves {
            let dt = if mv.kind == "spindle" {
                if let Some(rpm) = mv.spindle_rpm {
                    cur_rpm = rpm;
                } else if mv.surface_speed_m_min.is_some() {
                    cur_rpm = mv.max_rpm.unwrap_or(2500.0).min(1200.0);
                }
                0.0
            } else {
                if let Some(f) = mv.feed {
                    cur_feed = if mv.feed_mode.as_deref() == Some("mm_rev") {
                        f * cur_rpm
                    } else {
                        f
                    };
                }
                let (step_s, nx, ny, nz) = crate::motion::estimate_move_seconds(
                    mv,
                    cx,
                    cy,
                    cz,
                    cur_feed,
                    cur_rpm,
                    rapid_mm_min,
                    tool_change_s,
                );
                cx = nx;
                cy = ny;
                cz = nz;
                step_s
            };

            if dt > 0.0 && !mv.op_kind.is_empty() {
                if mv.source_line > 0 {
                    *by_line
                        .entry((setup.index, mv.step_index, mv.op_kind.clone(), mv.source_line))
                        .or_insert(0.0) += dt;
                }
                *by_step
                    .entry((setup.index, mv.step_index, mv.op_kind.clone()))
                    .or_insert(0.0) += dt;
            }
        }
    }

    (by_line, by_step)
}

// ============================================================================
// Low-RPM Spindle Torque Status & Cumulative Tool-Life / Cut-Distance Engine
// ============================================================================

fn torque_load_band(torque_load_pct: f64) -> &'static str {
    if torque_load_pct > 100.0 {
        "risk"
    } else if torque_load_pct > 85.0 {
        "caution"
    } else {
        "optimal"
    }
}

#[allow(clippy::too_many_arguments)]
fn apply_spindle_torque_envelope_status(
    overall_status: &mut String,
    summary_note: &mut String,
    req_torque_nm: f64,
    avail_torque_nm: f64,
    torque_load_pct: f64,
    actual_rpm: f64,
    base_rpm: f64,
    power_load_pct: f64,
) {
    if torque_load_pct > 100.0 {
        *overall_status = "risk".to_string();
        let note = if actual_rpm < base_rpm {
            format!(
                "Low-RPM spindle torque stall risk: requires {req_torque_nm:.1} N·m at {actual_rpm:.0} rpm (> {avail_torque_nm:.1} N·m available below {base_rpm:.0} rpm base speed — {torque_load_pct:.0}% torque load)"
            )
        } else {
            format!(
                "Spindle torque overload: requires {req_torque_nm:.1} N·m (> {avail_torque_nm:.1} N·m available at {actual_rpm:.0} rpm — {torque_load_pct:.0}% torque load)"
            )
        };
        if summary_note == "All parameters inside optimal window" || power_load_pct <= 90.0 {
            *summary_note = note;
        }
    } else if torque_load_pct > 85.0 {
        if overall_status == "optimal" {
            *overall_status = "caution".to_string();
            *summary_note = if actual_rpm < base_rpm {
                format!(
                    "High low-RPM spindle torque demand ({req_torque_nm:.1} N·m = {torque_load_pct:.0}% of {avail_torque_nm:.1} N·m available at {actual_rpm:.0} rpm; base speed {base_rpm:.0} rpm) — risk of spindle bog/stall"
                )
            } else {
                format!(
                    "High spindle torque demand ({req_torque_nm:.1} N·m = {torque_load_pct:.0}% of {avail_torque_nm:.1} N·m available at {actual_rpm:.0} rpm)"
                )
            };
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum AlloyWearTier {
    AusteniticStainless,
    SuperalloyOrTitanium,
    HardenedSteel,
}

fn classify_alloy_wear_tier(material_input: &str, fam: MaterialFamily) -> Option<AlloyWearTier> {
    let ml = material_input.to_ascii_lowercase();
    if matches!(fam, MaterialFamily::Titanium)
        || ml.contains("inconel")
        || ml.contains("718")
        || ml.contains("625")
        || ml.contains("hastelloy")
        || ml.contains("waspaloy")
        || ml.contains("monel")
        || ml.contains("nimonic")
        || ml.contains("rene")
    {
        return Some(AlloyWearTier::SuperalloyOrTitanium);
    }
    if ml.contains("hardened")
        || ml.contains("hrc")
        || ml.contains("tool steel")
        || ml.contains("52100")
        || ml.contains("d2 ")
        || ml == "d2"
        || ml.contains("h13")
        || ml.contains("m2 ")
        || ml.contains("a2 ")
    {
        return Some(AlloyWearTier::HardenedSteel);
    }
    if matches!(fam, MaterialFamily::Stainless)
        || ml.contains("sus304")
        || ml.contains("304")
        || ml.contains("316")
        || ml.contains("17-4")
        || ml.contains("17_4")
        || ml.contains("stainless")
    {
        return Some(AlloyWearTier::AusteniticStainless);
    }
    None
}

/// Returns `(threshold_dist_m, threshold_min)` before recommended edge check / insert index.
fn tool_life_thresholds(
    tier: AlloyWearTier,
    substrate: &str,
    is_hole_tool: bool,
) -> (f64, f64) {
    match (tier, substrate, is_hole_tool) {
        // Plain / steam-oxide M2 HSS
        (AlloyWearTier::AusteniticStainless, "hss" | "hss_oxide", true) => (1.2, 12.0),
        (AlloyWearTier::AusteniticStainless, "hss" | "hss_oxide", false) => (3.0, 12.0),
        (AlloyWearTier::SuperalloyOrTitanium, "hss" | "hss_oxide", true) => (0.6, 8.0),
        (AlloyWearTier::SuperalloyOrTitanium, "hss" | "hss_oxide", false) => (1.5, 8.0),
        (AlloyWearTier::HardenedSteel, "hss" | "hss_oxide", true) => (0.8, 10.0),
        (AlloyWearTier::HardenedSteel, "hss" | "hss_oxide", false) => (2.0, 10.0),

        // Cobalt HSS-Co (M35 / M42)
        (AlloyWearTier::AusteniticStainless, "hss_co", true) => (2.5, 18.0),
        (AlloyWearTier::AusteniticStainless, "hss_co", false) => (5.0, 18.0),
        (AlloyWearTier::SuperalloyOrTitanium, "hss_co", true) => (1.0, 10.0),
        (AlloyWearTier::SuperalloyOrTitanium, "hss_co", false) => (2.5, 10.0),
        (AlloyWearTier::HardenedSteel, "hss_co", true) => (1.5, 12.0),
        (AlloyWearTier::HardenedSteel, "hss_co", false) => (3.5, 12.0),

        // Superhard (CBN / Ceramic / PCD)
        (_, "superhard", true) => (15.0, 35.0),
        (_, "superhard", false) => (40.0, 45.0),

        // Solid / coated / indexable carbide
        (AlloyWearTier::AusteniticStainless, _, true) => (8.0, 25.0),
        (AlloyWearTier::AusteniticStainless, _, false) => (25.0, 30.0),
        (AlloyWearTier::SuperalloyOrTitanium, _, true) => (4.0, 15.0),
        (AlloyWearTier::SuperalloyOrTitanium, _, false) => (12.0, 18.0),
        (AlloyWearTier::HardenedSteel, _, true) => (5.0, 18.0),
        (AlloyWearTier::HardenedSteel, _, false) => (15.0, 20.0),
    }
}

fn estimate_motion_arc_len_mm(
    mv: &crate::motion::Move,
    cx: f64,
    cy: f64,
    cz: f64,
    nx: f64,
    ny: f64,
    nz: f64,
) -> f64 {
    let dz = nz - cz;
    if let (Some(i_off), Some(j_off)) = (mv.i, mv.j) {
        let r = i_off.hypot(j_off);
        if r > 1e-6 {
            let center_x = cx + i_off;
            let center_y = cy + j_off;
            let a0 = (cy - center_y).atan2(cx - center_x);
            let a1 = (ny - center_y).atan2(nx - center_x);
            let mut sweep = if mv.kind == "arc_cw" { a0 - a1 } else { a1 - a0 };
            while sweep < 0.0 {
                sweep += 2.0 * PI;
            }
            if sweep < 1e-6 && (nx - cx).hypot(ny - cy) < 1e-3 {
                sweep = 2.0 * PI;
            }
            return (r * sweep).hypot(dz);
        }
    }
    if let Some(r_raw) = mv.r {
        let r = r_raw.abs();
        let chord = (nx - cx).hypot(ny - cy);
        if r > 1e-6 && chord <= 2.0 * r + 1e-4 {
            let half = (chord / (2.0 * r)).clamp(-1.0, 1.0);
            let sweep = 2.0 * half.asin();
            return (r * sweep).hypot(dz);
        }
    }
    ((nx - cx).powi(2) + (ny - cy).powi(2) + dz * dz).sqrt()
}

#[derive(Default)]
struct ToolCutAccum {
    total_mm: f64,
    total_s: f64,
    cur_cont_mm: f64,
    cur_cont_s: f64,
    max_cont_mm: f64,
    max_cont_s: f64,
}

impl ToolCutAccum {
    fn add_cut(&mut self, mm: f64, secs: f64) {
        if mm > 0.0 {
            self.total_mm += mm;
            self.cur_cont_mm += mm;
            if self.cur_cont_mm > self.max_cont_mm {
                self.max_cont_mm = self.cur_cont_mm;
            }
        }
        if secs > 0.0 {
            self.total_s += secs;
            self.cur_cont_s += secs;
            if self.cur_cont_s > self.max_cont_s {
                self.max_cont_s = self.cur_cont_s;
            }
        }
    }

    fn reset_continuous(&mut self) {
        self.cur_cont_mm = 0.0;
        self.cur_cont_s = 0.0;
    }
}

fn compute_tool_life_advisories(
    prog: &ExpandedProgram,
    fam: MaterialFamily,
    plan: Option<&MotionPlan>,
    ops: &[ProcessHealthOp],
) -> Vec<ToolLifeAdvisory> {
    let Some(tier) = classify_alloy_wear_tier(&prog.material, fam) else {
        return Vec::new();
    };

    let mut accum: HashMap<String, ToolCutAccum> = HashMap::new();
    let mut tool_order: Vec<String> = Vec::new();
    let record_order = |t: &str, order: &mut Vec<String>| {
        if !t.is_empty() && !order.iter().any(|x| x == t) {
            order.push(t.to_string());
        }
    };

    if let Some(p) = plan {
        for setup in &p.setups {
            let (mut cx, mut cy, mut cz) = (0.0, 0.0, 0.0);
            let mut cur_feed = 300.0;
            let mut cur_rpm = 1000.0;
            let mut cur_tool = String::new();
            for mv in &setup.moves {
                if mv.kind == "tool_change" {
                    if let Some(tn) = mv.tool_name.as_deref() {
                        cur_tool = tn.to_string();
                        record_order(&cur_tool, &mut tool_order);
                    }
                    continue;
                }
                if mv.kind == "check_tool" {
                    let chk_t = mv.tool_name.as_deref().unwrap_or(cur_tool.as_str());
                    if let Some(entry) = accum.get_mut(chk_t) {
                        entry.reset_continuous();
                    }
                    continue;
                }
                if mv.kind == "spindle" {
                    if let Some(rpm) = mv.spindle_rpm {
                        cur_rpm = rpm.max(1.0);
                    } else if mv.surface_speed_m_min.is_some() {
                        cur_rpm = mv.max_rpm.unwrap_or(2500.0).min(1200.0).max(1.0);
                    }
                    continue;
                }
                if let Some(f) = mv.feed {
                    cur_feed = if mv.feed_mode.as_deref() == Some("mm_rev") {
                        (f * cur_rpm).max(1.0)
                    } else {
                        f.max(1.0)
                    };
                }
                let active_tool = mv
                    .tool_name
                    .as_deref()
                    .filter(|s| !s.is_empty())
                    .unwrap_or(cur_tool.as_str());
                let nx = mv.dia.map(|d| d / 2.0).or(mv.x).unwrap_or(cx);
                let ny = mv.y.unwrap_or(cy);
                let nz = mv.z.unwrap_or(cz);

                let (cut_mm, cut_s, out_z) = match mv.kind.as_str() {
                    "linear" => {
                        let d = ((nx - cx).powi(2) + (ny - cy).powi(2) + (nz - cz).powi(2)).sqrt();
                        (d, (d / cur_feed.max(1.0)) * 60.0, nz)
                    }
                    "arc_cw" | "arc_ccw" => {
                        let d = estimate_motion_arc_len_mm(mv, cx, cy, cz, nx, ny, nz);
                        (d, (d / cur_feed.max(1.0)) * 60.0, nz)
                    }
                    "cycle_drill" | "cycle_peck" => {
                        let r_plane = mv.meta["r_plane_mm"].as_f64();
                        let z_bot = mv.meta["z_bottom_mm"].as_f64().or(mv.z);
                        let cut_depth = match (r_plane, z_bot) {
                            (Some(rp), Some(zb)) => (rp - zb).abs(),
                            _ => mv.meta["depth_mm"].as_f64().unwrap_or(10.0).abs(),
                        };
                        let return_z = if mv.meta["return_plane"].as_str() == Some("G99") {
                            r_plane.unwrap_or(cz)
                        } else {
                            mv.meta["retract_z_mm"].as_f64().or(r_plane).unwrap_or(cz)
                        };
                        (cut_depth, (cut_depth / cur_feed.max(1.0)) * 60.0, return_z)
                    }
                    "cycle_tap" => {
                        let r_plane = mv.meta["r_plane_mm"].as_f64();
                        let z_bot = mv.meta["z_bottom_mm"].as_f64().or(mv.z);
                        let cut_depth = match (r_plane, z_bot) {
                            (Some(rp), Some(zb)) => (rp - zb).abs(),
                            _ => mv.meta["depth_mm"].as_f64().unwrap_or(10.0).abs(),
                        };
                        let return_z = if mv.meta["return_plane"].as_str() == Some("G99") {
                            r_plane.unwrap_or(cz)
                        } else {
                            mv.meta["retract_z_mm"].as_f64().or(r_plane).unwrap_or(cz)
                        };
                        (cut_depth, (2.0 * cut_depth / cur_feed.max(1.0)) * 60.0, return_z)
                    }
                    "cycle_thread" => {
                        let passes = mv.meta["passes"].as_u64().unwrap_or(6) as f64;
                        let len = mv.meta["length_mm"].as_f64().unwrap_or(20.0).abs();
                        let pitch = mv.meta["pitch_mm"].as_f64().unwrap_or(1.5);
                        let tfeed = (cur_rpm * pitch).max(1.0);
                        let d = passes * len;
                        (d, (d / tfeed) * 60.0, nz)
                    }
                    _ => (0.0, 0.0, nz),
                };

                if cut_mm > 0.0 && !active_tool.is_empty() {
                    record_order(active_tool, &mut tool_order);
                    accum
                        .entry(active_tool.to_string())
                        .or_default()
                        .add_cut(cut_mm, cut_s);
                }

                cx = nx;
                cy = ny;
                cz = out_z;
            }
        }
    } else {
        for op in ops {
            if op.tool_name.is_empty() {
                continue;
            }
            record_order(&op.tool_name, &mut tool_order);
            let vf = match op.feed.prog_unit.as_str() {
                "mm/min" => op.feed.prog_value.max(10.0),
                "mm/rev" => (op.feed.prog_value * op.speed.actual_rpm.unwrap_or(500.0)).max(10.0),
                "mm/tooth" => {
                    (op.feed.prog_value
                        * op.speed.actual_rpm.unwrap_or(500.0)
                        * op.flutes.unwrap_or(4.0))
                    .max(10.0)
                }
                _ => 200.0,
            };
            let cut_s = op.est_cycle_s.max(0.0);
            let cut_mm = vf * (cut_s / 60.0);
            accum
                .entry(op.tool_name.clone())
                .or_default()
                .add_cut(cut_mm, cut_s);
        }
    }

    let mut advisories = Vec::new();
    for tool_name in tool_order {
        let Some(st) = accum.get(&tool_name) else {
            continue;
        };
        let tool_fields = prog.tools.get(&tool_name);
        let substrate = tool_fields.map(tool_substrate_class).unwrap_or("carbide");
        let tool_type = tool_fields
            .and_then(|t| t.get("type"))
            .and_then(EvalVal::as_str)
            .unwrap_or("");
        let is_hole_tool = matches!(
            tool_type,
            "twist_drill" | "spot_drill" | "center_drill" | "indexable_drill" | "u_drill" | "reamer" | "rigid_tap" | "tap"
        );
        let (thresh_m, thresh_min) = tool_life_thresholds(tier, substrate, is_hole_tool);

        let total_dist_m = st.total_mm / 1000.0;
        let total_min = st.total_s / 60.0;
        let cont_dist_m = st.max_cont_mm / 1000.0;
        let cont_min = st.max_cont_s / 60.0;

        let dist_ratio = cont_dist_m / thresh_m.max(0.1);
        let time_ratio = cont_min / thresh_min.max(0.5);
        let peak_ratio = dist_ratio.max(time_ratio);

        if peak_ratio >= 1.0 {
            let severity = if peak_ratio >= 1.5 {
                "warning"
            } else {
                "info"
            }
            .to_string();
            let tier_label = match tier {
                AlloyWearTier::AusteniticStainless => fam.display_name(),
                AlloyWearTier::SuperalloyOrTitanium => "Titanium / Superalloy",
                AlloyWearTier::HardenedSteel => "Hardened / Tool Steel",
            };
            let message = format!(
                "Tool '{}' ({substrate}) accumulates {:.1}m cut distance ({:.1} min in-cut) in {} without an intermediate check_tool — exceeds recommended continuous edge-life interval ({:.1}m / {:.0} min).",
                tool_name, total_dist_m, total_min, tier_label, thresh_m, thresh_min
            );
            let recommendation = format!(
                "Insert `optional_stop` (M01) or `check_tool {{ tool: {tool_name}, mode: breakage }}` mid-run to inspect cutting edges / index inserts before flank wear causes work-hardening or breakage."
            );
            advisories.push(ToolLifeAdvisory {
                tool_name: tool_name.clone(),
                tool_summary: summarize_tool(&tool_name, tool_fields),
                substrate: substrate.to_string(),
                material_family: tier_label.to_string(),
                total_cut_dist_m: round2(total_dist_m),
                total_cut_min: round2(total_min),
                threshold_dist_m: round1(thresh_m),
                threshold_min: round1(thresh_min),
                severity,
                message,
                recommendation,
            });
        }
    }

    advisories
}

// ============================================================================
// Helper Utilities
// ============================================================================

fn evaluate_band(val: f64, opt_min: f64, opt_max: f64, label: &str, mat_name: &str) -> (String, Option<String>) {
    let lo_tol = opt_min * 0.97;
    let hi_tol = opt_max * 1.03;
    if val >= lo_tol && val <= hi_tol {
        return ("optimal".into(), None);
    }
    if val < lo_tol {
        let note = format!("{label} below optimal {mat_name} window — rubbing / built-up edge or slow cycle");
        return ("low".into(), Some(note));
    }
    if val > opt_max * 1.38 {
        let note = format!("{label} significantly exceeds {mat_name} window — rapid tool wear / breakage risk");
        return ("risk".into(), Some(note));
    }
    let note = format!("{label} above optimal {mat_name} window — accelerated edge wear");
    ("high".into(), Some(note))
}

fn deflection_thresholds(op_kind: &str) -> (f64, f64) {
    if matches!(op_kind, "face" | "back_face") {
        // Facing deflection does not double into OD diameter taper; wider chatter bounds apply.
        (40.0, 80.0)
    } else {
        (25.0, 50.0)
    }
}

/// True when a solid-endmill cut operates in low-immersion distributed-flute HEM mode, where
/// the cutting load centroid shifts `ap/2` up from the tip
/// (`L_eff = (stickout - 0.5*ap).max(0.60*stickout)`) and low-immersion climb peeling lowers
/// the radial/tangential force ratio (`0.45` vs `0.65`).
pub(crate) fn is_solid_endmill_hem_distributed_load(
    kind: &str,
    is_solid_em: bool,
    is_hem_face_mill: bool,
    tdia: f64,
    ae_mm: f64,
    ap_mm: f64,
) -> bool {
    if !is_solid_em {
        return false;
    }
    if kind == "face_mill" {
        return is_hem_face_mill;
    }
    matches!(
        kind,
        "pocket" | "rest_pocket" | "profile_outside" | "profile_inside"
    ) && ae_mm <= tdia * 0.25 + 1e-6
        && ap_mm >= tdia * 0.40 - 1e-6
}

fn deflection_band(deflection_um: f64, op_kind: &str) -> &'static str {
    let (warn_um, risk_um) = deflection_thresholds(op_kind);
    if deflection_um > risk_um {
        "risk"
    } else if deflection_um > warn_um {
        "caution"
    } else {
        "optimal"
    }
}

fn synthesize_op_summary(
    speed: &ParamGauge,
    feed: &ParamGauge,
    doc: Option<&ParamGauge>,
    load_pct: f64,
    deflection_um: f64,
    op_kind: &str,
) -> (String, String) {
    let mut is_risk = false;
    let mut is_caution = false;
    let mut top_issue: Option<String> = None;

    for g in [Some(speed), Some(feed), doc].into_iter().flatten() {
        match g.status.as_str() {
            "risk" => {
                is_risk = true;
                if top_issue.is_none() {
                    top_issue = g.note.clone();
                }
            }
            "low" | "high" => {
                is_caution = true;
                if top_issue.is_none() {
                    top_issue = g.note.clone();
                }
            }
            _ => {}
        }
    }

    if load_pct > 90.0 {
        is_risk = true;
        top_issue.get_or_insert_with(|| format!("Spindle load {load_pct:.0}% exceeds 90% safe ceiling"));
    } else if load_pct > 70.0 {
        is_caution = true;
        top_issue.get_or_insert_with(|| format!("Elevated spindle load ({load_pct:.0}%) — watch thermal/torque headroom"));
    }

    let (warn_um, risk_um) = deflection_thresholds(op_kind);
    let is_facing = matches!(op_kind, "face" | "back_face");
    if deflection_um > risk_um {
        is_risk = true;
        top_issue.get_or_insert_with(|| {
            if is_facing {
                format!("Unsupported face deflection {deflection_um:.0} µm (> {risk_um:.0} µm) — face chatter risk")
            } else {
                format!("Predicted deflection {deflection_um:.0} µm (> {risk_um:.0} µm) — chatter & taper risk")
            }
        });
    } else if deflection_um > warn_um {
        is_caution = true;
        top_issue.get_or_insert_with(|| {
            if is_facing {
                format!("Moderate face deflection ({deflection_um:.0} µm) — consider lighter facing pass")
            } else {
                format!("Moderate deflection ({deflection_um:.0} µm) — consider lighter pass or support")
            }
        });
    }

    let status = if is_risk {
        "risk"
    } else if is_caution {
        "caution"
    } else {
        "optimal"
    }
    .to_string();

    let note = top_issue.unwrap_or_else(|| "All parameters inside optimal window".to_string());
    (status, note)
}

/// Resolve the owning stage name (`"1A"`, `"1B"`, ...) for an operation inside a multi-stage setup.
/// Always returns `None` on single-stage setups (`stage_names.len() < 2`).
fn resolve_op_stage_name(
    stage_names: &[String],
    step_title: &str,
    op: &ExpandedOp,
) -> Option<String> {
    if stage_names.len() < 2 {
        return None;
    }
    if let Some(q) = op.fields.get("_ms_stage_index").and_then(EvalVal::as_qty) {
        let idx = q.value.round() as usize;
        if let Some(name) = stage_names.get(idx) {
            return Some(name.clone());
        }
    }
    if let Some(rest) = step_title.strip_prefix('[') {
        if let Some(end) = rest.find(']') {
            let tag = rest[..end].trim();
            let candidate = tag.split(" - ").next().unwrap_or(tag).trim();
            if let Some(matched) = stage_names.iter().find(|s| s.as_str() == candidate) {
                return Some(matched.clone());
            }
        }
    }
    None
}

/// Build a concise 1-line inline `status_reason` for collapsed Load & Health cards whenever
/// `overall_status` is `"caution"` or `"risk"` (`None` when `"optimal"`).
#[allow(clippy::too_many_arguments)]
fn build_status_reason(
    overall_status: &str,
    summary_note: &str,
    op_kind: &str,
    is_solid_endmill_facing: bool,
    mat_name: &str,
    speed: &ParamGauge,
    feed: &ParamGauge,
    doc: Option<&ParamGauge>,
    power_load_pct: f64,
    torque_load_pct: Option<f64>,
    torque_status: Option<&str>,
    deflection_um: f64,
    deflection_status: &str,
    drill_torsion_pct: Option<f64>,
    drill_torsion_status: Option<&str>,
) -> Option<String> {
    if overall_status == "optimal" {
        return None;
    }
    let want_risk = overall_status == "risk";

    // Pass 1 (when overall_status == "risk"): pick the actual risk trigger first.
    // Pass 2: pick the primary caution trigger.
    let target_levels: &[bool] = if want_risk { &[true, false] } else { &[false] };
    for &only_risk in target_levels {
        if let (Some(tpct), Some(tst)) = (torque_load_pct, torque_status) {
            if only_risk && tst == "risk" {
                return Some(format!("Spindle torque {tpct:.0}% exceeds limit"));
            }
            if !only_risk && tst == "caution" {
                return Some(format!("High spindle torque {tpct:.0}%"));
            }
        }
        if only_risk && power_load_pct > 90.0 {
            return Some(format!("Spindle load {power_load_pct:.0}% exceeds limit"));
        }
        if !only_risk && power_load_pct > 70.0 {
            return Some(format!("High spindle load {power_load_pct:.0}%"));
        }
        if let (Some(dpct), Some(dst)) = (drill_torsion_pct, drill_torsion_status) {
            if (only_risk && dst == "risk") || (!only_risk && dst == "caution") {
                return Some(format!("Drill torsion {dpct:.0}% of yield"));
            }
        }
        if only_risk && deflection_status == "risk" {
            return Some(format!("High deflection {deflection_um:.0} µm"));
        }
        if !only_risk && deflection_status == "caution" {
            return Some(format!("Moderate deflection {deflection_um:.0} µm"));
        }
        if let Some(dg) = doc {
            let matches_level = if only_risk {
                dg.status == "risk"
            } else {
                matches!(dg.status.as_str(), "low" | "high" | "risk")
            };
            if matches_level {
                if dg.label == "Peck Depth" {
                    return Some(if dg.status == "low" {
                        format!("Shallow peck {:.2}mm in {mat_name}", dg.prog_value)
                    } else {
                        format!("Deep peck {:.2}mm in {mat_name}", dg.prog_value)
                    });
                }
                if is_solid_endmill_facing && dg.status == "low" {
                    return Some(format!("Shallow skim {:.2}mm in {mat_name}", dg.prog_value));
                }
                if op_kind == "face_mill" && dg.status == "low" {
                    return Some(format!("Shallow facing DOC {:.2}mm in {mat_name}", dg.prog_value));
                }
                return Some(if dg.status == "low" {
                    format!("Shallow DOC {:.2}mm in {mat_name}", dg.prog_value)
                } else {
                    format!("Heavy DOC {:.2}mm in {mat_name}", dg.prog_value)
                });
            }
        }
        let speed_match = if only_risk {
            speed.status == "risk"
        } else {
            matches!(speed.status.as_str(), "low" | "high" | "risk")
        };
        if speed_match {
            let dir = if speed.status == "low" { "Low" } else { "High" };
            if let Some(vc) = speed.actual_vc_m_min {
                return Some(format!("{dir} cutting speed {vc:.0} m/min"));
            }
            return Some(format!("{dir} speed {:.0} {}", speed.prog_value, speed.prog_unit));
        }
        let feed_match = if only_risk {
            feed.status == "risk"
        } else {
            matches!(feed.status.as_str(), "low" | "high" | "risk")
        };
        if feed_match {
            let dir = if feed.status == "low" { "Low" } else { "High" };
            if let Some(fz) = feed.actual_fz_mm_tooth {
                return Some(format!("{dir} chip load {fz:.3} mm/t"));
            }
            return Some(format!("{dir} feed {:.2} {}", feed.prog_value, feed.prog_unit));
        }
    }

    let concise = summary_note
        .split(" — ")
        .next()
        .unwrap_or(summary_note)
        .trim();
    if concise.is_empty() {
        Some(if want_risk { "Parameter risk".into() } else { "Parameter caution".into() })
    } else {
        Some(concise.to_string())
    }
}

fn classify_is_milling_op(flavor: &str, op_kind: &str, tool: Option<&HashMap<String, EvalVal>>) -> bool {
    match flavor {
        "mill_3axis" | "mill_5axis" => true,
        "lathe" => false,
        "mill_turn" => {
            let turning_ops = matches!(
                op_kind,
                "face" | "back_face" | "turn_rough" | "turn_finish" | "bore_rough" | "bore_finish"
                    | "groove" | "part_off" | "thread" | "center_drill"
            );
            if turning_ops {
                return false;
            }
            if matches!(op_kind, "drill" | "ream" | "tap") {
                // Live tool if tool specifies live_tool or milling type, otherwise centerline turning drill
                let live = tool
                    .and_then(|t| t.get("live_tool"))
                    .and_then(EvalVal::as_bool)
                    .unwrap_or(false);
                return live;
            }
            true
        }
        _ => false,
    }
}

pub(crate) fn is_udrill_type(tool_type: &str) -> bool {
    matches!(tool_type, "u_drill" | "indexable_drill")
}

pub(crate) fn tool_is_udrill(tool: &HashMap<String, EvalVal>) -> bool {
    tool.get("type")
        .and_then(EvalVal::as_str)
        .is_some_and(is_udrill_type)
}

pub(crate) fn udrill_vc_window_for(material: &str, ld_ratio: f64) -> (f64, f64) {
    let mech = turning_geom::material_mechanics(material);
    let fam = MaterialFamily::from_mechanics_name(mech.name);
    fam.udrill_vc_window(ld_ratio)
}

pub(crate) fn udrill_fpr_window_for(material: &str, tdia_mm: f64, ld_ratio: f64) -> (f64, f64) {
    let mech = turning_geom::material_mechanics(material);
    let fam = MaterialFamily::from_mechanics_name(mech.name);
    fam.udrill_fpr_window(tdia_mm, ld_ratio)
}

pub(crate) fn tool_substrate_class(tool: &HashMap<String, EvalVal>) -> &'static str {
    if let Some(m) = tool.get("material").and_then(EvalVal::as_str) {
        let ml = m.to_ascii_lowercase();
        if ml.contains("hss_co")
            || ml.contains("hss-co")
            || ml.contains("hssco")
            || ml.contains("cobalt")
            || ml.contains("m35")
            || ml.contains("m42")
        {
            return "hss_co";
        }
        if ml.contains("hss_oxide")
            || ml.contains("hss-oxide")
            || ml.contains("steam_oxide")
            || ml.contains("black_oxide")
            || ml.contains("hss_black")
            || ml.contains("coated_hss")
            || ml.contains("hss_tin")
            || ml.contains("hss_tiain")
        {
            return "hss_oxide";
        }
        if ml == "hss"
            || ml == "high_speed_steel"
            || ml == "m2"
            || ml.contains("hss_m2")
            || ml.contains("m2_hss")
            || ml.contains("hss_bright")
            || ml.contains("hss")
        {
            return "hss";
        }
        if ml.contains("cbn") || ml.contains("ceramic") || ml.contains("pcd") {
            return "superhard";
        }
        if ml.contains("indexable") {
            return "indexable_carbide";
        }
        if ml.contains("coated") {
            return "coated_carbide";
        }
        if ml.contains("carbide") {
            return "carbide";
        }
    }
    match tool.get("type").and_then(EvalVal::as_str) {
        Some("center_drill" | "rigid_tap" | "tap") => "hss_co",
        Some("face_mill" | "indexable_drill" | "u_drill") => "indexable_carbide",
        _ => "carbide",
    }
}

pub(crate) fn is_tsc_coolant(op: &ExpandedOp, tool: Option<&HashMap<String, EvalVal>>) -> bool {
    let op_tsc = op
        .fields
        .get("coolant")
        .and_then(EvalVal::as_str)
        .is_some_and(|c| matches!(c, "tsc" | "through_spindle"));
    let tool_tsc = tool
        .and_then(|t| t.get("coolant_type"))
        .and_then(EvalVal::as_str)
        .is_some_and(|c| matches!(c, "tsc" | "through_spindle"));
    op_tsc || tool_tsc
}

pub(crate) fn mill_vc_window_for(
    material: &str,
    op_kind: &str,
    tool: Option<&HashMap<String, EvalVal>>,
    is_tsc: bool,
) -> (f64, f64) {
    let mech = turning_geom::material_mechanics(material);
    let fam = MaterialFamily::from_mechanics_name(mech.name);
    if tool.is_some_and(tool_is_udrill)
        && matches!(op_kind, "drill" | "cross_drill" | "axial_drill")
    {
        return fam.udrill_vc_window(2.0);
    }
    let sub = tool.map(tool_substrate_class).unwrap_or("carbide");
    fam.mill_vc_window(op_kind, sub, is_tsc)
}

pub(crate) fn mill_peck_window_for(
    material: &str,
    tdia_mm: f64,
    tool: Option<&HashMap<String, EvalVal>>,
    is_tsc: bool,
) -> (f64, f64) {
    let mech = turning_geom::material_mechanics(material);
    let fam = MaterialFamily::from_mechanics_name(mech.name);
    let sub = tool.map(tool_substrate_class).unwrap_or("carbide");
    let is_gummy_mild = turning_geom::is_low_carbon_gummy_steel(material);
    fam.mill_peck_window(tdia_mm, sub, is_tsc, is_gummy_mild)
}

/// Plain uncoated (`hss`) / steam-oxide (`hss_oxide`) M2 HSS twist-drill feed-per-rev limits
/// `(opt_min, opt_max, low_floor, high_warn, risk_ceil)` in austenitic Stainless Steel.
/// Keeps the shop-floor verified fixed `0.08–0.11` band (`0.075 / 0.12 / 0.14` limits) for
/// Ø6–10.5mm drills and scales smoothly below 6mm and above 10.5mm.
pub(crate) fn plain_hss_stainless_drill_fpr_limits(tdia_mm: f64) -> (f64, f64, f64, f64, f64) {
    let d = tdia_mm.max(1.0);
    let scale = if d < 6.0 {
        (d / 6.0).clamp(0.35, 1.0)
    } else if d > 10.5 {
        (d / 10.5).powf(0.65).clamp(1.0, 1.8)
    } else {
        1.0
    };
    (
        (0.080 * scale * 1000.0).round() / 1000.0,
        (0.110 * scale * 1000.0).round() / 1000.0,
        (0.075 * scale * 1000.0).round() / 1000.0,
        (0.120 * scale * 1000.0).round() / 1000.0,
        (0.140 * scale * 1000.0).round() / 1000.0,
    )
}

pub(crate) fn mill_hole_fpr_window_for(
    material: &str,
    op_kind: &str,
    tdia_mm: f64,
    tool: Option<&HashMap<String, EvalVal>>,
) -> (f64, f64) {
    let mech = turning_geom::material_mechanics(material);
    let fam = MaterialFamily::from_mechanics_name(mech.name);
    if tool.is_some_and(tool_is_udrill)
        && matches!(op_kind, "drill" | "cross_drill" | "axial_drill")
    {
        return fam.udrill_fpr_window(tdia_mm, 2.0);
    }
    let sub = tool.map(tool_substrate_class).unwrap_or("carbide");
    let is_gummy_mild = turning_geom::is_low_carbon_gummy_steel(material);
    fam.mill_hole_fpr_window(op_kind, tdia_mm, sub, is_gummy_mild)
}

pub(crate) fn mill_ap_window_for(
    material: &str,
    op_kind: &str,
    tdia_mm: f64,
) -> (f64, f64) {
    let mech = turning_geom::material_mechanics(material);
    let fam = MaterialFamily::from_mechanics_name(mech.name);
    fam.mill_ap_window(op_kind, tdia_mm)
}

pub(crate) fn lathe_vc_window_for(
    material: &str,
    op_kind: &str,
    tool: Option<&HashMap<String, EvalVal>>,
) -> (f64, f64) {
    let mech = turning_geom::material_mechanics(material);
    let fam = MaterialFamily::from_mechanics_name(mech.name);
    if tool.is_some_and(tool_is_udrill)
        && matches!(op_kind, "drill" | "bore_rough" | "bore_finish")
    {
        return fam.udrill_vc_window(2.0);
    }
    let is_hss = tool.is_some_and(tool_is_hss);
    let mut win = fam.lathe_vc_window(op_kind, is_hss);
    if !is_hss {
        if let Some(t) = tool {
            let sub = tool_substrate_class(t);
            if sub == "superhard"
                && matches!(
                    op_kind,
                    "face" | "back_face" | "turn_rough" | "turn_finish" | "bore_rough" | "bore_finish"
                )
            {
                win = (win.0 * 1.25, win.1 * 1.40);
            }
        }
    }
    win
}

pub(crate) fn lathe_feed_window_for(
    material: &str,
    op_kind: &str,
    tool_dia_mm: f64,
) -> (f64, f64) {
    let mech = turning_geom::material_mechanics(material);
    let fam = MaterialFamily::from_mechanics_name(mech.name);
    fam.lathe_feed_window(op_kind, tool_dia_mm)
}

pub(crate) fn lathe_doc_window_for(
    material: &str,
    op_kind: &str,
    nose_rad_mm: f64,
) -> (f64, f64) {
    let mech = turning_geom::material_mechanics(material);
    let fam = MaterialFamily::from_mechanics_name(mech.name);
    fam.lathe_doc_window(op_kind, nose_rad_mm)
}

/// Computes `(effective_pass_ae_mm, raw_corner_overhang_mm)` for `profile_outside` against raw stock.
/// Detect whether a `pocket` will be cleared with center-out low-engagement trochoidal
/// peeling in `compiler_mill3` (matching its exact geometric & material eligibility criteria),
/// returning the true peak radial peel engagement `ae` in mm.
#[allow(dead_code)]
pub(crate) fn pocket_trochoidal_peel_ae_mm(
    prog: &ExpandedProgram,
    op: &ExpandedOp,
    tdia: f64,
) -> Option<f64> {
    if op.kind != "pocket" || tdia <= 0.5 {
        return None;
    }
    let has_islands = match op.fields.get("islands") {
        Some(EvalVal::List(l)) => !l.is_empty(),
        Some(_) => true,
        None => false,
    };
    if has_islands {
        return None;
    }
    if !turning_geom::material_cutting_envelope(&prog.material).work_hardening {
        return None;
    }
    let det = op.transform.a * op.transform.d - op.transform.b * op.transform.c;
    if (det.abs() - 1.0).abs() >= 0.02 {
        return None;
    }
    let bname = op.fields.get("boundary").and_then(EvalVal::as_str)?;
    let cont = prog.contours.get(bname)?;
    let leave_w = q_val(op.fields.get("leave_wall"), &[Dimension::Length]).unwrap_or(0.0);
    let eff_inset = tdia * 0.5 + leave_w;

    let eligible = cont.items.iter().rev().any(|it| match it.kind.as_str() {
        "rect" => {
            let Some(EvalVal::Tuple(sz)) = it.fields.get("size") else {
                return false;
            };
            if sz.len() < 2 {
                return false;
            }
            let w = sz[0].as_qty().map(|q| q.value).unwrap_or(0.0);
            let h = sz[1].as_qty().map(|q| q.value).unwrap_or(0.0);
            let (hx, hy) = (w * 0.5, h * 0.5);
            let short_h = hx.min(hy);
            let long_h = hx.max(hy);
            let cr = q_val(it.fields.get("corner_rad"), &[Dimension::Length])
                .unwrap_or(0.0)
                .clamp(0.0, short_h);
            let r_peel = short_h - eff_inset;
            let half_c = (long_h - short_h).max(0.0);
            cr >= short_h * 0.85
                && short_h * 2.0 <= tdia * 3.0
                && long_h >= short_h * 2.0
                && r_peel >= 0.4
                && half_c > 0.5
        }
        "polygon" => {
            let p1 = match it.fields.get("from") {
                Some(EvalVal::Tuple(t)) if t.len() >= 2 => (
                    t[0].as_qty().map(|q| q.value).unwrap_or(0.0),
                    t[1].as_qty().map(|q| q.value).unwrap_or(0.0),
                ),
                _ => return false,
            };
            let p2 = match it.fields.get("to") {
                Some(EvalVal::Tuple(t)) if t.len() >= 2 => (
                    t[0].as_qty().map(|q| q.value).unwrap_or(0.0),
                    t[1].as_qty().map(|q| q.value).unwrap_or(0.0),
                ),
                _ => return false,
            };
            let Some(width) = q_val(it.fields.get("width"), &[Dimension::Length]) else {
                return false;
            };
            let rad = width * 0.5;
            let len = (p2.0 - p1.0).hypot(p2.1 - p1.1);
            let r_peel = rad - eff_inset;
            width <= tdia * 3.0 && len >= width && r_peel >= 0.4 && len > 1.0
        }
        _ => false,
    });
    if !eligible {
        return None;
    }
    let step_over_mm = match op.fields.get("step_over").and_then(EvalVal::as_qty) {
        Some(q) if q.dimension == Dimension::Percent => (tdia * q.value.clamp(10.0, 90.0) / 100.0).max(0.1),
        Some(q) if q.dimension == Dimension::Length => q.value.max(0.1),
        _ => (tdia * 0.50).max(0.1),
    };
    Some(step_over_mm.min(tdia * 0.25).max(0.1))
}

/// Resolve the actual radial finishing stock remaining on an internal contour (`profile_inside`)
/// when a prior `pocket`, `rest_pocket`, `profile_inside`, or concentric `drill` in the same setup
/// already cleared the interior to at least the same Z bottom.
pub(crate) fn prior_internal_rough_ae_mm(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    op: &ExpandedOp,
) -> Option<f64> {
    if op.kind != "profile_inside" {
        return None;
    }
    let cname = op.fields.get("contour").and_then(EvalVal::as_str)?;
    let op_z_bot = q_val(op.fields.get("z_bottom"), &[Dimension::Length]);
    let cur_leave_w = q_val(op.fields.get("leave_wall"), &[Dimension::Length]).unwrap_or(0.0);

    // Optional circle geometry for matching prior concentric pilot drills
    let circle_geom: Option<((f64, f64), f64)> = prog.contours.get(cname).and_then(|c| {
        c.items.iter().rev().find_map(|it| {
            if it.kind != "circle" {
                return None;
            }
            let (cx, cy) = match it.fields.get("center") {
                Some(EvalVal::Tuple(t)) if t.len() >= 2 => (
                    t[0].as_qty().map(|q| q.value).unwrap_or(0.0),
                    t[1].as_qty().map(|q| q.value).unwrap_or(0.0),
                ),
                _ => (0.0, 0.0),
            };
            let dia = q_val(it.fields.get("dia"), &[Dimension::Length, Dimension::Diameter])
                .or_else(|| q_val(it.fields.get("rad"), &[Dimension::Length]).map(|r| r * 2.0))?;
            Some((op.transform.apply_xy(cx, cy), dia))
        })
    });

    let mut remaining_wall: Option<f64> = None;
    'scan: for st in &setup.steps {
        for cand in &st.ops {
            if std::ptr::eq(cand, op) {
                break 'scan;
            }
            let z_covers = |cand_bot: Option<f64>| -> bool {
                match (cand_bot, op_z_bot) {
                    (Some(cb), Some(ob)) => cb <= ob + 0.5,
                    _ => true,
                }
            };
            if matches!(cand.kind.as_str(), "pocket" | "rest_pocket")
                && cand.fields.get("boundary").and_then(EvalVal::as_str) == Some(cname)
                && z_covers(q_val(cand.fields.get("z_bottom"), &[Dimension::Length]))
            {
                let pw = q_val(cand.fields.get("leave_wall"), &[Dimension::Length]).unwrap_or(0.0);
                remaining_wall = Some(pw);
            } else if cand.kind == "profile_inside"
                && cand.fields.get("contour").and_then(EvalVal::as_str) == Some(cname)
                && z_covers(q_val(cand.fields.get("z_bottom"), &[Dimension::Length]))
            {
                let pw = q_val(cand.fields.get("leave_wall"), &[Dimension::Length]).unwrap_or(0.0);
                remaining_wall = Some(pw);
            } else if cand.kind == "drill" {
                if let Some(((ccx, ccy), cdia)) = circle_geom {
                    let cz_top = q_val(cand.fields.get("z_top"), &[Dimension::Length]).unwrap_or(0.0);
                    let cdepth = q_val(cand.fields.get("depth"), &[Dimension::Length]).unwrap_or(0.0);
                    if z_covers(Some(cz_top - cdepth)) {
                        let d_tool = cand
                            .fields
                            .get("tool")
                            .and_then(EvalVal::as_str)
                            .and_then(|tn| prog.tools.get(tn));
                        let ddia = d_tool
                            .and_then(|t| q_val(t.get("dia"), &[Dimension::Length, Dimension::Diameter]))
                            .unwrap_or(0.0);
                        if ddia > 0.1 && ddia < cdia {
                            let matched_pt = crate::validator::resolve_op_points(cand, prog)
                                .into_iter()
                                .any(|(wx, wy)| (wx - ccx).hypot(wy - ccy) <= 0.15);
                            if matched_pt {
                                let rem = ((cdia - ddia) * 0.5).max(0.05);
                                remaining_wall = Some(remaining_wall.map_or(rem, |p| p.min(rem)));
                            }
                        }
                    }
                }
            }
        }
    }

    remaining_wall.map(|pw| (pw - cur_leave_w).max(0.05))
}

pub(crate) fn profile_outside_radial_engagement_mm(
    prog: &ExpandedProgram,
    op: &ExpandedOp,
    tdia: f64,
    tool: Option<&HashMap<String, EvalVal>>,
) -> (f64, f64) {
    let leave_w = q_val(op.fields.get("leave_wall"), &[Dimension::Length]).unwrap_or(0.0);
    let stock_xy = match prog.stock.get("size") {
        Some(EvalVal::Tuple(t)) if t.len() >= 2 => {
            let sx = t[0].as_qty().map(|q| q.value).unwrap_or(0.0);
            let sy = t[1].as_qty().map(|q| q.value).unwrap_or(0.0);
            if sx > 0.1 && sy > 0.1 { Some((sx, sy)) } else { None }
        }
        _ => None,
    };
    let cont = op
        .fields
        .get("contour")
        .and_then(EvalVal::as_str)
        .and_then(|n| prog.contours.get(n));
    let mut raw_max_over = 0.0f64;
    if let (Some((sx, sy)), Some(c)) = (stock_xy, cont) {
        for it in &c.items {
            if it.kind == "rect" {
                if let Some(EvalVal::Tuple(sz)) = it.fields.get("size") {
                    if sz.len() >= 2 {
                        let w = sz[0].as_qty().map(|q| q.value).unwrap_or(0.0);
                        let h = sz[1].as_qty().map(|q| q.value).unwrap_or(0.0);
                        if w >= sx * 0.5 || h >= sy * 0.5 {
                            let cr = q_val(it.fields.get("corner_rad"), &[Dimension::Length]).unwrap_or(0.0).max(0.0);
                            let over_x = (sx * 0.5 - (w * 0.5 + leave_w)).max(0.0);
                            let over_y = (sy * 0.5 - (h * 0.5 + leave_w)).max(0.0);
                            let corner_over = if cr > 0.0 {
                                let dx_c = (sx * 0.5 - (w * 0.5 - cr)).max(0.0);
                                let dy_c = (sy * 0.5 - (h * 0.5 - cr)).max(0.0);
                                (dx_c.hypot(dy_c) - (cr + leave_w)).max(0.0)
                            } else {
                                0.0
                            };
                            raw_max_over = over_x.max(over_y).max(corner_over);
                        }
                    }
                }
            }
        }
    }
    if leave_w > 0.05 && raw_max_over > 0.25 {
        let mech = turning_geom::material_mechanics(&prog.material);
        let ml = mech.name.to_ascii_lowercase();
        let default_frac = if ml.contains("stainless") || ml.contains("titanium") {
            0.25
        } else if ml.contains("steel") || ml.contains("iron") {
            0.35
        } else {
            0.45
        };
        let tool_frac = tool
            .and_then(|t| t.get("max_step_over"))
            .and_then(EvalVal::as_qty)
            .map(|q| {
                if q.dimension == Dimension::Percent {
                    (q.value / 100.0).clamp(0.10, 0.80)
                } else {
                    (q.value / tdia.max(0.5)).clamp(0.10, 0.80)
                }
            });
        let step_cap = if let Some(q) = op.fields.get("step_over").and_then(EvalVal::as_qty) {
            if q.dimension == Dimension::Percent {
                (tdia * (q.value / 100.0)).max(0.25)
            } else {
                q.value.max(0.25)
            }
        } else {
            (tdia * tool_frac.map_or(default_frac, |tf| tf.min(default_frac))).max(0.5)
        };
        (raw_max_over.min(step_cap), raw_max_over)
    } else {
        let fin_ae = if leave_w > 0.05 { leave_w } else { (tdia * 0.08).clamp(0.25, 1.0) };
        (fin_ae, raw_max_over)
    }
}

/// Detect if a prior `drill` operation in the same setup already drilled a smaller
/// concentric pilot hole at any hole coordinate of `op` (used to flag outer-corner heat
/// when enlarging piloted holes with plain HSS in stainless steel — Issue #43).
pub(crate) fn prior_pilot_drill_dia_mm(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    op: &ExpandedOp,
    tdia: f64,
) -> Option<f64> {
    if op.kind != "drill" || tdia <= 1.0 {
        return None;
    }
    let my_pts = crate::validator::resolve_op_points(op, prog);
    if my_pts.is_empty() {
        return None;
    }
    let mut best_pilot: Option<f64> = None;
    'scan: for st in &setup.steps {
        for cand in &st.ops {
            if std::ptr::eq(cand, op) {
                break 'scan;
            }
            if cand.kind != "drill" {
                continue;
            }
            let pdepth = q_val(cand.fields.get("depth"), &[Dimension::Length]).unwrap_or(0.0);
            if pdepth < tdia * 0.75 {
                continue;
            }
            let pdia = cand
                .fields
                .get("tool")
                .and_then(EvalVal::as_str)
                .and_then(|tn| prog.tools.get(tn))
                .and_then(|t| q_val(t.get("dia"), &[Dimension::Length, Dimension::Diameter]))
                .unwrap_or(0.0);
            if pdia < tdia * 0.30 || pdia >= tdia - 0.4 {
                continue;
            }
            let cand_pts = crate::validator::resolve_op_points(cand, prog);
            let overlaps = cand_pts.iter().any(|&(px, py)| {
                my_pts
                    .iter()
                    .any(|&(mx, my)| (px - mx).hypot(py - my) <= 0.15)
            });
            if overlaps {
                best_pilot = Some(best_pilot.map_or(pdia, |b| b.max(pdia)));
            }
        }
    }
    best_pilot
}

/// Returns true when every hole coordinate of `op` was already preceded by a `spot_drill`
/// or a smaller pilot `drill` earlier in `setup`.
pub(crate) fn has_prior_spot_or_pilot_drill(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    op: &ExpandedOp,
    tdia: f64,
) -> bool {
    let my_pts = crate::validator::resolve_op_points(op, prog);
    if my_pts.is_empty() {
        return true;
    }
    let mut covered = vec![false; my_pts.len()];
    'scan: for st in &setup.steps {
        for cand in &st.ops {
            if std::ptr::eq(cand, op) {
                break 'scan;
            }
            let qualifies = match cand.kind.as_str() {
                "spot_drill" | "center_drill" => true,
                "drill" => {
                    let cand_tool = cand
                        .fields
                        .get("tool")
                        .and_then(EvalVal::as_str)
                        .and_then(|tn| prog.tools.get(tn));
                    let is_spot_tool = cand_tool
                        .and_then(|t| t.get("type"))
                        .and_then(EvalVal::as_str)
                        .is_some_and(|tt| matches!(tt, "spot_drill" | "center_drill" | "chamfer_mill"));
                    let pdia = cand_tool
                        .and_then(|t| q_val(t.get("dia"), &[Dimension::Length, Dimension::Diameter]))
                        .unwrap_or(0.0);
                    is_spot_tool || (pdia > 0.5 && pdia < tdia - 0.3)
                }
                _ => false,
            };
            if !qualifies {
                continue;
            }
            let cpts = crate::validator::resolve_op_points(cand, prog);
            for (i, &(mx, my)) in my_pts.iter().enumerate() {
                if !covered[i]
                    && cpts
                        .iter()
                        .any(|&(px, py)| (px - mx).hypot(py - my) <= 0.25)
                {
                    covered[i] = true;
                }
            }
            if covered.iter().all(|&c| c) {
                return true;
            }
        }
    }
    covered.iter().all(|&c| c)
}

#[allow(dead_code)]
fn tool_is_hss(tool: &HashMap<String, EvalVal>) -> bool {
    matches!(tool_substrate_class(tool), "hss" | "hss_oxide" | "hss_co")
}

fn summarize_tool(name: &str, tool: Option<&HashMap<String, EvalVal>>) -> String {
    let Some(t) = tool else {
        return name.to_string();
    };
    let ttype = t.get("type").and_then(EvalVal::as_str).unwrap_or("tool");
    if let Some(ins) = t.get("insert").and_then(EvalVal::as_str) {
        if let Some(nr) = q_val(t.get("nose_rad"), &[Dimension::Length]) {
            return format!("{name} ({ins}, R{nr:.1})");
        }
        return format!("{name} ({ins})");
    }
    if let Some(spec) = t.get("spec").and_then(EvalVal::as_str) {
        return format!("{name} ({spec})");
    }
    if let Some(dia) = q_val(t.get("dia"), &[Dimension::Diameter, Dimension::Length]) {
        if let Some(fl) = t.get("flutes").and_then(EvalVal::as_qty).map(|q| q.value as usize) {
            return format!("{name} (Ø{dia:.1}mm {fl}FL)");
        }
        return format!("{name} (Ø{dia:.2}mm {ttype})");
    }
    if let Some(w) = q_val(t.get("width"), &[Dimension::Length]) {
        return format!("{name} ({w:.1}mm blade)");
    }
    format!("{name} ({ttype})")
}

fn infer_profile_avg_dia(prog: &ExpandedProgram, op: &ExpandedOp) -> Option<f64> {
    let pname = op.fields.get("profile").and_then(EvalVal::as_str)?;
    let prof = prog.profiles.get(pname)?;
    let dias: Vec<f64> = prof
        .segments
        .iter()
        .map(|s| s.dia_mm)
        .filter(|&d| d > 1.0)
        .collect();
    if dias.is_empty() {
        return None;
    }
    Some(dias.iter().sum::<f64>() / dias.len() as f64)
}

/// Live workpiece OD at axial station `z_mm` given which OD profiles have actually been turned so far.
/// Before any OD turning runs (e.g. initial `face`), returns full unmachined `ctx.stock_dia`
/// (which is `across_corners` for `hex_bar`, matching cutting-speed / RPM reference at corners).
fn infer_live_od_at_z(prog: &ExpandedProgram, ctx: &LatheSetupContext, z_mm: f64) -> f64 {
    infer_live_od_with_raw_cap(prog, ctx, z_mm, ctx.stock_dia)
}

/// Live bending-stiffness equivalent OD at axial station `z_mm`.
/// On untouched `hex_bar` sections (e.g. initial facing or unturned hex head), returns
/// `ctx.stock_stiffness_dia` (`D_eq ≈ 1.0521 * AF`) rather than the corner circle `across_corners`.
fn infer_live_stiffness_od_at_z(prog: &ExpandedProgram, ctx: &LatheSetupContext, z_mm: f64) -> f64 {
    infer_live_od_with_raw_cap(prog, ctx, z_mm, ctx.stock_stiffness_dia)
}

fn infer_live_od_with_raw_cap(
    prog: &ExpandedProgram,
    ctx: &LatheSetupContext,
    z_mm: f64,
    raw_cap_dia: f64,
) -> f64 {
    if ctx.turned_od_profiles.is_empty() {
        return raw_cap_dia;
    }
    let mut exact_min: Option<f64> = None;
    let mut nearest: Option<(f64, f64)> = None; // (dist, dia)
    for pname in &ctx.turned_od_profiles {
        let Some(prof) = prog.profiles.get(pname) else {
            continue;
        };
        if prof.side != "od" {
            continue;
        }
        for w in prof.segments.windows(2) {
            let (z0, z1) = (w[0].z_mm, w[1].z_mm);
            let lo = z0.min(z1);
            let hi = z0.max(z1);
            let d = w[0].dia_mm.max(w[1].dia_mm);
            if d <= 1.0 {
                continue;
            }
            if z_mm >= lo - 0.5 && z_mm <= hi + 0.5 {
                let d_clamped = d.min(raw_cap_dia);
                exact_min = Some(exact_min.map_or(d_clamped, |cur| cur.min(d_clamped)));
            } else {
                let dist = if z_mm < lo { lo - z_mm } else { z_mm - hi };
                if dist <= 5.0 && nearest.is_none_or(|(bd, _)| dist < bd) {
                    nearest = Some((dist, d.min(raw_cap_dia)));
                }
            }
        }
    }
    exact_min.or_else(|| nearest.map(|(_, d)| d)).unwrap_or(raw_cap_dia)
}

fn estimate_lathe_cut_len_mm(prog: &ExpandedProgram, op: &ExpandedOp, ctx: &LatheSetupContext) -> f64 {
    if let Some(depth) = q_val(op.fields.get("depth"), &[Dimension::Length]) {
        return depth.abs().max(2.0);
    }
    if let Some(pname) = op.fields.get("profile").and_then(EvalVal::as_str) {
        if let Some(prof) = prog.profiles.get(pname) {
            let zmin = prof.segments.iter().map(|s| s.z_mm).fold(f64::INFINITY, f64::min);
            let zmax = prof.segments.iter().map(|s| s.z_mm).fold(f64::NEG_INFINITY, f64::max);
            if zmin.is_finite() && zmax.is_finite() {
                return (zmax - zmin).abs().max(5.0);
            }
        }
    }
    match op.kind.as_str() {
        "face" | "back_face" | "part_off" => ctx.stock_dia * 0.5,
        _ => 25.0,
    }
}

fn parse_thread_spec(spec: Option<&str>) -> Option<(f64, f64)> {
    let s = spec?.trim();
    turning_geom::parse_thread_spec(s).map(|t| (t.major_dia_mm, t.pitch_mm))
}

fn gauge_scale(val: f64, opt_min: f64, opt_max: f64, floor: f64) -> (f64, f64) {
    let lo = (opt_min * 0.35).min(val * 0.8).max(floor);
    let hi = (opt_max * 1.65).max(val * 1.15).max(opt_max + 0.1);
    (lo, hi)
}

fn q_val(v: Option<&EvalVal>, dims: &[Dimension]) -> Option<f64> {
    let q = v?.as_qty()?;
    if dims.contains(&q.dimension) {
        Some(q.value)
    } else {
        None
    }
}

fn lerp(a: f64, b: f64, t: f64) -> f64 {
    a + (b - a) * t
}

fn round_rpm(v: f64) -> f64 {
    if v >= 2000.0 {
        (v / 50.0).round() * 50.0
    } else if v >= 300.0 {
        (v / 10.0).round() * 10.0
    } else {
        (v / 5.0).round() * 5.0
    }
    .max(50.0)
}

fn round_vc(v: f64) -> f64 {
    if v >= 40.0 {
        (v / 5.0).round() * 5.0
    } else {
        v.round()
    }
    .max(2.0)
}

fn round_feed_min(v: f64) -> f64 {
    if v >= 250.0 {
        (v / 10.0).round() * 10.0
    } else {
        (v / 5.0).round() * 5.0
    }
    .max(5.0)
}

fn round_fpr(v: f64) -> f64 {
    if v >= 0.15 {
        (v * 100.0).round() / 100.0
    } else {
        (v * 200.0).round() / 200.0
    }
    .max(0.01)
}

fn round_doc(v: f64) -> f64 {
    if v >= 1.5 {
        (v * 10.0).round() / 10.0
    } else {
        (v * 20.0).round() / 20.0
    }
    .max(0.1)
}

fn round1(v: f64) -> f64 {
    (v * 10.0).round() / 10.0
}

fn round2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

fn round3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

fn round4(v: f64) -> f64 {
    (v * 10000.0).round() / 10000.0
}
