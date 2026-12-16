//! Structured diagnostics and validation reports for ClearNC v1.

use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Severity {
    Error,
    Warning,
    Info,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct SourceSpan {
    pub line: usize,
    pub column: usize,
}

impl SourceSpan {
    pub const fn new(line: usize, column: usize) -> Self {
        Self { line, column }
    }
}

/// Geometric clearance angle callout rendered directly on a lathe insert clash overlay
/// (e.g. showing the 5° back-edge clearance arc between the horizontal cut line and insert edge).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DiagnosticAngleCue {
    /// Clash corner / vertex origin as `[rad_mm, z_mm]`.
    pub origin_rz: [f64; 2],
    /// Outer endpoint along the colliding insert edge as `[rad_mm, z_mm]`.
    pub edge_end_rz: [f64; 2],
    /// Horizontal reference endpoint (0° constant-radius line) as `[rad_mm, z_mm]`.
    pub ref_end_rz: [f64; 2],
    /// Available insert clearance angle (degrees, e.g. `5.0`).
    pub clearance_deg: f64,
    /// Required wall angle (degrees, e.g. `90.0`).
    pub wall_deg: f64,
    /// Estimated radial overlap depth into shoulder (mm).
    pub overlap_mm: f64,
    /// Short angle label (e.g. `"5° back clearance"`).
    pub label: String,
}

/// Optional 2D/3D spatial anchor + overlay geometry for visualizing a diagnostic
/// directly on the machined workpiece in ClearNC Studio (both 2D Section and 3D views).
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct DiagnosticLocation {
    /// Setup index (1-based) matching `SimulationResult.setups[].setup_index`; viewer falls back to matching `Diagnostic.setup` title.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub setup_index: Option<usize>,
    /// Workpiece coordinate (mm):
    /// - Lathe: `x` = radial_mm (half of diameter), `y` = 0.0, `z` = axial z_mm
    /// - Mill: `x`, `y`, `z` in workpiece datum mm
    pub x: f64,
    pub y: f64,
    pub z: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dia: Option<f64>,
    /// Semantic location kind (e.g. `"vise_grip"` for `CNC-SIM06` jaw-contact warnings).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub kind: Option<String>,
    /// Visual overlay style: `"pin"` | `"insert_wedge"` | `"holder_ring"` | `"tap_cone"` | `"zone_ring"` | `"vise_grip"`
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub overlay_kind: Option<String>,
    /// Concise pin callout label (e.g. `"CNC-L15 · Insert clash (4.5mm)"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub short_label: Option<String>,
    /// Optional 2D insert-wedge polygon in `[rad_mm, z_mm]` pairs for lathe `insert_wedge` overlays.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wedge_rz: Option<Vec<[f64; 2]>>,
    /// Optional commanded profile polyline `[rad_mm, z_mm]` around the clash corner so the user sees the exact requested wall.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub profile_rz: Option<Vec<[f64; 2]>>,
    /// Optional clearance angle callout rendered right on the insert edge.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub angle_cue: Option<DiagnosticAngleCue>,
    /// Optional radius (mm) for milling `holder_ring` / `tap_cone` / `zone_ring` overlays.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub radius_mm: Option<f64>,
    /// Optional axial/vertical span `[z_lo, z_hi]` (mm) for clash zones, cones, or vise-jaw bands.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub z_span: Option<[f64; 2]>,
    /// Nominal vise-jaw vertical height above parallels/stock bottom (mm) for `kind: "vise_grip"`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub jaw_height_mm: Option<f64>,
    /// Solid engaged workpiece height touching the jaw face (mm) for `kind: "vise_grip"`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub solid_grip_mm: Option<f64>,
    /// Percentage of the jaw face contacting solid stock (`0..100`) for `kind: "vise_grip"`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub contact_pct: Option<f64>,
}

/// Classify a `Severity::Warning` diagnostic into a shop-floor risk tier:
/// - `"high"`: physical safety, workholding grip/clamp, clearance, collision, overload, or chatter/deflection hazards
/// - `"advisory"`: process optimization, allowance, tool-life, or parameter advisories
pub fn classify_warning_risk_tier(code: &str, rule: &str) -> &'static str {
    if matches!(
        rule,
        "mill_vise_shallow_grip_overhang"
            | "mill_spindle_overload"
            | "mill_coupled_load_excessive"
            | "mill_chatter_deflection"
            | "lathe_insufficient_chuck_grip"
            | "lathe_chatter_deflection_risk"
            | "lathe_tailstock_unretracted"
            | "tap_tight_bottom_clearance"
            | "mill_shank_rubbing_warning"
            | "mill_non_jaw_side_parallels_clearance"
            | "sim_insufficient_vise_grip"
            | "sim_unplanned_engagement_spike"
            | "clamp_over_unsupported_air"
            | "workpiece_overhang_chatter"
            | "mill_sibling_boss_clearance"
    ) {
        return "high";
    }
    match code {
        // Simulation safety / workholding / collision / engagement spike warnings
        "CNC-SIM01" | "CNC-SIM02" | "CNC-SIM03" | "CNC-SIM04" | "CNC-SIM05" | "CNC-SIM06"
        // Milling physical safety, clearance, holder/shank, workholding bite/overhang
        | "CNC-M03" | "CNC-M04" | "CNC-M05" | "CNC-M07" | "CNC-M09" | "CNC-M11" | "CNC-M12"
        | "CNC-M21" | "CNC-M22"
        // Lathe physical safety, chuck grip, deflection, tailstock, clearance/collision
        | "CNC-L11" | "CNC-L12" | "CNC-L13" | "CNC-L14" | "CNC-L15" | "CNC-L16" | "CNC-L22"
        // 5-axis clearance/safety warnings
        | "CNC-5X03" | "CNC-5X05" | "CNC-5X07" | "CNC-5X09" | "CNC-5X11" | "CNC-5X12" => "high",
        // Process, optimization, tolerance, and parameter advisories (CNC-M14, CNC-M15, CNC-M19, CNC-M20, etc.)
        _ => "advisory",
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Diagnostic {
    pub code: String,
    pub severity: Severity,
    pub rule: String,
    pub message: String,
    pub span: Option<SourceSpan>,
    pub setup: Option<String>,
    pub step: Option<String>,
    /// 1-based setup index matching `SetupMotion.index` / `ProcessHealthOp.setup_index` (`None` for global diagnostics).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub setup_index: Option<usize>,
    /// 1-based step index within its setup (`None` for program-level or setup-level diagnostics).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step_index: Option<usize>,
    /// Optional workholding stage name (e.g. `"1A"`, `"1B"`) when multi-stage clamping is active.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stage_name: Option<String>,
    /// Risk tier populated automatically for `Warning` diagnostics (`"high"` | `"advisory"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub risk_tier: Option<String>,
    pub hint: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub location: Option<DiagnosticLocation>,
}

impl Diagnostic {
    pub fn format_human(&self) -> String {
        let loc = match self.span {
            Some(s) => format!("line {}:{}", s.line, s.column),
            None => "global".to_string(),
        };
        let ctx = match (&self.setup, &self.step) {
            (Some(su), Some(st)) => format!(" [{su} -> {st}]"),
            (Some(su), None) => format!(" [{su}]"),
            (None, Some(st)) => format!(" [{st}]"),
            (None, None) => String::new(),
        };
        let sev = match self.severity {
            Severity::Error => "ERROR",
            Severity::Warning => "WARNING",
            Severity::Info => "INFO",
        };
        let mut out = format!("[{sev} {}] ({loc}){ctx}: {}", self.code, self.message);
        if let Some(h) = &self.hint {
            out.push_str(&format!("\n  Hint: {h}"));
        }
        out
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ValidationReport {
    pub diagnostics: Vec<Diagnostic>,
}

impl ValidationReport {
    pub fn ok(&self) -> bool {
        !self.diagnostics.iter().any(|d| d.severity == Severity::Error)
    }

    pub fn error_count(&self) -> usize {
        self.diagnostics.iter().filter(|d| d.severity == Severity::Error).count()
    }

    pub fn warning_count(&self) -> usize {
        self.diagnostics.iter().filter(|d| d.severity == Severity::Warning).count()
    }

    pub fn info_count(&self) -> usize {
        self.diagnostics.iter().filter(|d| d.severity == Severity::Info).count()
    }

    pub fn add_error(
        &mut self,
        code: impl Into<String>,
        rule: impl Into<String>,
        message: impl Into<String>,
        span: Option<SourceSpan>,
        setup: Option<&str>,
        step: Option<&str>,
        hint: Option<&str>,
    ) {
        self.diagnostics.push(Diagnostic {
            code: code.into(),
            severity: Severity::Error,
            rule: rule.into(),
            message: message.into(),
            span,
            setup: setup.map(str::to_owned),
            step: step.map(str::to_owned),
            setup_index: None,
            step_index: None,
            stage_name: None,
            risk_tier: None,
            hint: hint.map(str::to_owned),
            location: None,
        });
    }

    pub fn add_warning(
        &mut self,
        code: impl Into<String>,
        rule: impl Into<String>,
        message: impl Into<String>,
        span: Option<SourceSpan>,
        setup: Option<&str>,
        step: Option<&str>,
        hint: Option<&str>,
    ) {
        let code_s = code.into();
        let rule_s = rule.into();
        let msg_s = message.into();
        let setup_s = setup.map(str::to_owned);
        let step_s = step.map(str::to_owned);
        let span_line = span.map(|s| s.line);
        // Deduplicate identical warnings emitted on the same source line (e.g., from bolt_circle expansion)
        if self.diagnostics.iter().any(|d| {
            d.severity == Severity::Warning
                && d.code == code_s
                && d.rule == rule_s
                && d.message == msg_s
                && d.span.map(|s| s.line) == span_line
                && d.setup == setup_s
        }) {
            return;
        }
        let tier = classify_warning_risk_tier(&code_s, &rule_s).to_string();
        self.diagnostics.push(Diagnostic {
            code: code_s,
            severity: Severity::Warning,
            rule: rule_s,
            message: msg_s,
            span,
            setup: setup_s,
            step: step_s,
            setup_index: None,
            step_index: None,
            stage_name: None,
            risk_tier: Some(tier),
            hint: hint.map(str::to_owned),
            location: None,
        });
    }

    pub fn add_info(
        &mut self,
        code: impl Into<String>,
        rule: impl Into<String>,
        message: impl Into<String>,
        span: Option<SourceSpan>,
        setup: Option<&str>,
        step: Option<&str>,
        hint: Option<&str>,
    ) {
        let code_s = code.into();
        let rule_s = rule.into();
        let msg_s = message.into();
        let setup_s = setup.map(str::to_owned);
        let step_s = step.map(str::to_owned);
        let span_line = span.map(|s| s.line);
        if self.diagnostics.iter().any(|d| {
            d.severity == Severity::Info
                && d.code == code_s
                && d.rule == rule_s
                && d.message == msg_s
                && d.span.map(|s| s.line) == span_line
                && d.setup == setup_s
        }) {
            return;
        }
        self.diagnostics.push(Diagnostic {
            code: code_s,
            severity: Severity::Info,
            rule: rule_s,
            message: msg_s,
            span,
            setup: setup_s,
            step: step_s,
            setup_index: None,
            step_index: None,
            stage_name: None,
            risk_tier: None,
            hint: hint.map(str::to_owned),
            location: None,
        });
    }

    /// Attach a 2D/3D spatial anchor and optional collision-zone overlay to the most recently added diagnostic.
    pub fn attach_last_location(&mut self, loc: DiagnosticLocation) {
        if let Some(last) = self.diagnostics.last_mut() {
            last.location = Some(loc);
        }
    }

    /// Attach 1-based setup/step indices and optional stage name to the most recently added diagnostic.
    pub fn attach_last_hierarchy(
        &mut self,
        setup_index: Option<usize>,
        step_index: Option<usize>,
        stage_name: Option<String>,
    ) {
        if let Some(last) = self.diagnostics.last_mut() {
            if setup_index.is_some() {
                last.setup_index = setup_index;
            }
            if step_index.is_some() {
                last.step_index = step_index;
            }
            if stage_name.is_some() {
                last.stage_name = stage_name;
            }
        }
    }

    pub fn format_human(&self) -> String {
        if self.diagnostics.is_empty() {
            return "OK: ClearNC validation passed with 0 errors and 0 warnings.".into();
        }
        let header = if self.ok() {
            format!("PASS ({} warning(s))", self.warning_count())
        } else {
            format!(
                "FAILED ({} error(s), {} warning(s))",
                self.error_count(),
                self.warning_count()
            )
        };
        let mut lines = vec![header];
        for d in &self.diagnostics {
            lines.push(d.format_human());
        }
        lines.join("\n")
    }
}
