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
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DiagnosticLocation {
    /// Setup index (0-based) if known; viewer falls back to matching `Diagnostic.setup` title.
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
    /// Visual overlay style: `"pin"` | `"insert_wedge"` | `"holder_ring"` | `"tap_cone"` | `"zone_ring"`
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
    /// Optional axial/vertical span `[z_lo, z_hi]` (mm) for clash zones or cones.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub z_span: Option<[f64; 2]>,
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
        self.diagnostics.push(Diagnostic {
            code: code_s,
            severity: Severity::Warning,
            rule: rule_s,
            message: msg_s,
            span,
            setup: setup_s,
            step: step_s,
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
