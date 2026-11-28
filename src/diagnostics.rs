//! Structured diagnostics and validation reports for ClearNC v1.

use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Severity {
    Error,
    Warning,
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
        self.diagnostics.push(Diagnostic {
            code: code.into(),
            severity: Severity::Warning,
            rule: rule.into(),
            message: message.into(),
            span,
            setup: setup.map(str::to_owned),
            step: step.map(str::to_owned),
            hint: hint.map(str::to_owned),
        });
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
