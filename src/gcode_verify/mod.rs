//! Independent Post-G-Code Parser, Modal Safety Validator, Motion-Equivalence Checker,
//! and G-Code-Driven Material/Crash Simulator for ClearNC.
//!
//! Closes the last-mile gap between ClearNC's internal `MotionPlan` and the actual
//! controller-specific G-code shipped to the machine:
//! - Parses emitted G-code independently across all flavors & dialects (`lexer.rs`).
//! - Validates controller modal state & safety invariants (`CNC-GC01`, `CNC-GC02`, `CNC-GC03`).
//! - Proves mathematical motion equivalence against the compiled `MotionPlan` (`CNC-GC04`).
//! - Feeds the replayed G-code motion stream directly through ClearNC's material-removal and
//!   workholding/stock/shank collision simulator (`CNC-GC05`), reporting exact 1-based G-code
//!   line numbers for every finding, followed by finished-part gouge verification (`CNC-GC06`).

pub mod control_emu;
pub mod external;
mod fast_sim;
pub mod lathe;
pub mod lexer;
pub mod mill3;
pub mod mill5;
pub mod millturn;
pub mod tool_setup;

use std::collections::HashMap;

use serde::{Deserialize, Serialize};

use crate::diagnostics::{Severity, SourceSpan, ValidationReport};
use crate::expander::{EvalVal, ExpandedProgram};
use crate::gcode_sanitize::audit_gcode_controller_compliance;
use crate::machines::ControllerDialect;
use crate::motion::{
    tooling_map_from_pockets, LathePostOptions, Mill3PostOptions, MotionPlan, ToolSlot, ToolingMap,
};
use crate::simulate::{SimResolution, SimulationResult};
use crate::units::Dimension;
use crate::CompiledGcode;

pub use control_emu::{emulate_program, ControlEmuOptions, ControlEmuResult, EmulatedBlock};
pub use external::{
    verify_external_nc, ControllerOffsetTable, ExternalClampBox, ExternalFixtureSpec,
    ExternalNcVerifyReport, ExternalNcVerifyRequest, ExternalStockSpec, ExternalToolOffset,
};
pub use lathe::{verify_lathe_gcode, verify_lathe_gcode_with_options};
use lathe::verify_lathe_gcode_with_plan_sim;
pub use lexer::DialectSyntax;
pub use mill3::{verify_mill_gcode, verify_mill_gcode_with_options};
use mill3::verify_mill_gcode_with_plan_sim;
pub use mill5::verify_mill5_gcode;
use mill5::verify_mill5_gcode_with_plan_sim;
pub use millturn::verify_millturn_gcode;
use millturn::verify_millturn_gcode_with_plan_sim;
pub use tool_setup::{verify_tool_setup_gcode, verify_tool_setup_gcode_with_tooling};

pub(crate) const POS_TOL_MM: f64 = 0.015;
pub(crate) const ARC_RAD_TOL_MM: f64 = 0.05;
pub const COMPARE_TOL_MM: f64 = 0.05;
pub(crate) const MAX_COMPARE_DIVERGENCES: usize = 64;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GcodeVerifyIssue {
    pub code: String,
    pub severity: Severity,
    pub rule: String,
    pub program_key: String,
    pub gcode_line: usize,
    pub message: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub hint: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub setup_index: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub source_line: Option<usize>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PartGougeFinding {
    pub setup_index: usize,
    pub program_key: String,
    pub gcode_line: usize,
    pub source_line: usize,
    pub rule: String,
    pub depth_mm: f64,
    pub position_xyz: [f64; 3],
    pub message: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GcodeDivergence {
    pub setup_index: usize,
    pub program_key: String,
    pub gcode_line: usize,
    pub position_xyz: [f64; 3],
    pub deviation_mm: f64,
    pub reason: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GcodeSetupCompare {
    pub setup_index: usize,
    pub program_key: String,
    pub max_deviation_mm: f64,
    pub plan_cutting_segments: usize,
    pub gcode_cutting_segments: usize,
    pub matched: bool,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub divergences: Vec<GcodeDivergence>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GcodeCompareSummary {
    pub matched: bool,
    pub tolerance_mm: f64,
    pub max_deviation_mm: f64,
    pub setups: Vec<GcodeSetupCompare>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub divergences: Vec<GcodeDivergence>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GcodeProgramSummary {
    pub program_key: String,
    pub kind: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub setup_index: Option<usize>,
    pub ok: bool,
    pub total_lines: usize,
    pub replayed_moves: usize,
    pub modal_errors: usize,
    pub equivalence_errors: usize,
    pub sim_collisions: usize,
    #[serde(default)]
    pub part_gouges: usize,
    pub max_deviation_mm: f64,
    #[serde(default)]
    pub plan_cutting_segments: usize,
    #[serde(default)]
    pub gcode_cutting_segments: usize,
    #[serde(default)]
    pub matched: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GcodeVerificationReport {
    pub ok: bool,
    pub controller: String,
    pub flavor: String,
    pub programs_checked: usize,
    pub total_replayed_moves: usize,
    pub max_deviation_mm: f64,
    pub error_count: usize,
    pub warning_count: usize,
    pub sim_collisions_total: usize,
    #[serde(default)]
    pub part_gouges_total: usize,
    #[serde(default)]
    pub unchecked_explicit_steps: usize,
    pub programs: Vec<GcodeProgramSummary>,
    pub issues: Vec<GcodeVerifyIssue>,
    #[serde(default)]
    pub gouges: Vec<PartGougeFinding>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub compare: Option<GcodeCompareSummary>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gcode_simulation: Option<SimulationResult>,
}

impl GcodeVerificationReport {
    /// Merge an auxiliary program verification result (such as `tool_setup_gcode`)
    /// into this report, updating aggregate counts and overall `ok` status.
    pub fn merge_program_result(
        &mut self,
        summary: GcodeProgramSummary,
        issues: Vec<GcodeVerifyIssue>,
    ) {
        self.total_replayed_moves += summary.replayed_moves;
        self.programs.push(summary);
        self.programs_checked = self.programs.len();
        self.issues.extend(issues);
        self.error_count = self
            .issues
            .iter()
            .filter(|i| i.severity == Severity::Error)
            .count();
        self.warning_count = self
            .issues
            .iter()
            .filter(|i| i.severity == Severity::Warning)
            .count();
        self.ok = self.error_count == 0 && self.programs.iter().all(|p| p.ok);
    }

    /// Append all G-code verification errors/warnings into a `ValidationReport` so callers
    /// inspecting unified diagnostics see exact failing G-code line numbers.
    pub fn append_diagnostics(&self, report: &mut ValidationReport) {
        for iss in &self.issues {
            let span = iss.source_line.filter(|&l| l > 0).map(|l| SourceSpan::new(l, 1));
            let setup_label = Some(format!("{} (NC L{})", iss.program_key, iss.gcode_line));
            match iss.severity {
                Severity::Error => report.add_error(
                    &iss.code,
                    &iss.rule,
                    format!("[{} L{}] {}", iss.program_key, iss.gcode_line, iss.message),
                    span,
                    setup_label.as_deref(),
                    None,
                    iss.hint.as_deref(),
                ),
                Severity::Warning => report.add_warning(
                    &iss.code,
                    &iss.rule,
                    format!("[{} L{}] {}", iss.program_key, iss.gcode_line, iss.message),
                    span,
                    setup_label.as_deref(),
                    None,
                    iss.hint.as_deref(),
                ),
                Severity::Info => report.add_info(
                    &iss.code,
                    &iss.rule,
                    format!("[{} L{}] {}", iss.program_key, iss.gcode_line, iss.message),
                    span,
                    setup_label.as_deref(),
                    None,
                    iss.hint.as_deref(),
                ),
            }
        }
    }
}

// ============================================================================
// SHARED VERIFIER HELPERS
// ============================================================================

pub(crate) fn parse_step_comment(comments: &[String]) -> Option<(usize, String)> {
    for c in comments {
        let up = c.trim();
        if let Some(rest) = up.strip_prefix("STEP ") {
            if let Some((num_s, title)) = rest.split_once(':') {
                if let Ok(idx) = num_s.trim().parse::<usize>() {
                    return Some((idx, title.trim().to_string()));
                }
            }
        }
    }
    None
}

pub(crate) fn parse_raw_step_comment(line: &str) -> Option<(usize, String)> {
    let t = line.trim();
    let inner = if let Some(rest) = t.strip_prefix(';') {
        rest.trim()
    } else if t.starts_with('(') && t.ends_with(')') && t.len() >= 2 {
        t[1..t.len() - 1].trim()
    } else {
        return None;
    };
    let rest = inner.strip_prefix("STEP ")?;
    let (num_s, title) = rest.split_once(':')?;
    let idx = num_s.trim().parse::<usize>().ok()?;
    Some((idx, title.trim().to_string()))
}

pub(crate) fn parse_setup_comment(comments: &[String]) -> Option<usize> {
    for c in comments {
        let up = c.trim();
        if let Some(rest) = up.strip_prefix("SETUP ") {
            if let Some((num_s, _)) = rest.split_once(':') {
                if let Ok(idx) = num_s.trim().parse::<usize>() {
                    return Some(idx);
                }
            }
        }
    }
    None
}

pub(crate) fn build_pocket_map(
    plan: &MotionPlan,
    tooling_map: Option<&HashMap<String, usize>>,
) -> HashMap<String, usize> {
    plan.resolve_pocket_map(tooling_map)
}

pub(crate) fn build_slot_map(
    plan: &MotionPlan,
    tooling_map: Option<&ToolingMap>,
) -> HashMap<String, ToolSlot> {
    plan.resolve_tool_slot_map(tooling_map)
}

pub(crate) fn resolve_tool_name_slot(
    t_num: usize,
    comments: &[String],
    slot_map: &HashMap<String, ToolSlot>,
    all_tool_names: &[String],
) -> Option<String> {
    let matching_t: Vec<&String> = slot_map
        .iter()
        .filter(|(_, s)| s.tool_number == t_num)
        .map(|(k, _)| k)
        .collect();
    if matching_t.len() == 1 {
        return Some(matching_t[0].clone());
    }
    for c in comments {
        let c_up = c.to_ascii_uppercase();
        for name in &matching_t {
            if c_up.contains(&name.to_ascii_uppercase()) {
                return Some((*name).clone());
            }
        }
        for name in all_tool_names {
            if c_up.contains(&name.to_ascii_uppercase()) {
                return Some(name.clone());
            }
        }
    }
    matching_t.first().map(|s| (*s).clone())
}

#[allow(dead_code)]
pub(crate) fn resolve_tool_name(
    t_num: usize,
    comments: &[String],
    pocket_map: &HashMap<String, usize>,
    all_tool_names: &[String],
) -> Option<String> {
    let matching_t: Vec<&String> = pocket_map
        .iter()
        .filter(|(_, &pk)| pk == t_num)
        .map(|(k, _)| k)
        .collect();
    if matching_t.len() == 1 {
        return Some(matching_t[0].clone());
    }
    for c in comments {
        let c_up = c.to_ascii_uppercase();
        for name in &matching_t {
            if c_up.contains(&name.to_ascii_uppercase()) {
                return Some((*name).clone());
            }
        }
        for name in all_tool_names {
            if c_up.contains(&name.to_ascii_uppercase()) {
                return Some(name.clone());
            }
        }
    }
    matching_t.first().map(|s| (*s).clone())
}

pub(crate) fn q_val(v: Option<&EvalVal>, dims: &[Dimension]) -> Option<f64> {
    let q = v?.as_qty()?;
    if dims.is_empty() || dims.contains(&q.dimension) {
        Some(q.value)
    } else {
        None
    }
}

pub(crate) fn r3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

pub(crate) fn fmt_modal(v: f64) -> String {
    // Match `post_mill3::fmt_num` (Rust half-to-even `format!("{v:.3}")`) so `.xxx5` boundaries
    // never desync modal suppression between post-processor output and verifier replay (`CNC-GC04`).
    let raw = format!("{v:.3}");
    let trimmed = raw.trim_end_matches('0');
    if trimmed.is_empty() || trimmed == "0." || trimmed == "-0." {
        "0.".into()
    } else {
        trimmed.to_string()
    }
}

pub(crate) fn parse_setup_key(key: &str) -> Option<usize> {
    key.strip_prefix("setup_")?.parse::<usize>().ok()
}

pub(crate) fn parse_soft_jaw_key(key: &str) -> Option<usize> {
    let mid = key.strip_prefix("setup_")?.strip_suffix("_soft_jaws")?;
    mid.parse::<usize>().ok()
}

pub(crate) fn eval_machine_range(prog: &ExpandedProgram, key: &str, default: (f64, f64)) -> (f64, f64) {
    if let Some(EvalVal::Range(a, b)) = prog.machine.get(key) {
        if let (Some(qa), Some(qb)) = (a.as_qty(), b.as_qty()) {
            return (qa.value.min(qb.value), qa.value.max(qb.value));
        }
    }
    default
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn validate_mill_arc(
    line_no: usize,
    program_key: &str,
    setup_idx: usize,
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    i: Option<f64>,
    j: Option<f64>,
    r: Option<f64>,
    issues: &mut Vec<GcodeVerifyIssue>,
) {
    if i.is_none() && j.is_none() && r.is_none() {
        issues.push(GcodeVerifyIssue {
            code: "CNC-GC03".into(),
            severity: Severity::Error,
            rule: "gcode_invalid_arc".into(),
            program_key: program_key.into(),
            gcode_line: line_no,
            message: "Arc move (G02/G03) is missing both I/J center offset and R radius.".into(),
            hint: Some("Every G02/G03 arc must specify either I/J or R.".into()),
            setup_index: Some(setup_idx),
            source_line: None,
        });
        return;
    }
    if i.is_some() || j.is_some() {
        let iv = i.unwrap_or(0.0);
        let jv = j.unwrap_or(0.0);
        let r_start = iv.hypot(jv);
        let cx = x0 + iv;
        let cy = y0 + jv;
        let r_end = (x1 - cx).hypot(y1 - cy);
        if r_start < 1e-4 {
            issues.push(GcodeVerifyIssue {
                code: "CNC-GC03".into(),
                severity: Severity::Error,
                rule: "gcode_invalid_arc".into(),
                program_key: program_key.into(),
                gcode_line: line_no,
                message: "Arc move (G02/G03) has zero radius (I=0, J=0).".into(),
                hint: None,
                setup_index: Some(setup_idx),
                source_line: None,
            });
        } else if (r_start - r_end).abs() > ARC_RAD_TOL_MM {
            issues.push(GcodeVerifyIssue {
                code: "CNC-GC03".into(),
                severity: Severity::Error,
                rule: "gcode_invalid_arc".into(),
                program_key: program_key.into(),
                gcode_line: line_no,
                message: format!(
                    "Arc endpoint does not lie on circle: start radius {:.3}mm vs end radius {:.3}mm (Δ={:.3}mm).",
                    r_start,
                    r_end,
                    (r_start - r_end).abs()
                ),
                hint: Some("Controller will alarm on arc endpoint radius mismatch.".into()),
                setup_index: Some(setup_idx),
                source_line: None,
            });
        }
    } else if let Some(rv) = r {
        let chord = (x1 - x0).hypot(y1 - y0);
        if rv.abs() < 1e-4 || 2.0 * rv.abs() + ARC_RAD_TOL_MM < chord {
            issues.push(GcodeVerifyIssue {
                code: "CNC-GC03".into(),
                severity: Severity::Error,
                rule: "gcode_invalid_arc".into(),
                program_key: program_key.into(),
                gcode_line: line_no,
                message: format!(
                    "Impossible arc radius R{:.3}mm for chord length {:.3}mm.",
                    rv, chord
                ),
                hint: Some("Arc diameter 2*|R| must be >= distance between start and end points.".into()),
                setup_index: Some(setup_idx),
                source_line: None,
            });
        }
    }
}

pub(crate) fn is_cutting_move_kind(kind: &str) -> bool {
    matches!(
        kind,
        "linear" | "arc_cw" | "arc_ccw" | "cycle_drill" | "cycle_peck" | "cycle_tap" | "cycle_thread"
    )
}

pub(crate) fn is_cutting_seg_kind(kind: &str) -> bool {
    matches!(
        kind,
        "cut" | "arc_cw" | "arc_ccw" | "drill" | "thread" | "groove" | "part_off"
    )
}

pub(crate) fn count_plan_cutting_moves(setup: &crate::motion::SetupMotion) -> usize {
    setup
        .moves
        .iter()
        .filter(|m| {
            m.meta["already_done"].as_bool() != Some(true) && is_cutting_move_kind(&m.kind)
        })
        .count()
}

#[derive(Debug, Clone, Default)]
struct NcLineModalSnapshot {
    work_offset: Option<String>,
    motion_g: Option<String>,
    canned_cycle: Option<String>,
    line_cycle_override: Option<String>,
    retract_mode: Option<String>,
    spindle_rpm: Option<f64>,
    feed: Option<f64>,
}

fn strip_nc_comments(line: &str) -> String {
    let mut out = String::with_capacity(line.len());
    let mut in_paren = false;
    for ch in line.chars() {
        if ch == ';' && !in_paren {
            break;
        }
        if ch == '(' {
            in_paren = true;
            continue;
        }
        if ch == ')' {
            in_paren = false;
            continue;
        }
        if !in_paren {
            out.push(ch.to_ascii_uppercase());
        }
    }
    out
}

fn scan_nc_line_modals(nc: &str, is_lathe: bool) -> Vec<NcLineModalSnapshot> {
    let mut work_offset: Option<String> = None;
    let mut motion_g: Option<String> = None;
    let mut canned_cycle: Option<String> = None;
    let mut retract_mode: Option<String> = None;
    let mut spindle_rpm: Option<f64> = None;
    let mut feed: Option<f64> = None;

    let mut out = Vec::new();
    for raw in nc.lines() {
        let clean = strip_nc_comments(raw);
        let bytes = clean.as_bytes();
        let len = bytes.len();
        let mut line_cycle_override: Option<String> = None;

        // Siemens canned cycles (CYCLE81/82/83/84/97) and MCALL cancel
        if let Some(pos) = clean.find("CYCLE") {
            let rest = &clean[pos + 5..];
            let digits: String = rest.chars().take_while(|c| c.is_ascii_digit()).collect();
            if !digits.is_empty() {
                let cname = format!("CYCLE{digits}");
                if clean.contains("MCALL") {
                    canned_cycle = Some(cname);
                } else {
                    line_cycle_override = Some(cname);
                }
            }
        } else if clean.trim() == "MCALL" || clean.split_whitespace().any(|t| t == "MCALL") {
            canned_cycle = None;
        }

        // First scan words on this line so we know if G50 / G54.1 / G15 are present
        let mut g_words: Vec<String> = Vec::new();
        let mut p_int: Option<i64> = None;
        let mut h_int: Option<i64> = None;
        let mut s_val: Option<f64> = None;
        let mut f_val: Option<f64> = None;

        let mut i = 0usize;
        while i < len {
            let b = bytes[i];
            if b.is_ascii_alphabetic() {
                let letter = b as char;
                // Skip multi-letter identifiers like LIMS=, TRANS, ROT, CYCLE, MCALL, MSG, DEF
                let is_multi_alpha = i + 1 < len && bytes[i + 1].is_ascii_alphabetic();
                if is_multi_alpha {
                    while i < len && (bytes[i].is_ascii_alphanumeric() || bytes[i] == b'_') {
                        i += 1;
                    }
                    // Skip "=value" if present (e.g. LIMS=2500)
                    if i < len && bytes[i] == b'=' {
                        i += 1;
                        while i < len && (bytes[i].is_ascii_digit() || bytes[i] == b'.' || bytes[i] == b'-' || bytes[i] == b'+') {
                            i += 1;
                        }
                    }
                    continue;
                }
                i += 1;
                let start = i;
                if i < len && (bytes[i] == b'-' || bytes[i] == b'+') {
                    i += 1;
                }
                let mut has_digit = false;
                while i < len && (bytes[i].is_ascii_digit() || bytes[i] == b'.') {
                    if bytes[i].is_ascii_digit() {
                        has_digit = true;
                    }
                    i += 1;
                }
                if has_digit {
                    let num_s = &clean[start..i];
                    match letter {
                        'G' => g_words.push(num_s.to_string()),
                        'P' => {
                            if let Ok(v) = num_s.parse::<f64>() {
                                p_int = Some(v.round() as i64);
                            }
                        }
                        'H' => {
                            if let Ok(v) = num_s.parse::<f64>() {
                                h_int = Some(v.round() as i64);
                            }
                        }
                        'S' => {
                            if let Ok(v) = num_s.parse::<f64>() {
                                if v.is_finite() && v > 0.0 {
                                    s_val = Some(v);
                                }
                            }
                        }
                        'F' => {
                            if let Ok(v) = num_s.parse::<f64>() {
                                if v.is_finite() && v > 0.0 {
                                    f_val = Some(v);
                                }
                            }
                        }
                        _ => {}
                    }
                }
            } else {
                i += 1;
            }
        }

        let mut line_has_g50 = false;
        let mut line_has_g54_1 = false;
        let mut line_has_g15 = false;
        let mut line_has_canned = false;

        for gw in &g_words {
            if gw == "54.1" {
                line_has_g54_1 = true;
                continue;
            }
            if let Ok(v) = gw.parse::<f64>() {
                let gi = v.round() as i32;
                let is_int = (v - (gi as f64)).abs() < 1e-6;
                if !is_int {
                    continue;
                }
                match gi {
                    0 => {
                        motion_g = Some("G00".into());
                        if !line_has_canned {
                            canned_cycle = None;
                        }
                    }
                    1 => {
                        motion_g = Some("G01".into());
                        if !line_has_canned {
                            canned_cycle = None;
                        }
                    }
                    2 => {
                        motion_g = Some("G02".into());
                        if !line_has_canned {
                            canned_cycle = None;
                        }
                    }
                    3 => {
                        motion_g = Some("G03".into());
                        if !line_has_canned {
                            canned_cycle = None;
                        }
                    }
                    15 => line_has_g15 = true,
                    50 => line_has_g50 = true,
                    // On Okuma OSP-M, `G56 H<n>` is Z-axis tool length offset (NOT Fanuc G56 WCS).
                    54..=59 if !(gi == 56 && h_int.is_some()) => work_offset = Some(format!("G{gi}")),
                    73 => {
                        canned_cycle = Some("G73".into());
                        line_has_canned = true;
                    }
                    74 if is_lathe => line_cycle_override = Some("G74".into()),
                    76 if is_lathe => line_cycle_override = Some("G76".into()),
                    77 => {
                        canned_cycle = Some("G77".into());
                        line_has_canned = true;
                    }
                    80 => canned_cycle = None,
                    81 => {
                        canned_cycle = Some("G81".into());
                        line_has_canned = true;
                    }
                    82 => {
                        canned_cycle = Some("G82".into());
                        line_has_canned = true;
                    }
                    83 => {
                        canned_cycle = Some("G83".into());
                        line_has_canned = true;
                    }
                    84 => {
                        canned_cycle = Some("G84".into());
                        line_has_canned = true;
                    }
                    92 if is_lathe => line_cycle_override = Some("G92".into()),
                    98 => retract_mode = Some("G98".into()),
                    99 => retract_mode = Some("G99".into()),
                    _ => {}
                }
            }
        }

        if line_has_g54_1 {
            work_offset = Some(match p_int {
                Some(p) if p > 0 => format!("G54.1 P{p}"),
                _ => "G54.1".into(),
            });
        } else if line_has_g15 {
            if let Some(h) = h_int {
                if h > 0 {
                    work_offset = Some(format!("G15 H{h}"));
                }
            }
        }

        if !line_has_g50 {
            if let Some(s) = s_val {
                spindle_rpm = Some(s.round());
            }
        }
        if let Some(f) = f_val {
            feed = Some((f * 100.0).round() / 100.0);
        }

        out.push(NcLineModalSnapshot {
            work_offset: work_offset.clone(),
            motion_g: motion_g.clone(),
            canned_cycle: canned_cycle.clone(),
            line_cycle_override,
            retract_mode: retract_mode.clone(),
            spindle_rpm,
            feed,
        });
    }
    out
}

pub(crate) fn prepare_gcode_simulation(
    sim: &mut SimulationResult,
    gcode: &CompiledGcode,
    setup_key_by_idx: &HashMap<usize, String>,
) {
    let is_lathe = sim.flavor == "lathe";
    let mut modal_cache: HashMap<String, Vec<NcLineModalSnapshot>> = HashMap::new();

    for setup in &mut sim.setups {
        let key = setup_key_by_idx
            .get(&setup.setup_index)
            .cloned()
            .unwrap_or_else(|| format!("setup_{}", setup.setup_index));
        setup.gcode_program_key = Some(key.clone());

        // Enrich gcode_simulation segments with lightweight delta-encoded controller modals
        // scanned directly from the emitted NC blocks (active_g_code, work_offset, S, F, G98/G99).
        let nc_text: Option<&str> = match gcode {
            CompiledGcode::Single(s) => Some(s.as_str()),
            CompiledGcode::Setups(map) => map.get(&key).map(String::as_str),
        };
        if let Some(nc) = nc_text {
            let snapshots = modal_cache
                .entry(key.clone())
                .or_insert_with(|| scan_nc_line_modals(nc, is_lathe));
            let mut last_wo: Option<String> = None;
            let mut last_rpm: Option<f64> = None;
            let mut last_feed: Option<f64> = None;

            for (seg_idx, seg) in setup.segments.iter_mut().enumerate() {
                let snap = seg
                    .gcode_line
                    .and_then(|ln| ln.checked_sub(1))
                    .and_then(|idx| snapshots.get(idx));
                if let Some(st) = snap {
                    let cur_wo = st.work_offset.as_ref().or(seg.work_offset.as_ref()).cloned();
                    if seg_idx == 0 || cur_wo != last_wo {
                        last_wo = cur_wo.clone();
                        seg.work_offset = cur_wo;
                    } else {
                        seg.work_offset = None;
                    }

                    let cur_rpm = st.spindle_rpm.or(seg.spindle_rpm);
                    if cur_rpm.is_some() && cur_rpm != last_rpm {
                        last_rpm = cur_rpm;
                        seg.spindle_rpm = cur_rpm;
                    } else {
                        seg.spindle_rpm = None;
                    }

                    let cur_feed = st.feed.or(seg.feed_mm_min);
                    if cur_feed.is_some() && cur_feed != last_feed {
                        last_feed = cur_feed;
                        seg.feed_mm_min = cur_feed;
                    } else {
                        seg.feed_mm_min = None;
                    }

                    let is_non_motion = matches!(
                        seg.kind.as_str(),
                        "pause" | "tailstock_engage" | "tailstock_retract" | "probe"
                    );
                    if !is_non_motion {
                        let resolved_g = st
                            .line_cycle_override
                            .clone()
                            .or_else(|| st.canned_cycle.clone())
                            .or_else(|| st.motion_g.clone())
                            .or_else(|| seg.active_g_code.clone());
                        seg.active_g_code = resolved_g;
                    }

                    let is_drill_cycle = !is_lathe
                        && (seg.kind == "drill"
                            || matches!(
                                seg.active_g_code.as_deref(),
                                Some("G81" | "G82" | "G83" | "G73" | "G84" | "G77")
                            ));
                    if is_drill_cycle {
                        seg.retract_mode = st.retract_mode.clone().or_else(|| seg.retract_mode.clone());
                    } else {
                        seg.retract_mode = None;
                    }
                }
            }
        }

        // Strip analytic plan CAD models from G-code replay simulation so Studio renders the
        // actual G-code-carved heightfield / 3D volumetric voxel solid rather than an uncut CAD block,
        // and avoids duplicating heavy CAD triangle meshes over the wire.
        // Also thin redundant intermediate mill heightfield snapshots to a compact keyframe budget
        // (the visualizer already seeks from the nearest keyframe + final_z_b64) so high-density
        // long-plate grids keep the serialized gcode_simulation payload compact (< 4 MB).
        if let Some(mill) = setup.mill.as_mut() {
            mill.cad = None;
            // Drop any trailing snapshot that duplicates `final_z_b64` identically
            while mill
                .step_snapshots
                .last()
                .is_some_and(|sn| sn.heights_z_b64 == mill.final_z_b64)
            {
                mill.step_snapshots.pop();
            }
            let cells = (mill.nx * mill.ny).max(1);
            let max_snaps = (200_000 / cells).clamp(2, 8);
            if mill.step_snapshots.len() > max_snaps {
                let n = mill.step_snapshots.len();
                let mut kept = Vec::with_capacity(max_snaps);
                for k in 0..max_snaps {
                    let idx = ((k + 1) * n) / (max_snaps + 1);
                    let idx = idx.min(n - 1);
                    if kept
                        .last()
                        .is_none_or(|prev: &crate::simulate::MillStepSnapshot| {
                            prev.after_segment != mill.step_snapshots[idx].after_segment
                        })
                    {
                        kept.push(mill.step_snapshots[idx].clone());
                    }
                }
                mill.step_snapshots = kept;
            }
        }
        if let Some(mill5) = setup.mill5.as_mut() {
            mill5.cad = None;
        }
    }
}

pub(crate) fn build_compare_summary(
    plan: &MotionPlan,
    gcode_sim: Option<&SimulationResult>,
    setup_key_by_idx: &HashMap<usize, String>,
    setup_max_dev: &HashMap<usize, f64>,
    setup_eq_errors: &HashMap<usize, usize>,
    mut divergences: Vec<GcodeDivergence>,
) -> GcodeCompareSummary {
    if divergences.len() > MAX_COMPARE_DIVERGENCES {
        divergences.truncate(MAX_COMPARE_DIVERGENCES);
    }
    let mut setups = Vec::with_capacity(plan.setups.len());
    let mut overall_max_dev = 0.0f64;

    for sp in &plan.setups {
        let s_idx = sp.index;
        let program_key = setup_key_by_idx
            .get(&s_idx)
            .cloned()
            .unwrap_or_else(|| format!("setup_{s_idx}"));
        let max_dev = setup_max_dev.get(&s_idx).copied().unwrap_or(0.0);
        overall_max_dev = overall_max_dev.max(max_dev);
        let plan_cutting_segments = count_plan_cutting_moves(sp);
        let gcode_cutting_segments = gcode_sim
            .and_then(|sim| sim.setups.iter().find(|s| s.setup_index == s_idx))
            .map(|s| s.segments.iter().filter(|seg| is_cutting_seg_kind(&seg.kind)).count())
            .unwrap_or(0);
        let setup_divs: Vec<GcodeDivergence> = divergences
            .iter()
            .filter(|d| d.setup_index == s_idx)
            .cloned()
            .collect();
        let eq_errs = setup_eq_errors.get(&s_idx).copied().unwrap_or(0);
        let matched = eq_errs == 0 && max_dev <= COMPARE_TOL_MM && setup_divs.is_empty();
        setups.push(GcodeSetupCompare {
            setup_index: s_idx,
            program_key,
            max_deviation_mm: r3(max_dev),
            plan_cutting_segments,
            gcode_cutting_segments,
            matched,
            divergences: setup_divs,
        });
    }

    let matched = setups.iter().all(|s| s.matched) && divergences.is_empty();
    GcodeCompareSummary {
        matched,
        tolerance_mm: COMPARE_TOL_MM,
        max_deviation_mm: r3(overall_max_dev),
        setups,
        divergences,
    }
}

/// Hard Hardware-Compliance Gate (`CNC-GC12`): audit emitted NC text for controller-level
/// ASCII, parenthesis-nesting, forbidden-comment-symbol, and comment-line-length compliance.
/// Returns the number of `CNC-GC12` errors appended.
pub(crate) fn append_controller_compliance_issues(
    gcode: &str,
    dialect: ControllerDialect,
    program_key: &str,
    setup_index: Option<usize>,
    issues: &mut Vec<GcodeVerifyIssue>,
) -> usize {
    let violations = audit_gcode_controller_compliance(gcode, dialect);
    let count = violations.len();
    for v in violations {
        issues.push(GcodeVerifyIssue {
            code: "CNC-GC12".into(),
            severity: Severity::Error,
            rule: "gcode_controller_syntax_violation".into(),
            program_key: program_key.to_string(),
            gcode_line: v.line,
            message: v.message,
            hint: Some(v.hint),
            setup_index,
            source_line: None,
        });
    }
    count
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn finalize_report(
    controller: &str,
    flavor: &str,
    total_replayed_moves: usize,
    max_deviation_mm: f64,
    programs: Vec<GcodeProgramSummary>,
    issues: Vec<GcodeVerifyIssue>,
    compare: Option<GcodeCompareSummary>,
    gcode_simulation: Option<SimulationResult>,
) -> GcodeVerificationReport {
    let error_count = issues.iter().filter(|i| i.severity == Severity::Error).count();
    let warning_count = issues.iter().filter(|i| i.severity == Severity::Warning).count();
    let sim_collisions_total: usize = programs.iter().map(|p| p.sim_collisions).sum();
    let ok = error_count == 0 && programs.iter().all(|p| p.ok);
    GcodeVerificationReport {
        ok,
        controller: controller.to_string(),
        flavor: flavor.to_string(),
        programs_checked: programs.len(),
        total_replayed_moves,
        max_deviation_mm: r3(max_deviation_mm),
        error_count,
        warning_count,
        sim_collisions_total,
        part_gouges_total: 0,
        unchecked_explicit_steps: 0,
        programs,
        issues,
        gouges: Vec::new(),
        compare,
        gcode_simulation,
    }
}

// ============================================================================
// TOP-LEVEL ORCHESTRATOR
// ============================================================================

#[allow(clippy::too_many_arguments)]
pub fn verify_compiled_gcode_with_options(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    controller: &str,
    tooling_map: Option<&ToolingMap>,
    mill3_opts: &Mill3PostOptions,
    lathe_opts: &LathePostOptions,
    resolution: SimResolution,
) -> GcodeVerificationReport {
    verify_compiled_gcode_with_plan_sim(
        prog,
        plan,
        gcode,
        controller,
        tooling_map,
        mill3_opts,
        lathe_opts,
        resolution,
        None,
    )
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn verify_compiled_gcode_with_plan_sim(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    controller: &str,
    tooling_map: Option<&ToolingMap>,
    mill3_opts: &Mill3PostOptions,
    lathe_opts: &LathePostOptions,
    resolution: SimResolution,
    plan_sim: Option<&SimulationResult>,
) -> GcodeVerificationReport {
    let pocket_map: Option<HashMap<String, usize>> = tooling_map.map(|m| {
        m.iter()
            .map(|(k, slot)| (k.clone(), slot.tool_number))
            .collect()
    });
    let mut report = match prog.flavor.as_str() {
        "mill_3axis" => verify_mill_gcode_with_plan_sim(
            prog,
            plan,
            gcode,
            controller,
            tooling_map,
            mill3_opts,
            resolution,
            plan_sim,
        ),
        "mill_5axis" => verify_mill5_gcode_with_plan_sim(
            prog,
            plan,
            gcode,
            controller,
            pocket_map.as_ref(),
            resolution,
            plan_sim,
        ),
        "mill_turn" => verify_millturn_gcode_with_plan_sim(
            prog,
            plan,
            gcode,
            controller,
            pocket_map.as_ref(),
            resolution,
            plan_sim,
        ),
        "lathe" => verify_lathe_gcode_with_plan_sim(
            prog,
            plan,
            gcode,
            controller,
            tooling_map,
            lathe_opts,
            resolution,
            plan_sim,
        ),
        _ => GcodeVerificationReport {
            ok: true,
            controller: controller.to_string(),
            flavor: prog.flavor.clone(),
            programs_checked: 0,
            total_replayed_moves: 0,
            max_deviation_mm: 0.0,
            error_count: 0,
            warning_count: 0,
            sim_collisions_total: 0,
            part_gouges_total: 0,
            unchecked_explicit_steps: 0,
            programs: Vec::new(),
            issues: Vec::new(),
            gouges: Vec::new(),
            compare: None,
            gcode_simulation: None,
        },
    };

    // Run Finished-Part Gouge Verification (`CNC-GC06`) across all supported flavors.
    let (gouge_issues, gouge_findings) = crate::gouge_verify::verify_finished_part_gouges_for_controller(
        prog,
        plan,
        gcode,
        pocket_map.as_ref(),
        Some(controller),
    );
    if !gouge_findings.is_empty() || !gouge_issues.is_empty() {
        for f in &gouge_findings {
            if let Some(ps) = report.programs.iter_mut().find(|p| p.program_key == f.program_key) {
                ps.part_gouges += 1;
                ps.ok = false;
            }
        }
        report.part_gouges_total = gouge_findings.len();
        report.gouges = gouge_findings;
        report.issues.extend(gouge_issues);
        report.unchecked_explicit_steps = report
            .issues
            .iter()
            .filter(|i| i.rule == "unchecked_explicit_toolpath" && i.severity == Severity::Warning)
            .count();
        report.error_count = report.issues.iter().filter(|i| i.severity == Severity::Error).count();
        report.warning_count = report.issues.iter().filter(|i| i.severity == Severity::Warning).count();
        report.ok = report.error_count == 0 && report.programs.iter().all(|p| p.ok);
    }

    report
}

pub fn verify_compiled_gcode(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    resolution: SimResolution,
) -> GcodeVerificationReport {
    let tmap = tooling_map.map(tooling_map_from_pockets);
    let mill3_opts = Mill3PostOptions {
        flip_arcs_on_neg_z: false,
        ..Default::default()
    };
    verify_compiled_gcode_with_options(
        prog,
        plan,
        gcode,
        controller,
        tmap.as_ref(),
        &mill3_opts,
        &LathePostOptions::default(),
        resolution,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{compile_program_with_pickup_mode, validate_source};
    use std::path::PathBuf;

    fn read_example(name: &str) -> String {
        let p = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("examples")
            .join(name);
        std::fs::read_to_string(p).expect("read example")
    }

    #[test]
    fn all_nine_examples_pass_gcode_verification_in_manual_guided_and_probe_modes() {
        let mill_examples = [
            "sensor_bracket_mill3.cnc",
            "clamp_swap_plate_mill3.cnc",
            "drive_shaft_op2_flats.cnc",
            "bearing_plate_two_sided_mill3.cnc",
            "curved_arm_two_hole_g68_mill3.cnc",
            "curved_link_dowel_pins_mill3.cnc",
            "large_plate_strap_g68_mill3.cnc",
            "manifold_flush_wall_mill3.cnc",
        ];
        for file in mill_examples {
            let src = read_example(file);
            for ctrl in ["mitsubishi_m80", "fanuc_mill"] {
                for mode in ["manual", "guided", "probe"] {
                    let res = compile_program_with_pickup_mode(
                        &src,
                        Some(ctrl),
                        None,
                        None,
                        Some(true),
                        Some("standard"),
                        None,
                        Some(mode),
                    );
                    assert!(
                        res.ok,
                        "{file} ({ctrl}, {mode}) failed:\n{}",
                        res.validation.format_human()
                    );
                    let gv = res.gcode_verification.expect("gv present");
                    assert!(
                        gv.ok,
                        "{file} ({ctrl}, {mode}) gcode_verification failed: {:?}",
                        gv.issues
                    );
                    assert!(gv.total_replayed_moves > 0);
                    assert!(gv.max_deviation_mm <= 0.005);
                    assert_eq!(gv.sim_collisions_total, 0);
                }
            }
        }

        let lathe_src = read_example("drive_shaft_lathe.cnc");
        for ctrl in ["syntec_22ta", "fanuc_lathe"] {
            let res = compile_program_with_pickup_mode(
                &lathe_src,
                Some(ctrl),
                None,
                None,
                Some(true),
                Some("standard"),
                None,
                None,
            );
            assert!(res.ok, "lathe ({ctrl}) failed:\n{}", res.validation.format_human());
            let gv = res.gcode_verification.expect("gv present");
            assert!(gv.ok, "lathe ({ctrl}) gv failed: {:?}", gv.issues);
            assert!(gv.total_replayed_moves > 100);
            assert_eq!(gv.sim_collisions_total, 0);
        }
    }

    #[test]
    fn mill_and_lathe_defect_injection_caught_with_exact_gcode_line() {
        // 1. Mill rapid plunge into uncut stock & missing G43
        let src = read_example("sensor_bracket_mill3.cnc");
        let (_, exp_opt) = validate_source(&src);
        let exp = exp_opt.unwrap();
        let (opt_prog, _) = crate::optimizer::optimize_program(&exp, Some(true));
        let plan = crate::compiler_mill3::compile_mill3(&opt_prog);
        let (nc_map, _) =
            crate::post_mill3::post_mill3(&plan, "mitsubishi_m80", None, 1001).unwrap();

        let mut no_g43 = nc_map.clone();
        no_g43.insert("setup_1".into(), nc_map["setup_1"].replacen("G43 H01 ", "", 1));
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(no_g43),
            "mitsubishi_m80",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G43")));

        // 1b. Standalone G43 H01 without Z coordinate at Z home MUST be rejected (M80 soft-overtravel)
        let mut standalone_g43 = nc_map.clone();
        standalone_g43.insert(
            "setup_1".into(),
            nc_map["setup_1"].replacen("G00 G43 H01 Z", "G43 H01\nG00 Z", 1),
        );
        let rep_sa = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(standalone_g43),
            "mitsubishi_m80",
            None,
            SimResolution::Standard,
        );
        assert!(!rep_sa.ok);
        assert!(
            rep_sa.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_standalone_g43_without_z"),
            "Expected standalone G43 rejection, got: {:?}",
            rep_sa.issues
        );

        // 2. Missing G69 cancel on G68 program
        let g68_src = read_example("curved_arm_two_hole_g68_mill3.cnc");
        let (_, g68_exp) = validate_source(&g68_src);
        let g68_exp = g68_exp.unwrap();
        let (g68_opt, _) = crate::optimizer::optimize_program(&g68_exp, Some(true));
        let g68_plan = crate::compiler_mill3::compile_mill3_with_pickup_mode(
            &g68_opt,
            crate::compiler_mill3::PickupMode::Probe,
        );
        let (g68_nc, _) =
            crate::post_mill3::post_mill3(&g68_plan, "mitsubishi_m80", None, 1001).unwrap();
        let mut no_g69 = g68_nc.clone();
        for v in no_g69.values_mut() {
            *v = v.replace("G69 (CANCEL COORD ROTATION)\n", "");
        }
        let rep = verify_mill_gcode(
            &g68_opt,
            &g68_plan,
            &CompiledGcode::Setups(no_g69),
            "mitsubishi_m80",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G68")),
            "Expected uncancelled G68 error, got: {:?}",
            rep.issues
        );

        // 3. Lathe missing G50 clamp and CSS threading
        let lsrc = read_example("drive_shaft_lathe.cnc");
        let (_, lexp) = validate_source(&lsrc);
        let lexp = lexp.unwrap();
        let (lopt, _) = crate::optimizer::optimize_program(&lexp, Some(true));
        let lplan = crate::compiler_lathe::compile_lathe(&lopt);
        let (lnc, _) = crate::post_lathe::post_lathe(&lplan, "syntec_22ta", None, 5001).unwrap();

        let no_g50 = lnc.replace("G50 S2500\n", "");
        let rep = verify_lathe_gcode(
            &lopt,
            &lplan,
            &CompiledGcode::Single(no_g50),
            "syntec_22ta",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G50")));

        let css_thread = lnc.replacen("G97 S900 M03", "G96 S180 M03", 1);
        let rep = verify_lathe_gcode(
            &lopt,
            &lplan,
            &CompiledGcode::Single(css_thread),
            "syntec_22ta",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G92")));
    }

    #[test]
    fn mill_soft_jaw_subprogram_and_g52_cancel_verified() {
        use crate::{compile_ast, transform, CompileOptions, ProgramBuilder};

        let mut b = ProgramBuilder::new("SoftJaw_Verify", "mill_3axis", "6061-T6");
        b.stock_block(100.0, 80.0, 20.0)
            .tool("em10", "flat_end_mill", |t| {
                t.dia(10.0).flutes(3).flute_len(25.0).reach(40.0).center_cutting(true);
            })
            .contour_rect("part_c", 0.0, 0.0, 60.0, 40.0, Some(4.0))
            .setup("Op2 - Soft Jaws", Some("-Z"), |s| {
                s.workholding_soft_jaws("part_c", 8.0, Some("em10"))
                    .datum_mill("stock_center", "stock_center", "finished_top_face")
                    .datum_work_offset("G55")
                    .datum_g52_shift(10.0, -5.0, 0.0)
                    .safety_mill(25.0, 2.0, "climb")
                    .step("Pocket", None, |st| {
                        st.apply(vec![transform::mirror_x()], |inner| {
                            inner.op("pocket", |op| {
                                op.tool("em10")
                                    .boundary("part_c")
                                    .z_top(0.0)
                                    .z_bottom(-4.0)
                                    .step_down(4.0)
                                    .speed_rpm(8000.0)
                                    .feed_mm_min(1200.0)
                                    .coolant("flood");
                            });
                        });
                    });
            });

        let opts = CompileOptions {
            controller: Some("fanuc_mill".into()),
            mill3_post: Mill3PostOptions {
                emit_soft_jaw_subprograms: true,
                flip_arcs_on_neg_z: true,
                ..Default::default()
            },
            ..Default::default()
        };
        let res = compile_ast(&b.build(), &opts);
        assert!(res.ok, "{}", res.validation.format_human());
        let gv = res.gcode_verification.expect("gv present");
        assert!(gv.ok, "{:?}", gv.issues);
        assert_eq!(gv.programs_checked, 2);
        assert!(gv.programs.iter().any(|p| p.program_key == "setup_1_soft_jaws" && p.ok));
    }

    #[test]
    fn lathe_gcode_verifier_catches_g76_css_threading_and_chuck_crash() {
        let src = read_example("drive_shaft_lathe.cnc");
        let (_, exp_opt) = validate_source(&src);
        let exp = exp_opt.unwrap();
        let (opt_prog, _) = crate::optimizer::optimize_program(&exp, Some(true));
        let plan = crate::compiler_lathe::compile_lathe(&opt_prog);
        let opts = LathePostOptions {
            thread_cycle: Some(crate::motion::ThreadCycleMode::G76TwoLine),
            ..Default::default()
        };
        let (nc, _) =
            crate::post_lathe::post_lathe_with_options(&plan, "syntec_22ta", None, 5001, &opts)
                .unwrap();

        let clean = verify_lathe_gcode_with_options(
            &opt_prog,
            &plan,
            &CompiledGcode::Single(nc.clone()),
            "syntec_22ta",
            None,
            &opts,
            SimResolution::Standard,
        );
        assert!(clean.ok, "Clean G76 lathe failed: {:?}", clean.issues);

        let css_thread = nc.replacen("G97 S900 M03", "G96 S180 M03", 1);
        let rep = verify_lathe_gcode_with_options(
            &opt_prog,
            &plan,
            &CompiledGcode::Single(css_thread),
            "syntec_22ta",
            None,
            &opts,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G76")),
            "Expected CNC-GC02 threading in G96 CSS mode, got: {:?}",
            rep.issues
        );

        let jaw_crash = nc.replacen("Z-85.", "Z-96.", 1);
        let rep = verify_lathe_gcode_with_options(
            &opt_prog,
            &plan,
            &CompiledGcode::Single(jaw_crash),
            "syntec_22ta",
            None,
            &opts,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues
                .iter()
                .any(|i| i.code == "CNC-GC05" && i.rule.contains("workholding")),
            "Expected CNC-GC05 lathe chuck jaw collision, got: {:?}",
            rep.issues
        );
    }

    #[test]
    fn gcode_simulation_populates_lightweight_controller_modals() {
        // 3-Axis Mill: active_g_code, work_offset (delta-encoded), spindle_rpm, feed_mm_min, retract_mode
        let mill_src = read_example("sensor_bracket_mill3.cnc");
        let mill_res = compile_program_with_pickup_mode(
            &mill_src,
            Some("mitsubishi_m80"),
            None,
            None,
            Some(true),
            Some("standard"),
            None,
            None,
        );
        assert!(mill_res.ok, "{}", mill_res.validation.format_human());
        let mill_gsim = mill_res
            .gcode_verification
            .expect("gv")
            .gcode_simulation
            .expect("gcode_simulation");
        let s1 = &mill_gsim.setups[0];
        assert!(!s1.segments.is_empty());
        assert_eq!(s1.segments[0].work_offset.as_deref(), Some("G54"));
        let wo_count = s1.segments.iter().filter(|s| s.work_offset.is_some()).count();
        assert!(
            wo_count <= 2,
            "work_offset should be delta-encoded (got {wo_count} across {} segments)",
            s1.segments.len()
        );
        assert!(s1.segments.iter().any(|s| s.active_g_code.as_deref() == Some("G00")));
        assert!(s1.segments.iter().any(|s| s.active_g_code.as_deref() == Some("G01")));
        assert!(s1.segments.iter().any(|s| s.active_g_code.as_deref() == Some("G02") || s.active_g_code.as_deref() == Some("G03")));
        assert!(
            s1.segments.iter().any(|s| matches!(
                s.active_g_code.as_deref(),
                Some("G81" | "G83" | "G84")
            )),
            "Expected drill/tap canned cycle G-code on mill gcode_simulation"
        );
        assert!(
            s1.segments.iter().any(|s| matches!(s.retract_mode.as_deref(), Some("G98" | "G99"))),
            "Expected G98/G99 retract_mode on mill drill cycle moves"
        );
        assert!(s1.segments.iter().any(|s| s.spindle_rpm.unwrap_or(0.0) > 100.0));
        assert!(s1.segments.iter().any(|s| s.feed_mm_min.unwrap_or(0.0) > 10.0));

        // Lathe: G00/G01/G92 active_g_code, spindle_rpm, feed, and NO mill retract_mode on lathe
        let lathe_src = read_example("drive_shaft_lathe.cnc");
        let lathe_res = compile_program_with_pickup_mode(
            &lathe_src,
            Some("syntec_22ta"),
            None,
            None,
            Some(true),
            Some("standard"),
            None,
            None,
        );
        assert!(lathe_res.ok, "{}", lathe_res.validation.format_human());
        let lathe_gsim = lathe_res
            .gcode_verification
            .expect("gv")
            .gcode_simulation
            .expect("gcode_simulation");
        let ls = &lathe_gsim.setups[0];
        assert!(ls.segments.iter().any(|s| s.active_g_code.as_deref() == Some("G00")));
        assert!(ls.segments.iter().any(|s| s.active_g_code.as_deref() == Some("G01")));
        assert!(
            ls.segments.iter().any(|s| matches!(s.active_g_code.as_deref(), Some("G92" | "G76"))),
            "Expected G92/G76 threading active_g_code on lathe gcode_simulation"
        );
        assert!(ls.segments.iter().any(|s| s.spindle_rpm.unwrap_or(0.0) > 50.0));
        assert!(ls.segments.iter().any(|s| s.feed_mm_min.unwrap_or(0.0) > 0.0));
        assert!(
            ls.segments.iter().all(|s| s.retract_mode.is_none()),
            "Lathe segments must not confuse G98/G99 feed mode with mill drill retract_mode"
        );
    }

    #[test]
    fn fmt_modal_matches_half_to_even_post_formatting() {
        // Half-to-even ties at .xxx5 must match `post_mill3::fmt_num` (`format!("{v:.3}")`)
        // so modal coordinate suppression never desyncs (`CNC-GC04`).
        assert_eq!(fmt_modal(1.0005), format!("{:.3}", 1.0005_f64).trim_end_matches('0'));
        assert_eq!(fmt_modal(1.0025), "1.002");
        assert_eq!(fmt_modal(1.0035), "1.004");
        assert_eq!(fmt_modal(-0.0001), "0.");
        assert_eq!(fmt_modal(25.0), "25.");
    }
}
