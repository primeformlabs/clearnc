//! Independent Post-G-Code Parser, Modal Safety Validator, Motion-Equivalence Checker,
//! and G-Code-Driven Material/Crash Simulator for ClearNC.
//!
//! Closes the last-mile gap between ClearNC's internal `MotionPlan` and the actual
//! controller-specific G-code shipped to the machine:
//! - Parses emitted G-code independently (Mitsubishi M80, Fanuc Mill, Syntec 22TA, Fanuc Lathe,
//!   including Guided Macro B datum capture, G68/G69 coordinate rotation, and Renishaw G65 probe cycles).
//! - Validates controller modal state & safety invariants (`CNC-GC01`, `CNC-GC02`, `CNC-GC03`).
//! - Proves mathematical motion equivalence against the compiled `MotionPlan` (`CNC-GC04`).
//! - Feeds the replayed G-code motion stream directly through ClearNC's material-removal and
//!   workholding/stock/shank collision simulator (`CNC-GC05`), reporting exact 1-based G-code
//!   line numbers for every finding.

use std::collections::{BTreeMap, HashMap};

use serde::{Deserialize, Serialize};
use serde_json::json;

use crate::diagnostics::{Severity, SourceSpan, ValidationReport};
use crate::expander::{EvalVal, ExpandedProgram, ExpandedSetup};
use crate::motion::{MotionPlan, Move, SetupMotion};
use crate::simulate::{simulate_program_with_resolution, SimResolution, SimulationResult};
use crate::units::Dimension;
use crate::CompiledGcode;

const POS_TOL_MM: f64 = 0.015;
const ARC_RAD_TOL_MM: f64 = 0.05;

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
pub struct GcodeProgramSummary {
    pub program_key: String,
    pub kind: String,
    pub ok: bool,
    pub total_lines: usize,
    pub replayed_moves: usize,
    pub modal_errors: usize,
    pub equivalence_errors: usize,
    pub sim_collisions: usize,
    #[serde(default)]
    pub part_gouges: usize,
    pub max_deviation_mm: f64,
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
    pub programs: Vec<GcodeProgramSummary>,
    pub issues: Vec<GcodeVerifyIssue>,
    #[serde(default)]
    pub gouges: Vec<PartGougeFinding>,
    #[serde(skip)]
    pub gcode_simulation: Option<SimulationResult>,
}

impl GcodeVerificationReport {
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
            }
        }
    }
}

// ============================================================================
// G-CODE LINE LEXER & PARSER (ISO + MITSUBISHI COMMA WORDS + MACRO B)
// ============================================================================

#[derive(Debug, Clone, Default)]
struct ParsedLine {
    is_percent: bool,
    is_macro_b: bool,
    program_number: Option<u32>,
    comments: Vec<String>,
    g_codes: Vec<i32>,
    g_sub_codes: Vec<(i32, i32)>,
    m_codes: Vec<i32>,
    comma_words: Vec<(char, f64)>,
    x: Option<f64>,
    y: Option<f64>,
    z: Option<f64>,
    u: Option<f64>,
    w: Option<f64>,
    i: Option<f64>,
    j: Option<f64>,
    k: Option<f64>,
    l: Option<i64>,
    r: Option<f64>,
    f: Option<f64>,
    s: Option<f64>,
    t: Option<i64>,
    h: Option<i64>,
    d: Option<f64>,
    p: Option<f64>,
    q: Option<f64>,
    a: Option<f64>,
    b: Option<f64>,
    c: Option<f64>,
    has_macro_ref: bool,
}

impl ParsedLine {
    fn has_g(&self, code: i32) -> bool {
        self.g_codes.contains(&code)
    }
    fn has_g_sub(&self, major: i32, minor: i32) -> bool {
        self.g_sub_codes.contains(&(major, minor))
    }
    fn has_m(&self, code: i32) -> bool {
        self.m_codes.contains(&code)
    }
    fn has_comma_word(&self, letter: char) -> Option<f64> {
        let up = letter.to_ascii_uppercase();
        self.comma_words
            .iter()
            .find(|(c, _)| *c == up)
            .map(|(_, v)| *v)
    }
    fn has_axis_word(&self) -> bool {
        self.x.is_some()
            || self.y.is_some()
            || self.z.is_some()
            || self.u.is_some()
            || self.w.is_some()
    }
}

fn parse_gcode_line(
    line_no: usize,
    raw: &str,
    program_key: &str,
    setup_index: Option<usize>,
    issues: &mut Vec<GcodeVerifyIssue>,
) -> ParsedLine {
    let mut pl = ParsedLine::default();
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return pl;
    }
    if trimmed == "%" {
        pl.is_percent = true;
        return pl;
    }

    // Separate comments (...) and ;... from active NC code
    let mut code = String::with_capacity(trimmed.len());
    let mut chars = trimmed.chars().peekable();
    while let Some(ch) = chars.next() {
        if ch == '(' {
            let mut comment = String::new();
            let mut closed = false;
            for c2 in chars.by_ref() {
                if c2 == ')' {
                    closed = true;
                    break;
                }
                comment.push(c2);
            }
            if !closed {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC01".into(),
                    severity: Severity::Error,
                    rule: "gcode_syntax_error".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Unclosed parenthetical comment '(' in G-code block.".into(),
                    hint: Some("Close every '(' comment with a matching ')'.".into()),
                    setup_index,
                    source_line: None,
                });
            }
            pl.comments.push(comment.trim().to_string());
            code.push(' ');
        } else if ch == ';' {
            let rest: String = chars.collect();
            if !rest.trim().is_empty() {
                pl.comments.push(rest.trim().to_string());
            }
            break;
        } else {
            code.push(ch);
        }
    }

    let code_trim = code.trim();
    if code_trim.is_empty() {
        return pl;
    }

    // Macro B variable assignment (`#101=...`, `#3006=1`) or conditional (`IF [...] THEN ...`)
    if code_trim.starts_with('#') || code_trim.to_ascii_uppercase().starts_with("IF ") || code_trim.to_ascii_uppercase().starts_with("IF[") {
        pl.is_macro_b = true;
        return pl;
    }

    let bytes = code.as_bytes();
    let mut idx = 0usize;
    while idx < bytes.len() {
        while idx < bytes.len() && bytes[idx].is_ascii_whitespace() {
            idx += 1;
        }
        if idx >= bytes.len() {
            break;
        }

        let is_comma_word = bytes[idx] == b',';
        if is_comma_word {
            idx += 1;
            if idx >= bytes.len() || !bytes[idx].is_ascii_alphabetic() {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC01".into(),
                    severity: Severity::Error,
                    rule: "gcode_syntax_error".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Malformed comma-prefixed word in G-code block.".into(),
                    hint: None,
                    setup_index,
                    source_line: None,
                });
                break;
            }
        }

        if !bytes[idx].is_ascii_alphabetic() {
            let bad = bytes[idx] as char;
            issues.push(GcodeVerifyIssue {
                code: "CNC-GC01".into(),
                severity: Severity::Error,
                rule: "gcode_syntax_error".into(),
                program_key: program_key.into(),
                gcode_line: line_no,
                message: format!("Unexpected token starting with '{bad}' in G-code block."),
                hint: Some("Every G-code word must start with an address letter followed by a number.".into()),
                setup_index,
                source_line: None,
            });
            break;
        }

        let letter = (bytes[idx] as char).to_ascii_uppercase();
        idx += 1;

        // Allow Macro B variable reference on an address word (e.g., `X#101`, `R#189`)
        if idx < bytes.len() && bytes[idx] == b'#' {
            idx += 1;
            let var_start = idx;
            while idx < bytes.len() && bytes[idx].is_ascii_digit() {
                idx += 1;
            }
            if idx == var_start {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC01".into(),
                    severity: Severity::Error,
                    rule: "gcode_syntax_error".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Malformed Macro B variable reference on '{letter}#'."),
                    hint: None,
                    setup_index,
                    source_line: None,
                });
            } else {
                pl.has_macro_ref = true;
            }
            continue;
        }

        let num_start = idx;
        if idx < bytes.len() && (bytes[idx] == b'+' || bytes[idx] == b'-') {
            idx += 1;
        }
        let mut saw_digit = false;
        while idx < bytes.len() && bytes[idx].is_ascii_digit() {
            saw_digit = true;
            idx += 1;
        }
        if idx < bytes.len() && bytes[idx] == b'.' {
            idx += 1;
            while idx < bytes.len() && bytes[idx].is_ascii_digit() {
                saw_digit = true;
                idx += 1;
            }
        }
        if !saw_digit {
            issues.push(GcodeVerifyIssue {
                code: "CNC-GC01".into(),
                severity: Severity::Error,
                rule: "gcode_syntax_error".into(),
                program_key: program_key.into(),
                gcode_line: line_no,
                message: format!("Address word '{letter}' is missing a numeric value."),
                hint: None,
                setup_index,
                source_line: None,
            });
            continue;
        }

        let num_str = &code[num_start..idx];
        let Ok(val) = num_str.parse::<f64>() else {
            issues.push(GcodeVerifyIssue {
                code: "CNC-GC01".into(),
                severity: Severity::Error,
                rule: "gcode_syntax_error".into(),
                program_key: program_key.into(),
                gcode_line: line_no,
                message: format!("Invalid numeric value '{num_str}' on address '{letter}'."),
                hint: None,
                setup_index,
                source_line: None,
            });
            continue;
        };

        if is_comma_word {
            pl.comma_words.push((letter, val));
            continue;
        }

        match letter {
            'O' => pl.program_number = Some(val.round().max(0.0) as u32),
            'N' => {}
            'G' => {
                if (val - val.round()).abs() < 1e-4 {
                    pl.g_codes.push(val.round() as i32);
                } else if (val * 10.0 - (val * 10.0).round()).abs() < 1e-4 {
                    let scaled = (val * 10.0).round() as i32;
                    pl.g_sub_codes.push((scaled / 10, scaled % 10));
                } else {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC01".into(),
                        severity: Severity::Error,
                        rule: "gcode_syntax_error".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Unsupported fractional G-code G{num_str}."),
                        hint: None,
                        setup_index,
                        source_line: None,
                    });
                }
            }
            'M' => pl.m_codes.push(val.round() as i32),
            'X' => pl.x = Some(val),
            'Y' => pl.y = Some(val),
            'Z' => pl.z = Some(val),
            'U' => pl.u = Some(val),
            'W' => pl.w = Some(val),
            'I' => pl.i = Some(val),
            'J' => pl.j = Some(val),
            'K' => pl.k = Some(val),
            'L' => pl.l = Some(val.round() as i64),
            'R' => pl.r = Some(val),
            'F' => pl.f = Some(val),
            'S' => pl.s = Some(val),
            'T' => pl.t = Some(val.round() as i64),
            'H' => pl.h = Some(val.round() as i64),
            'D' => pl.d = Some(val),
            'P' => pl.p = Some(val),
            'Q' => pl.q = Some(val),
            'A' => pl.a = Some(val),
            'B' => pl.b = Some(val),
            'C' => pl.c = Some(val),
            _ => {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC01".into(),
                    severity: Severity::Error,
                    rule: "gcode_syntax_error".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Unrecognized G-code address word '{letter}{num_str}'."),
                    hint: None,
                    setup_index,
                    source_line: None,
                });
            }
        }
    }

    pl
}

fn parse_step_comment(comments: &[String]) -> Option<(usize, String)> {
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

fn parse_setup_comment(comments: &[String]) -> Option<usize> {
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

fn build_pocket_map(
    plan: &MotionPlan,
    tooling_map: Option<&HashMap<String, usize>>,
) -> HashMap<String, usize> {
    let mut map = HashMap::new();
    for (idx, tname) in plan.tools_used.iter().enumerate() {
        let pk = tooling_map.and_then(|m| m.get(tname).copied()).unwrap_or(idx + 1);
        map.insert(tname.clone(), pk);
    }
    map
}

fn resolve_tool_name(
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

fn q_val(v: Option<&EvalVal>, dims: &[Dimension]) -> Option<f64> {
    let q = v?.as_qty()?;
    if dims.is_empty() || dims.contains(&q.dimension) {
        Some(q.value)
    } else {
        None
    }
}

fn r3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

fn fmt_modal(v: f64) -> String {
    let r = (v * 1000.0).round() / 1000.0;
    if r == 0.0 {
        return "0.".into();
    }
    let s = format!("{r:.3}");
    s.trim_end_matches('0').to_string()
}

// ============================================================================
// TOP-LEVEL ORCHESTRATOR
// ============================================================================

pub fn verify_compiled_gcode(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    resolution: SimResolution,
) -> GcodeVerificationReport {
    let mut report = match prog.flavor.as_str() {
        "mill_3axis" => verify_mill_gcode(prog, plan, gcode, controller, tooling_map, resolution),
        "mill_5axis" => verify_mill5_gcode(prog, plan, gcode, controller, tooling_map, resolution),
        "mill_turn" => verify_millturn_gcode(prog, plan, gcode, controller, tooling_map, resolution),
        "lathe" => verify_lathe_gcode(prog, plan, gcode, controller, tooling_map, resolution),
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
            programs: Vec::new(),
            issues: Vec::new(),
            gouges: Vec::new(),
            gcode_simulation: None,
        },
    };

    // Run Finished-Part Gouge Verification (`CNC-GC06`) across all supported flavors.
    let (gouge_issues, gouge_findings) =
        crate::gouge_verify::verify_finished_part_gouges(prog, plan, gcode, tooling_map);
    if !gouge_findings.is_empty() {
        for f in &gouge_findings {
            if let Some(ps) = report.programs.iter_mut().find(|p| p.program_key == f.program_key) {
                ps.part_gouges += 1;
                ps.ok = false;
            }
        }
        report.part_gouges_total = gouge_findings.len();
        report.gouges = gouge_findings;
        report.issues.extend(gouge_issues);
        report.error_count = report.issues.iter().filter(|i| i.severity == Severity::Error).count();
        report.warning_count = report.issues.iter().filter(|i| i.severity == Severity::Warning).count();
        report.ok = report.error_count == 0 && report.programs.iter().all(|p| p.ok);
    }

    report
}

// ============================================================================
// 3-AXIS MILLING G-CODE REPLAY, EQUIVALENCE & CRASH VERIFICATION
// ============================================================================

#[derive(Debug, Clone)]
enum MillReplayEvent {
    ToolChange { line: usize, t: usize, h: Option<usize> },
    Pause { line: usize },
    GuidedDatum { line: usize },
    ProbeOn { line: usize },
    ProbeOff { line: usize },
    ProbeMove { line: usize, x: f64, y: f64, z: f64 },
    ProbeCycle { line: usize, p_code: i32 },
    G68On { line: usize },
    G69Cancel { line: usize },
    Rapid { line: usize, x: f64, y: f64, z: f64 },
    Linear { line: usize, x: f64, y: f64, z: f64 },
    Arc { line: usize, cw: bool, x: f64, y: f64, z: f64 },
    Tap { line: usize, x: f64, y: f64, z: f64, r: f64 },
}

impl MillReplayEvent {
    fn line(&self) -> usize {
        match *self {
            Self::ToolChange { line, .. }
            | Self::Pause { line }
            | Self::GuidedDatum { line }
            | Self::ProbeOn { line }
            | Self::ProbeOff { line }
            | Self::ProbeMove { line, .. }
            | Self::ProbeCycle { line, .. }
            | Self::G68On { line }
            | Self::G69Cancel { line }
            | Self::Rapid { line, .. }
            | Self::Linear { line, .. }
            | Self::Arc { line, .. }
            | Self::Tap { line, .. } => line,
        }
    }
    fn label(&self) -> &'static str {
        match self {
            Self::ToolChange { .. } => "tool_change (M06)",
            Self::Pause { .. } => "pause (M00)",
            Self::GuidedDatum { .. } => "guided_datum (G10 L2)",
            Self::ProbeOn { .. } => "probe_on (G65 P9832)",
            Self::ProbeOff { .. } => "probe_off (G65 P9833)",
            Self::ProbeMove { .. } => "probe_move (G65 P9810)",
            Self::ProbeCycle { .. } => "probe_cycle (G65)",
            Self::G68On { .. } => "coord_rotation (G68)",
            Self::G69Cancel { .. } => "coord_rotation_cancel (G69)",
            Self::Rapid { .. } => "rapid (G00)",
            Self::Linear { .. } => "linear (G01)",
            Self::Arc { cw: true, .. } => "arc_cw (G02)",
            Self::Arc { cw: false, .. } => "arc_ccw (G03)",
            Self::Tap { .. } => "rigid_tap (G84)",
        }
    }
}

pub fn verify_mill_gcode(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    resolution: SimResolution,
) -> GcodeVerificationReport {
    let pocket_map = build_pocket_map(plan, tooling_map);
    let all_tool_names: Vec<String> = prog.tools.keys().cloned().collect();

    let nc_map: BTreeMap<String, String> = match gcode {
        CompiledGcode::Setups(m) => m.clone(),
        CompiledGcode::Single(s) => {
            let mut m = BTreeMap::new();
            m.insert("setup_1".into(), s.clone());
            m
        }
    };

    let mut all_issues: Vec<GcodeVerifyIssue> = Vec::new();
    let mut prog_summaries: Vec<GcodeProgramSummary> = Vec::new();
    let mut replayed_setups: Vec<SetupMotion> = Vec::new();
    let mut setup_key_by_idx: HashMap<usize, String> = HashMap::new();
    let mut total_replayed_moves = 0usize;
    let mut global_max_dev = 0.0f64;

    for (prog_key, nc_text) in &nc_map {
        let setup_idx = parse_setup_key(prog_key).unwrap_or(1);
        setup_key_by_idx.insert(setup_idx, prog_key.clone());
        let expected_setup = plan.setups.iter().find(|s| s.index == setup_idx);
        let exp_setup = prog.setups.get(setup_idx.saturating_sub(1));

        let (summary, mut issues, replayed_sm) = replay_and_verify_mill_setup(
            prog_key,
            nc_text,
            controller,
            setup_idx,
            prog,
            exp_setup,
            expected_setup,
            &pocket_map,
            &all_tool_names,
        );
        total_replayed_moves += summary.replayed_moves;
        global_max_dev = global_max_dev.max(summary.max_deviation_mm);
        prog_summaries.push(summary);
        all_issues.append(&mut issues);
        replayed_setups.push(replayed_sm);
    }

    replayed_setups.sort_by_key(|s| s.index);

    let replayed_plan = MotionPlan {
        program_name: plan.program_name.clone(),
        flavor: plan.flavor.clone(),
        material: plan.material.clone(),
        tools_used: plan.tools_used.clone(),
        setups: replayed_setups,
    };

    let gcode_sim = if !replayed_plan.setups.is_empty() && !prog.setups.is_empty() {
        let sim = simulate_program_with_resolution(prog, &replayed_plan, resolution);
        for c in &sim.collisions {
            let pkey = setup_key_by_idx
                .get(&c.setup_index)
                .cloned()
                .unwrap_or_else(|| format!("setup_{}", c.setup_index));
            if let Some(ps) = prog_summaries.iter_mut().find(|p| p.program_key == pkey) {
                ps.sim_collisions += 1;
                ps.ok = false;
            }
            all_issues.push(GcodeVerifyIssue {
                code: "CNC-GC05".into(),
                severity: Severity::Error,
                rule: format!("gcode_{}", c.kind),
                program_key: pkey,
                gcode_line: c.source_line,
                message: format!("[G-code Replay {}] {}", c.code, c.message),
                hint: Some(
                    "Emitted G-code caused a simulated crash against stock, tool shank, or workholding."
                        .into(),
                ),
                setup_index: Some(c.setup_index),
                source_line: None,
            });
        }
        Some(sim)
    } else {
        None
    };

    finalize_report(
        controller,
        &prog.flavor,
        total_replayed_moves,
        global_max_dev,
        prog_summaries,
        all_issues,
        gcode_sim,
    )
}

#[allow(clippy::too_many_arguments)]
fn replay_and_verify_mill_setup(
    program_key: &str,
    nc_text: &str,
    controller: &str,
    setup_idx: usize,
    prog: &ExpandedProgram,
    exp_setup: Option<&ExpandedSetup>,
    expected_setup: Option<&SetupMotion>,
    pocket_map: &HashMap<String, usize>,
    all_tool_names: &[String],
) -> (GcodeProgramSummary, Vec<GcodeVerifyIssue>, SetupMotion) {
    let mut issues: Vec<GcodeVerifyIssue> = Vec::new();
    let lines: Vec<&str> = nc_text.lines().collect();

    let retract_z = exp_setup
        .and_then(|s| q_val(s.safety.get("retract_z"), &[Dimension::Length]))
        .unwrap_or(25.0);
    let setup_has_clamp_swap = exp_setup.is_some_and(|s| {
        s.steps
            .iter()
            .any(|st| st.ops.iter().any(|op| op.kind == "clamp_swap"))
    });
    let orientation = expected_setup
        .map(|s| s.orientation.clone())
        .or_else(|| exp_setup.map(|s| s.orientation.clone()))
        .unwrap_or_else(|| "+Z".into());

    let stock_half_xy: Option<(f64, f64)> = match prog.stock.get("size") {
        Some(EvalVal::Tuple(t)) if t.len() == 3 => Some((
            t[0].as_qty().map(|q| q.value / 2.0).unwrap_or(50.0),
            t[1].as_qty().map(|q| q.value / 2.0).unwrap_or(50.0),
        )),
        _ => None,
    };

    let mut saw_o = false;
    let mut saw_m30 = false;
    let mut metric_g21 = false;
    let mut plane_g17 = false;
    let mut abs_g90 = false;
    let mut active_work_offset: Option<String> = None;
    let mut active_g52: [f64; 3] = [0.0, 0.0, 0.0];
    let mut saw_g52_cancel = false;
    let mut g68_active = false;
    let mut g05_active = false;
    let mut probe_active = false;

    let mut active_tool_t: Option<usize> = None;
    let mut staged_tool_t: Option<usize> = None;
    let mut active_tool_name: Option<String> = None;
    let mut h_active = false;
    let mut spindle_on = false;
    let mut feed: Option<f64> = None;
    let mut motion_mode: Option<i32> = None;
    let mut m29_pending = false;
    let mut in_canned_cycle = false;
    let mut z_at_home = false;

    let machine_profile = crate::machines::resolve_machine(controller);
    let require_g52_cancel = machine_profile
        .as_ref()
        .map(|m| m.options.emit_g52_reset)
        .unwrap_or(controller == "mitsubishi_m80");
    let tap_style = machine_profile
        .as_ref()
        .map(|m| m.options.rigid_tap_style)
        .unwrap_or_else(|| {
            if matches!(controller, "fanuc_mill" | "mazak_matrix_nexus2") {
                crate::machines::RigidTapStyle::FanucM29
            } else {
                crate::machines::RigidTapStyle::MitsubishiCommaR1
            }
        });

    let mut cur_x = 0.0f64;
    let mut cur_y = 0.0f64;
    let mut cur_z = retract_z;

    let mut cur_step_index = 1usize;
    let mut cur_step_title = String::from("G-code Replay");

    let mut events: Vec<MillReplayEvent> = Vec::new();
    let mut sim_moves: Vec<Move> = Vec::new();

    for (idx0, raw) in lines.iter().enumerate() {
        let line_no = idx0 + 1;
        let pl = parse_gcode_line(line_no, raw, program_key, Some(setup_idx), &mut issues);

        if let Some((si, st)) = parse_step_comment(&pl.comments) {
            cur_step_index = si;
            cur_step_title = st;
        }
        if pl.is_macro_b {
            continue;
        }
        if pl.program_number.is_some() {
            saw_o = true;
        }

        if let Some(f) = pl.f {
            feed = Some(f);
        }
        if pl.has_m(29) {
            m29_pending = true;
            spindle_on = true;
        }
        if pl.has_m(3) || pl.has_m(4) {
            if probe_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Spindle start (M03/M04) issued while touch probe is active!".into(),
                    hint: Some("Turn off and unload the touch probe (G65 P9833 + M06) before starting spindle.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            spindle_on = true;
        }
        if pl.has_m(5) {
            spindle_on = false;
        }

        if pl.has_m(30) {
            saw_m30 = true;
            if in_canned_cycle {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Program ended (M30) while canned cycle G84 was still active (missing G80).".into(),
                    hint: Some("Emit G80 to cancel the tapping/drilling cycle before M30.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if probe_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Program ended (M30) while touch probe remained active (missing G65 P9833).".into(),
                    hint: Some("Switch off probe with G65 P9833 before program end.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if g68_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Active G68 coordinate rotation was not cancelled with G69 before M30.".into(),
                    hint: Some("Always cancel G68 rotation with G69 before ending the setup.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if g05_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "High-speed contour smoothing (G05 / G05.1 / G187) was not cancelled before M30.".into(),
                    hint: Some("Always cancel high-speed smoothing (G05 P0, G05.1 Q0, or G187) before M30.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if active_g52.iter().any(|&v| v.abs() > 1e-4) {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Active G52 shift was not cancelled with G52 X0. Y0. Z0. before M30.".into(),
                    hint: Some("Emit G52 X0. Y0. Z0. before M30.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if require_g52_cancel && !saw_g52_cancel {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Mitsubishi M80 program is missing G52 X0. Y0. Z0. safety cancel.".into(),
                    hint: Some("Emit G52 X0. Y0. Z0. at header and before M30 on Mitsubishi M80.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if spindle_on {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Spindle was not stopped with M05 before M30.".into(),
                    hint: Some("Emit M05 before M30.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            continue;
        }

        for &g in &pl.g_codes {
            match g {
                21 => metric_g21 = true,
                17 => plane_g17 = true,
                90 => abs_g90 = true,
                91 => abs_g90 = false,
                49 => h_active = false,
                54..=59 => active_work_offset = Some(format!("G{g}")),
                80 => {
                    in_canned_cycle = false;
                    motion_mode = Some(80);
                }
                0 | 1 | 2 | 3 | 84 => motion_mode = Some(g),
                _ => {}
            }
        }

        // G10 L2 P.. datum write (Guided Macro B or two-hole probe)
        if pl.has_g(10) {
            if pl.l == Some(2) {
                events.push(MillReplayEvent::GuidedDatum { line: line_no });
            }
            continue;
        }

        // G68 / G69 coordinate rotation
        if pl.has_g(68) {
            g68_active = true;
            events.push(MillReplayEvent::G68On { line: line_no });
            continue;
        }
        if pl.has_g(69) {
            g68_active = false;
            events.push(MillReplayEvent::G69Cancel { line: line_no });
            continue;
        }

        // G65 Renishaw touch-probe macro cycles
        if pl.has_g(65) {
            let p_code = pl.p.map(|v| v.round() as i32).unwrap_or(0);
            if spindle_on {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Touch-probe macro G65 P{p_code} executed while spindle is spinning!"),
                    hint: Some("Stop spindle (M05) before activating or running any touch-probe macro.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            match p_code {
                9832 => {
                    probe_active = true;
                    events.push(MillReplayEvent::ProbeOn { line: line_no });
                }
                9833 => {
                    probe_active = false;
                    events.push(MillReplayEvent::ProbeOff { line: line_no });
                }
                9810 => {
                    if !probe_active {
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_unsafe_modal_state".into(),
                            program_key: program_key.into(),
                            gcode_line: line_no,
                            message: "Protected probe move G65 P9810 executed before probe-on (G65 P9832).".into(),
                            hint: None,
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    let nx = pl.x.unwrap_or(cur_x);
                    let ny = pl.y.unwrap_or(cur_y);
                    let nz = pl.z.unwrap_or(cur_z);
                    cur_x = nx;
                    cur_y = ny;
                    cur_z = nz;
                    z_at_home = false;
                    events.push(MillReplayEvent::ProbeMove {
                        line: line_no,
                        x: nx,
                        y: ny,
                        z: nz,
                    });
                }
                9811 | 9812 | 9814 | 9823 | 9843 => {
                    if !probe_active {
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_unsafe_modal_state".into(),
                            program_key: program_key.into(),
                            gcode_line: line_no,
                            message: format!("Probe measurement G65 P{p_code} executed before probe-on (G65 P9832)."),
                            hint: None,
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    events.push(MillReplayEvent::ProbeCycle {
                        line: line_no,
                        p_code,
                    });
                }
                _ => {}
            }
            continue;
        }

        // G52 local coordinate shift
        if pl.has_g(52) {
            let sx = pl.x.unwrap_or(0.0);
            let sy = pl.y.unwrap_or(0.0);
            let sz = pl.z.unwrap_or(0.0);
            active_g52 = [sx, sy, sz];
            if sx.abs() <= 1e-4 && sy.abs() <= 1e-4 && sz.abs() <= 1e-4 {
                saw_g52_cancel = true;
            }
            continue;
        }

        // G28 home return
        if pl.has_g(28) {
            if pl.z.is_some() {
                z_at_home = true;
                cur_z = retract_z;
            }
            continue;
        }

        // High-speed contour control smoothing:
        // - Mazak Matrix Nexus 2: G05 P2 on, G05 P0 off
        // - FANUC AICC / Makino SGI.5: G05.1 Q1 on, G05.1 Q0 off
        // - Haas NGC: G187 P2 on, G187 (no P) off
        if pl.has_g(5) {
            let p_val = pl.p.map(|v| v.round() as i32).unwrap_or(0);
            g05_active = p_val > 0;
            continue;
        }
        if pl.has_g_sub(5, 1) {
            let q_val = pl.q.map(|v| v.round() as i32).unwrap_or(0);
            g05_active = q_val > 0;
            continue;
        }
        if pl.has_g(187) {
            g05_active = pl.p.is_some();
            continue;
        }

        // G04 dwell
        if pl.has_g(4) {
            let valid_dwell = pl.x.is_some_and(|v| v >= 0.0) || pl.p.is_some_and(|v| v >= 0.0);
            if !valid_dwell {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "G04 dwell block is missing a non-negative X or P duration.".into(),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            continue;
        }

        // G43 tool length offset
        if pl.has_g(43) {
            if let Some(h) = pl.h.filter(|&v| v > 0) {
                h_active = true;
                if let Some(MillReplayEvent::ToolChange { h: ev_h, .. }) = events.last_mut() {
                    if ev_h.is_none() {
                        *ev_h = Some(h as usize);
                    }
                }
            } else {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "G43 tool length compensation is missing a valid positive H register.".into(),
                    hint: Some("Emit G43 H<offset> immediately after T<tool> M06.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            continue;
        }

        // Pre-staged tool selection
        if pl.t.is_some() && !pl.has_m(6) {
            if let Some(t) = pl.t.filter(|&v| v > 0) {
                staged_tool_t = Some(t as usize);
            }
        }

        // M06 tool change
        if pl.has_m(6) {
            if g05_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Tool change M06 issued while G05 P2 high-speed smoothing is still active.".into(),
                    hint: Some("Cancel high-speed smoothing with G05 P0 before M06.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if !z_at_home {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Tool change M06 issued without preceding safe Z home retract (G91 G28 Z0.).".into(),
                    hint: Some("Retract spindle to machine home with G91 G28 Z0. before M06.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            let t_num = pl
                .t
                .filter(|&v| v > 0)
                .map(|v| v as usize)
                .or(staged_tool_t.take())
                .unwrap_or(0);
            if t_num == 0 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Tool change M06 is missing a valid T<pocket> number.".into(),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            } else {
                active_tool_t = Some(t_num);
                h_active = false;
                active_tool_name = resolve_tool_name(t_num, &pl.comments, pocket_map, all_tool_names);
                events.push(MillReplayEvent::ToolChange {
                    line: line_no,
                    t: t_num,
                    h: None,
                });
                sim_moves.push(Move {
                    kind: "tool_change".into(),
                    tool_name: active_tool_name.clone(),
                    setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    op_kind: "tool_change".into(),
                    source_line: line_no,
                    ..Default::default()
                });
            }
            continue;
        }

        // M00 operator pause / clamp swap / reclamp
        if pl.has_m(0) {
            if g05_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Program pause M00 issued while G05 P2 high-speed smoothing is still active.".into(),
                    hint: Some("Cancel high-speed smoothing with G05 P0 before M00.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if !z_at_home {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Program pause M00 issued without preceding safe Z retract (G91 G28 Z0.).".into(),
                    hint: Some("Always retract Z to home before pausing for operator action.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            events.push(MillReplayEvent::Pause { line: line_no });
            let reason = pl.comments.first().cloned().unwrap_or_else(|| "M00".into());
            let is_clamp_swap = setup_has_clamp_swap
                || reason.to_ascii_uppercase().contains("CLAMP")
                || cur_step_title.to_ascii_uppercase().contains("CLAMP");
            sim_moves.push(Move {
                kind: "pause".into(),
                setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                step_index: cur_step_index,
                step_title: cur_step_title.clone(),
                op_kind: if is_clamp_swap { "clamp_swap".into() } else { "pause".into() },
                source_line: line_no,
                meta: json!({ "reason": reason }),
                ..Default::default()
            });
            continue;
        }

        // Rigid tapping cycle (G84)
        if pl.has_g(84) {
            in_canned_cycle = true;
            if g05_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Rigid tap cycle G84 executed while G05 P2 high-speed smoothing is active.".into(),
                    hint: Some("Cancel high-speed smoothing with G05 P0 before canned cycles.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if !abs_g90 || !metric_g21 || !plane_g17 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Rigid tap cycle G84 executed without G21/G17/G90 safety modes active.".into(),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if !h_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Rigid tap cycle G84 executed without active G43 H.. tool length offset.".into(),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if tap_style == crate::machines::RigidTapStyle::FanucM29 && !m29_pending {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Rigid tap G84 is missing preceding M29 S.. spindle synchronization.".into(),
                    hint: Some("Emit M29 S<rpm> immediately before G84 on Fanuc and Mazak Matrix Nexus 2 controllers.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if tap_style == crate::machines::RigidTapStyle::MitsubishiCommaR1 && pl.has_comma_word('R').is_none() {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Mitsubishi M80 rigid tap G84 is missing ',R1' rigid sync word.".into(),
                    hint: Some("Include ,R1 on G84 blocks for Mitsubishi M80 rigid tapping.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if feed.unwrap_or(0.0) <= 0.0 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Rigid tap G84 has missing or zero feed/pitch F value.".into(),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            m29_pending = false;

            let tx = pl.x.unwrap_or(cur_x);
            let ty = pl.y.unwrap_or(cur_y);
            let tz = pl.z.unwrap_or(cur_z);
            let r_plane = pl.r.unwrap_or(cur_z);
            z_at_home = false;

            events.push(MillReplayEvent::Tap {
                line: line_no,
                x: tx,
                y: ty,
                z: tz,
                r: r_plane,
            });
            sim_moves.push(Move {
                kind: "cycle_tap".into(),
                x: Some(tx),
                y: Some(ty),
                z: Some(tz),
                feed,
                tool_name: active_tool_name.clone(),
                setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                step_index: cur_step_index,
                step_title: cur_step_title.clone(),
                op_kind: "tap".into(),
                source_line: line_no,
                meta: json!({ "r_plane_mm": r_plane }),
                ..Default::default()
            });
            cur_x = tx;
            cur_y = ty;
            cur_z = r_plane;
            continue;
        }

        // Standard motion blocks: G00, G01, G02, G03
        let is_motion_g = pl.g_codes.iter().any(|g| matches!(g, 0 | 1 | 2 | 3));
        if is_motion_g || (pl.has_axis_word() && matches!(motion_mode, Some(0 | 1 | 2 | 3))) {
            let mode = pl
                .g_codes
                .iter()
                .rev()
                .find(|g| matches!(g, 0 | 1 | 2 | 3))
                .copied()
                .or(motion_mode)
                .unwrap_or(0);

            if in_canned_cycle {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Motion G{mode:02} issued while canned cycle G84 is still active (missing G80)."),
                    hint: Some("Cancel canned cycles with G80 before issuing G00/G01/G02/G03.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }

            if !abs_g90 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Motion G{mode:02} executed in incremental G91 mode (missing G90 after G28)."),
                    hint: Some("Restore G90 absolute positioning immediately after G91 G28 Z0.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }

            let next_x = if abs_g90 { pl.x.unwrap_or(cur_x) } else { cur_x + pl.x.unwrap_or(0.0) };
            let next_y = if abs_g90 { pl.y.unwrap_or(cur_y) } else { cur_y + pl.y.unwrap_or(0.0) };
            let next_z = if abs_g90 { pl.z.unwrap_or(cur_z) } else { cur_z + pl.z.unwrap_or(0.0) };

            if pl.z.is_some() {
                z_at_home = false;
            }

            if mode != 0 {
                if probe_active {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Cutting move G{mode:02} issued while touch probe is active!"),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if !metric_g21 || !plane_g17 {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Cutting move G{mode:02} executed before G21/G17 safety header."),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if active_tool_t.is_none() || !h_active {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Cutting move G{mode:02} executed without active G43 tool length offset."),
                        hint: Some("Activate tool length compensation (G43 H..) after tool change before cutting.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if !spindle_on {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Cutting move G{mode:02} executed while spindle is stopped."),
                        hint: Some("Start spindle (S.. M03) before any feed/arc cut.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if feed.unwrap_or(0.0) <= 0.0 {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Cutting move G{mode:02} has missing or zero feedrate F."),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
            }

            if mode == 2 || mode == 3 {
                validate_mill_arc(
                    line_no,
                    program_key,
                    setup_idx,
                    cur_x,
                    cur_y,
                    next_x,
                    next_y,
                    pl.i,
                    pl.j,
                    pl.r,
                    &mut issues,
                );
            }

            match mode {
                0 => events.push(MillReplayEvent::Rapid { line: line_no, x: next_x, y: next_y, z: next_z }),
                1 => events.push(MillReplayEvent::Linear { line: line_no, x: next_x, y: next_y, z: next_z }),
                2 | 3 => events.push(MillReplayEvent::Arc {
                    line: line_no,
                    cw: mode == 2,
                    x: next_x,
                    y: next_y,
                    z: next_z,
                }),
                _ => {}
            }

            let tool_type = active_tool_name
                .as_deref()
                .and_then(|n| prog.tools.get(n))
                .and_then(|tf| tf.get("type"))
                .and_then(EvalVal::as_str)
                .unwrap_or("");
            let tool_r = active_tool_name
                .as_deref()
                .and_then(|n| prog.tools.get(n))
                .and_then(|tf| q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter]))
                .unwrap_or(10.0)
                / 2.0;

            let near_stock_edge = stock_half_xy.is_some_and(|(hx, hy)| {
                next_x.abs() >= (hx - tool_r - 2.0) || next_y.abs() >= (hy - tool_r - 2.0)
            });

            let op_kind = if mode == 0 {
                "rapid"
            } else if matches!(tool_type, "flat_end_mill" | "ball_end_mill") {
                if near_stock_edge || cur_step_title.to_ascii_uppercase().contains("OUTER") {
                    "profile_outside"
                } else {
                    "pocket"
                }
            } else if matches!(tool_type, "twist_drill" | "spot_drill") {
                "drill"
            } else if tool_type == "face_mill" {
                "face_mill"
            } else {
                "cut"
            };

            let sim_kind = match mode {
                0 => "rapid",
                1 => "linear",
                2 => "arc_cw",
                3 => "arc_ccw",
                _ => "linear",
            };

            // Skip simulating probe-stylus retract rapids as cutter rapids
            let is_probe_tool = tool_type == "touch_probe" || tool_type == "probe";
            if !is_probe_tool {
                sim_moves.push(Move {
                    kind: sim_kind.into(),
                    x: Some(next_x),
                    y: Some(next_y),
                    z: Some(next_z),
                    i: pl.i,
                    j: pl.j,
                    r: pl.r,
                    feed,
                    tool_name: active_tool_name.clone(),
                    setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    op_kind: op_kind.into(),
                    source_line: line_no,
                    ..Default::default()
                });
            }

            cur_x = next_x;
            cur_y = next_y;
            cur_z = next_z;
        }
    }

    if !saw_o {
        issues.push(GcodeVerifyIssue {
            code: "CNC-GC01".into(),
            severity: Severity::Error,
            rule: "gcode_syntax_error".into(),
            program_key: program_key.into(),
            gcode_line: 1,
            message: "G-code program is missing an O<number> program header.".into(),
            hint: None,
            setup_index: Some(setup_idx),
            source_line: None,
        });
    }
    if !saw_m30 {
        issues.push(GcodeVerifyIssue {
            code: "CNC-GC01".into(),
            severity: Severity::Error,
            rule: "gcode_syntax_error".into(),
            program_key: program_key.into(),
            gcode_line: lines.len().max(1),
            message: "G-code program is missing an M30 program-end block.".into(),
            hint: None,
            setup_index: Some(setup_idx),
            source_line: None,
        });
    }

    let modal_errors = issues.iter().filter(|i| i.severity == Severity::Error).count();

    let mut max_dev = 0.0f64;
    let eq_start = issues.len();
    if let Some(exp) = expected_setup {
        if active_work_offset.as_deref() != Some(exp.work_offset.as_str()) {
            issues.push(GcodeVerifyIssue {
                code: "CNC-GC04".into(),
                severity: Severity::Error,
                rule: "gcode_motion_mismatch".into(),
                program_key: program_key.into(),
                gcode_line: 1,
                message: format!(
                    "Work offset mismatch: G-code selected {:?}, expected '{}'.",
                    active_work_offset, exp.work_offset
                ),
                hint: Some("Verify setup work_offset in post-processor.".into()),
                setup_index: Some(setup_idx),
                source_line: None,
            });
        }

        let expected_events = expand_expected_mill_events(exp, retract_z, pocket_map);
        max_dev = compare_mill_events(program_key, setup_idx, &expected_events, &events, &mut issues);
    }
    let equivalence_errors = issues[eq_start..]
        .iter()
        .filter(|i| i.severity == Severity::Error)
        .count();

    let summary = GcodeProgramSummary {
        program_key: program_key.to_string(),
        kind: "mill_setup".into(),
        ok: modal_errors == 0 && equivalence_errors == 0,
        total_lines: lines.len(),
        replayed_moves: events.len(),
        modal_errors,
        equivalence_errors,
        sim_collisions: 0,
        part_gouges: 0,
        max_deviation_mm: r3(max_dev),
    };

    let replayed_sm = SetupMotion {
        index: setup_idx,
        title: expected_setup
            .map(|s| s.title.clone())
            .unwrap_or_else(|| format!("Setup {setup_idx}")),
        orientation,
        work_offset: active_work_offset.unwrap_or_else(|| "G54".into()),
        moves: sim_moves,
    };

    (summary, issues, replayed_sm)
}

#[allow(clippy::too_many_arguments)]
fn validate_mill_arc(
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

fn expand_expected_mill_events(
    setup: &SetupMotion,
    retract_z: f64,
    pocket_map: &HashMap<String, usize>,
) -> Vec<MillReplayEvent> {
    let mut out = Vec::new();
    let mut cx = 0.0f64;
    let mut cy = 0.0f64;
    let mut cz = retract_z;
    let mut mx: Option<String> = None;
    let mut my: Option<String> = None;
    let mut mz: Option<String> = None;

    for mv in &setup.moves {
        match mv.kind.as_str() {
            "tool_change" => {
                let tn = mv.tool_name.as_deref().unwrap_or("TOOL");
                let pk = pocket_map.get(tn).copied().unwrap_or(1);
                cz = retract_z;
                mx = None;
                my = None;
                mz = None;
                out.push(MillReplayEvent::ToolChange {
                    line: mv.source_line,
                    t: pk,
                    h: Some(pk),
                });
            }
            "pause" => {
                cz = retract_z;
                mx = None;
                my = None;
                mz = None;
                if mv.meta["seed_kind"].as_str() == Some("operator_seed")
                    && mv.meta["mode"].as_str() == Some("probe")
                {
                    // Operator seed bootstrap emits `#3006=1` + `#121/#122` Macro B lines (no M00 / G10 L2).
                } else if mv.meta["mode"].as_str() == Some("guided_macro")
                    || mv.meta["guided_macro"].as_bool().unwrap_or(false)
                {
                    let two_feat = mv.meta["two_feature_mode"].as_bool().unwrap_or(false);
                    let g68_act = mv.meta["g68_active"].as_bool().unwrap_or(false);
                    out.push(MillReplayEvent::GuidedDatum { line: mv.source_line });
                    if two_feat || g68_act {
                        out.push(MillReplayEvent::G68On { line: mv.source_line });
                    }
                } else {
                    out.push(MillReplayEvent::Pause { line: mv.source_line });
                }
            }
            "probe" => {
                mx = None;
                my = None;
                mz = None;
                let cycle = mv.meta["probe_cycle"].as_str().unwrap_or("visual");
                match cycle {
                    "on" => out.push(MillReplayEvent::ProbeOn { line: mv.source_line }),
                    "off" => {
                        out.push(MillReplayEvent::ProbeOff { line: mv.source_line });
                        if let Some(z) = mv.z {
                            cz = z;
                            out.push(MillReplayEvent::Rapid {
                                line: mv.source_line,
                                x: cx,
                                y: cy,
                                z: cz,
                            });
                        }
                    }
                    "protected" | "protected_xy" => {
                        cx = mv.x.unwrap_or(cx);
                        cy = mv.y.unwrap_or(cy);
                        cz = mv.z.unwrap_or(cz);
                        out.push(MillReplayEvent::ProbeMove {
                            line: mv.source_line,
                            x: cx,
                            y: cy,
                            z: cz,
                        });
                    }
                    "coarse_outer" | "rect_web" | "rect_pocket" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9812 });
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9812 });
                    }
                    "bore" | "boss" | "two_hole_a" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9814 });
                    }
                    "two_hole_b" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9814 });
                        out.push(MillReplayEvent::GuidedDatum { line: mv.source_line });
                        out.push(MillReplayEvent::G68On { line: mv.source_line });
                    }
                    "slot_center" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9812 });
                    }
                    "arc_three_point" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9823 });
                    }
                    "edge_angle" | "slot_angle" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9843 });
                        out.push(MillReplayEvent::G68On { line: mv.source_line });
                    }
                    "surface_z" | "shelf_z" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9811 });
                    }
                    _ => {}
                }
            }
            "g69_cancel" => {
                mx = None;
                my = None;
                mz = None;
                out.push(MillReplayEvent::G69Cancel { line: mv.source_line });
            }
            "rapid" => {
                let fx = mv.x.map(fmt_modal);
                let fy = mv.y.map(fmt_modal);
                let fz = mv.z.map(fmt_modal);
                let changed = fx.as_ref().is_some_and(|s| mx.as_deref() != Some(s.as_str()))
                    || fy.as_ref().is_some_and(|s| my.as_deref() != Some(s.as_str()))
                    || fz.as_ref().is_some_and(|s| mz.as_deref() != Some(s.as_str()));
                if changed {
                    cx = mv.x.unwrap_or(cx);
                    cy = mv.y.unwrap_or(cy);
                    cz = mv.z.unwrap_or(cz);
                    if let Some(s) = fx { mx = Some(s); }
                    if let Some(s) = fy { my = Some(s); }
                    if let Some(s) = fz { mz = Some(s); }
                    out.push(MillReplayEvent::Rapid {
                        line: mv.source_line,
                        x: cx,
                        y: cy,
                        z: cz,
                    });
                }
            }
            "linear" => {
                let fx = mv.x.map(fmt_modal);
                let fy = mv.y.map(fmt_modal);
                let fz = mv.z.map(fmt_modal);
                let changed = fx.as_ref().is_some_and(|s| mx.as_deref() != Some(s.as_str()))
                    || fy.as_ref().is_some_and(|s| my.as_deref() != Some(s.as_str()))
                    || fz.as_ref().is_some_and(|s| mz.as_deref() != Some(s.as_str()));
                if changed {
                    cx = mv.x.unwrap_or(cx);
                    cy = mv.y.unwrap_or(cy);
                    cz = mv.z.unwrap_or(cz);
                    if let Some(s) = fx { mx = Some(s); }
                    if let Some(s) = fy { my = Some(s); }
                    if let Some(s) = fz { mz = Some(s); }
                    out.push(MillReplayEvent::Linear {
                        line: mv.source_line,
                        x: cx,
                        y: cy,
                        z: cz,
                    });
                }
            }
            "arc_cw" | "arc_ccw" => {
                cx = mv.x.unwrap_or(cx);
                cy = mv.y.unwrap_or(cy);
                cz = mv.z.unwrap_or(cz);
                if let Some(x) = mv.x { mx = Some(fmt_modal(x)); }
                if let Some(y) = mv.y { my = Some(fmt_modal(y)); }
                if let Some(z) = mv.z { mz = Some(fmt_modal(z)); }
                out.push(MillReplayEvent::Arc {
                    line: mv.source_line,
                    cw: mv.kind == "arc_cw",
                    x: cx,
                    y: cy,
                    z: cz,
                });
            }
            "cycle_drill" => {
                let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(2.0);
                let z_bot = mv.z.unwrap_or(-5.0);
                out.push(MillReplayEvent::Rapid { line: mv.source_line, x: cx, y: cy, z: r_plane });
                out.push(MillReplayEvent::Linear { line: mv.source_line, x: cx, y: cy, z: z_bot });
                out.push(MillReplayEvent::Rapid { line: mv.source_line, x: cx, y: cy, z: r_plane });
                cz = r_plane;
                mx = None;
                my = None;
                mz = None;
            }
            "cycle_peck" => {
                let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(2.0);
                let z_bot = mv.z.unwrap_or(-10.0);
                let peck = mv.meta["peck_mm"].as_f64().unwrap_or(3.0).max(0.5);
                out.push(MillReplayEvent::Rapid { line: mv.source_line, x: cx, y: cy, z: r_plane });
                let mut z_cur = r_plane;
                while z_cur > z_bot + 1e-6 {
                    let z_next = (z_cur - peck).max(z_bot);
                    out.push(MillReplayEvent::Linear { line: mv.source_line, x: cx, y: cy, z: z_next });
                    out.push(MillReplayEvent::Rapid { line: mv.source_line, x: cx, y: cy, z: r_plane });
                    z_cur = z_next;
                }
                cz = r_plane;
                mx = None;
                my = None;
                mz = None;
            }
            "cycle_tap" => {
                let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(2.0);
                let z_bot = mv.z.unwrap_or(-10.0);
                out.push(MillReplayEvent::Rapid { line: mv.source_line, x: cx, y: cy, z: r_plane });
                out.push(MillReplayEvent::Tap {
                    line: mv.source_line,
                    x: cx,
                    y: cy,
                    z: z_bot,
                    r: r_plane,
                });
                cz = r_plane;
                mx = None;
                my = None;
                mz = None;
            }
            _ => {}
        }
    }
    out
}

fn compare_mill_events(
    program_key: &str,
    setup_idx: usize,
    expected: &[MillReplayEvent],
    actual: &[MillReplayEvent],
    issues: &mut Vec<GcodeVerifyIssue>,
) -> f64 {
    let mut max_dev = 0.0f64;
    let n = expected.len().min(actual.len());
    let mut reported = 0usize;
    const MAX_MISMATCH_ISSUES: usize = 8;

    for idx in 0..n {
        if reported >= MAX_MISMATCH_ISSUES {
            break;
        }
        match (&expected[idx], &actual[idx]) {
            (
                MillReplayEvent::ToolChange { t: et, h: eh, line: src_ln },
                MillReplayEvent::ToolChange { t: at, h: ah, line: gc_ln },
            ) => {
                if et != at || (*eh).is_some() && eh != ah {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!(
                            "Tool/offset mismatch: G-code called T{at:02}/H{:?}, expected T{et:02}/H{:?}.",
                            ah, eh
                        ),
                        hint: Some("Check tooling register assignments in post-processor.".into()),
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (MillReplayEvent::Pause { .. }, MillReplayEvent::Pause { .. })
            | (MillReplayEvent::GuidedDatum { .. }, MillReplayEvent::GuidedDatum { .. })
            | (MillReplayEvent::ProbeOn { .. }, MillReplayEvent::ProbeOn { .. })
            | (MillReplayEvent::ProbeOff { .. }, MillReplayEvent::ProbeOff { .. })
            | (MillReplayEvent::G68On { .. }, MillReplayEvent::G68On { .. })
            | (MillReplayEvent::G69Cancel { .. }, MillReplayEvent::G69Cancel { .. }) => {}
            (
                MillReplayEvent::ProbeCycle { p_code: ep, line: src_ln },
                MillReplayEvent::ProbeCycle { p_code: ap, line: gc_ln },
            ) => {
                if ep != ap {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!("Probe macro mismatch: G-code emitted P{ap}, expected P{ep}."),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (
                MillReplayEvent::ProbeMove { x: ex, y: ey, z: ez, line: src_ln },
                MillReplayEvent::ProbeMove { x: ax, y: ay, z: az, line: gc_ln },
            )
            | (
                MillReplayEvent::Rapid { x: ex, y: ey, z: ez, line: src_ln },
                MillReplayEvent::Rapid { x: ax, y: ay, z: az, line: gc_ln },
            )
            | (
                MillReplayEvent::Linear { x: ex, y: ey, z: ez, line: src_ln },
                MillReplayEvent::Linear { x: ax, y: ay, z: az, line: gc_ln },
            ) => {
                let d = ((ex - ax).powi(2) + (ey - ay).powi(2) + (ez - az).powi(2)).sqrt();
                max_dev = max_dev.max(d);
                if d > POS_TOL_MM {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!(
                            "{} endpoint diverged by {:.3}mm: G-code ({:.3}, {:.3}, {:.3}) vs ClearNC ({:.3}, {:.3}, {:.3}).",
                            actual[idx].label(),
                            d,
                            ax,
                            ay,
                            az,
                            ex,
                            ey,
                            ez
                        ),
                        hint: Some("Verify post-processor coordinate emission against ClearNC motion plan.".into()),
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (
                MillReplayEvent::Arc { cw: ecw, x: ex, y: ey, z: ez, line: src_ln },
                MillReplayEvent::Arc { cw: acw, x: ax, y: ay, z: az, line: gc_ln },
            ) => {
                if ecw != acw {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!(
                            "Arc direction mismatch: G-code emitted {}, expected {}.",
                            if *acw { "G02 (CW)" } else { "G03 (CCW)" },
                            if *ecw { "G02 (CW)" } else { "G03 (CCW)" }
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
                let d = ((ex - ax).powi(2) + (ey - ay).powi(2) + (ez - az).powi(2)).sqrt();
                max_dev = max_dev.max(d);
                if d > POS_TOL_MM {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!(
                            "Arc endpoint diverged by {:.3}mm: G-code ({:.3}, {:.3}, {:.3}) vs ClearNC ({:.3}, {:.3}, {:.3}).",
                            d, ax, ay, az, ex, ey, ez
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (
                MillReplayEvent::Tap { x: ex, y: ey, z: ez, r: er, line: src_ln },
                MillReplayEvent::Tap { x: ax, y: ay, z: az, r: ar, line: gc_ln },
            ) => {
                let d = ((ex - ax).powi(2) + (ey - ay).powi(2) + (ez - az).powi(2)).sqrt();
                let dr = (er - ar).abs();
                max_dev = max_dev.max(d).max(dr);
                if d > POS_TOL_MM || dr > POS_TOL_MM {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!(
                            "Rigid tap G84 mismatch: G-code Z{:.3} R{:.3} at ({:.2},{:.2}) vs ClearNC Z{:.3} R{:.3}.",
                            az, ar, ax, ay, ez, er
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (e, a) => {
                reported += 1;
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC04".into(),
                    severity: Severity::Error,
                    rule: "gcode_motion_mismatch".into(),
                    program_key: program_key.into(),
                    gcode_line: a.line(),
                    message: format!(
                        "Motion sequence mismatch at move #{}: G-code emitted {}, expected {}.",
                        idx + 1,
                        a.label(),
                        e.label()
                    ),
                    hint: Some("Emitted G-code move order or motion type does not match compiled ClearNC plan.".into()),
                    setup_index: Some(setup_idx),
                    source_line: Some(e.line()),
                });
                break;
            }
        }
    }

    if expected.len() != actual.len() && reported == 0 {
        let last_line = actual.last().map(MillReplayEvent::line).unwrap_or(1);
        issues.push(GcodeVerifyIssue {
            code: "CNC-GC04".into(),
            severity: Severity::Error,
            rule: "gcode_motion_mismatch".into(),
            program_key: program_key.into(),
            gcode_line: last_line,
            message: format!(
                "Motion count mismatch: G-code replayed {} move(s), expected {} from ClearNC motion plan.",
                actual.len(),
                expected.len()
            ),
            hint: Some("Post-processor dropped or injected extra motion blocks.".into()),
            setup_index: Some(setup_idx),
            source_line: None,
        });
    }

    max_dev
}

// ============================================================================
// LATHE G-CODE REPLAY, EQUIVALENCE & CRASH VERIFICATION
// ============================================================================

#[derive(Debug, Clone)]
enum LatheReplayEvent {
    ToolChange { line: usize, station: usize, offset: usize },
    Rapid { line: usize, dia: f64, z: f64 },
    Linear { line: usize, dia: f64, z: f64 },
    Arc { line: usize, cw: bool, dia: f64, z: f64, r: Option<f64> },
    PeckDrill { line: usize, z: f64, peck_mm: f64 },
    Tap { line: usize, z: f64 },
    ThreadPass { line: usize, dia: f64, z: f64, pitch: f64 },
}

impl LatheReplayEvent {
    fn line(&self) -> usize {
        match *self {
            Self::ToolChange { line, .. }
            | Self::Rapid { line, .. }
            | Self::Linear { line, .. }
            | Self::Arc { line, .. }
            | Self::PeckDrill { line, .. }
            | Self::Tap { line, .. }
            | Self::ThreadPass { line, .. } => line,
        }
    }
    fn label(&self) -> &'static str {
        match self {
            Self::ToolChange { .. } => "tool_change (T)",
            Self::Rapid { .. } => "rapid (G00)",
            Self::Linear { .. } => "linear (G01)",
            Self::Arc { cw: true, .. } => "arc_cw (G02)",
            Self::Arc { cw: false, .. } => "arc_ccw (G03)",
            Self::PeckDrill { .. } => "peck_drill (G74)",
            Self::Tap { .. } => "tap (G84)",
            Self::ThreadPass { .. } => "thread_pass (G92)",
        }
    }
}

pub fn verify_lathe_gcode(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    resolution: SimResolution,
) -> GcodeVerificationReport {
    let pocket_map = build_pocket_map(plan, tooling_map);
    let all_tool_names: Vec<String> = prog.tools.keys().cloned().collect();

    let nc_text = match gcode {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
    };

    let (summary, mut all_issues, mut replayed_setups) = replay_and_verify_lathe_program(
        "main",
        &nc_text,
        prog,
        &plan.setups,
        &pocket_map,
        &all_tool_names,
    );

    replayed_setups.sort_by_key(|s| s.index);

    let mut prog_summaries = vec![summary];
    let total_replayed_moves = prog_summaries[0].replayed_moves;
    let global_max_dev = prog_summaries[0].max_deviation_mm;

    let replayed_plan = MotionPlan {
        program_name: plan.program_name.clone(),
        flavor: plan.flavor.clone(),
        material: plan.material.clone(),
        tools_used: plan.tools_used.clone(),
        setups: replayed_setups,
    };

    let gcode_sim = if !replayed_plan.setups.is_empty() && !prog.setups.is_empty() {
        let sim = simulate_program_with_resolution(prog, &replayed_plan, resolution);
        for c in &sim.collisions {
            prog_summaries[0].sim_collisions += 1;
            prog_summaries[0].ok = false;
            all_issues.push(GcodeVerifyIssue {
                code: "CNC-GC05".into(),
                severity: Severity::Error,
                rule: format!("gcode_{}", c.kind),
                program_key: "main".into(),
                gcode_line: c.source_line,
                message: format!("[G-code Replay {}] {}", c.code, c.message),
                hint: Some(
                    "Emitted lathe G-code caused a simulated crash against bar stock, chuck jaws, tailstock, or boring bar."
                        .into(),
                ),
                setup_index: Some(c.setup_index),
                source_line: None,
            });
        }
        Some(sim)
    } else {
        None
    };

    finalize_report(
        controller,
        &prog.flavor,
        total_replayed_moves,
        global_max_dev,
        prog_summaries,
        all_issues,
        gcode_sim,
    )
}

fn replay_and_verify_lathe_program(
    program_key: &str,
    nc_text: &str,
    prog: &ExpandedProgram,
    expected_setups: &[SetupMotion],
    pocket_map: &HashMap<String, usize>,
    all_tool_names: &[String],
) -> (GcodeProgramSummary, Vec<GcodeVerifyIssue>, Vec<SetupMotion>) {
    let mut issues: Vec<GcodeVerifyIssue> = Vec::new();
    let lines: Vec<&str> = nc_text.lines().collect();

    let stock_dia = q_val(prog.stock.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(40.0);
    let pre_bore = q_val(prog.stock.get("pre_bore"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(0.0);

    let default_safe_index = |setup_idx: usize| -> (f64, f64) {
        let exp_s = prog.setups.get(setup_idx.saturating_sub(1));
        match exp_s.and_then(|s| s.safety.get("safe_index")) {
            Some(EvalVal::Tuple(t)) if t.len() == 2 => (
                t[0].as_qty().map(|q| q.value).unwrap_or(stock_dia + 80.0),
                t[1].as_qty().map(|q| q.value).unwrap_or(50.0),
            ),
            _ => (stock_dia + 80.0, 50.0),
        }
    };

    let mut saw_o = false;
    let mut saw_m30 = false;
    let mut metric_g21 = false;
    let mut plane_g18 = false;
    let mut comp_g40 = false;
    let mut feed_rev_g99 = false;
    let mut g50_clamp_set = false;
    let mut css_g96_active = false;
    let mut spindle_on = false;
    let mut feed: Option<f64> = None;
    let mut motion_mode: Option<i32> = None;
    let mut in_tap_cycle = false;
    let mut pending_g74_r: Option<f64> = None;

    let first_setup_idx = expected_setups.first().map(|s| s.index).unwrap_or(1);
    let mut cur_setup_idx = first_setup_idx;
    let (mut cur_dia, mut cur_z) = default_safe_index(cur_setup_idx);
    let mut active_tool_name: Option<String> = None;
    let mut cur_step_index = 1usize;
    let mut cur_step_title = String::from("G-code Replay");

    let mut events: Vec<LatheReplayEvent> = Vec::new();
    let mut moves_by_setup: BTreeMap<usize, Vec<Move>> = BTreeMap::new();
    let mut work_offset_by_setup: HashMap<usize, String> = HashMap::new();

    for (idx0, raw) in lines.iter().enumerate() {
        let line_no = idx0 + 1;
        let pl = parse_gcode_line(line_no, raw, program_key, Some(cur_setup_idx), &mut issues);

        if let Some(su_idx) = parse_setup_comment(&pl.comments) {
            if su_idx != cur_setup_idx {
                cur_setup_idx = su_idx;
                let (sd, sz) = default_safe_index(cur_setup_idx);
                cur_dia = sd;
                cur_z = sz;
                cur_step_index = 1;
            }
        }
        if let Some((si, st)) = parse_step_comment(&pl.comments) {
            cur_step_index = si;
            cur_step_title = st;
        }
        if pl.program_number.is_some() {
            saw_o = true;
        }
        if let Some(f) = pl.f {
            feed = Some(f);
        }

        for &g in &pl.g_codes {
            match g {
                21 => metric_g21 = true,
                18 => plane_g18 = true,
                40 => comp_g40 = true,
                99 => feed_rev_g99 = true,
                50 => {
                    if pl.s.is_some_and(|v| v > 0.0) {
                        g50_clamp_set = true;
                    } else {
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_unsafe_modal_state".into(),
                            program_key: program_key.into(),
                            gcode_line: line_no,
                            message: "G50 spindle clamp is missing a positive S<max_rpm> limit.".into(),
                            hint: None,
                            setup_index: Some(cur_setup_idx),
                            source_line: None,
                        });
                    }
                }
                96 => {
                    css_g96_active = true;
                    if !g50_clamp_set {
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_unsafe_modal_state".into(),
                            program_key: program_key.into(),
                            gcode_line: line_no,
                            message: "Constant surface speed G96 activated without prior G50 S<max_rpm> spindle clamp!".into(),
                            hint: Some("Always emit G50 S<max_rpm> before G96 to prevent spindle overspeed near X0.".into()),
                            setup_index: Some(cur_setup_idx),
                            source_line: None,
                        });
                    }
                }
                97 => css_g96_active = false,
                54..=59 => {
                    work_offset_by_setup.insert(cur_setup_idx, format!("G{g}"));
                }
                80 => {
                    in_tap_cycle = false;
                    motion_mode = Some(80);
                }
                0 | 1 | 2 | 3 => motion_mode = Some(g),
                _ => {}
            }
        }

        if pl.has_m(3) || pl.has_m(4) {
            spindle_on = true;
        }
        if pl.has_m(5) {
            spindle_on = false;
        }

        if pl.has_m(30) {
            saw_m30 = true;
            if in_tap_cycle {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Program ended (M30) while lathe tap cycle G84 was still active (missing G80).".into(),
                    hint: None,
                    setup_index: Some(cur_setup_idx),
                    source_line: None,
                });
            }
            if spindle_on {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Lathe spindle was not stopped with M05 before M30.".into(),
                    hint: Some("Emit M05 before M30.".into()),
                    setup_index: Some(cur_setup_idx),
                    source_line: None,
                });
            }
            continue;
        }

        if let Some(t_raw) = pl.t {
            if t_raw <= 0 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Invalid lathe turret tool code T{t_raw}."),
                    hint: None,
                    setup_index: Some(cur_setup_idx),
                    source_line: None,
                });
            } else {
                let station = (t_raw / 100) as usize;
                let offset = (t_raw % 100) as usize;
                active_tool_name = resolve_tool_name(station, &pl.comments, pocket_map, all_tool_names);
                events.push(LatheReplayEvent::ToolChange {
                    line: line_no,
                    station,
                    offset,
                });
                moves_by_setup.entry(cur_setup_idx).or_default().push(Move {
                    kind: "tool_change".into(),
                    tool_name: active_tool_name.clone(),
                    setup_title: format!("Setup {cur_setup_idx}"),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    op_kind: "tool_change".into(),
                    source_line: line_no,
                    ..Default::default()
                });
            }
            continue;
        }

        if pl.has_g(74) {
            if pl.z.is_none() && pl.r.is_some() {
                pending_g74_r = pl.r;
                continue;
            }
            if !spindle_on || feed.unwrap_or(0.0) <= 0.0 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Lathe G74 peck drill cycle executed with spindle stopped or zero feed.".into(),
                    hint: None,
                    setup_index: Some(cur_setup_idx),
                    source_line: None,
                });
            }
            let z_end = pl.z.unwrap_or(cur_z);
            let q_um = pl.q.unwrap_or(0.0);
            if q_um <= 0.0 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Lathe G74 peck drill block is missing a positive Q peck increment.".into(),
                    hint: None,
                    setup_index: Some(cur_setup_idx),
                    source_line: None,
                });
            }
            let peck_mm = q_um / 1000.0;
            let retract_z = cur_z.max(pending_g74_r.unwrap_or(2.0));
            pending_g74_r = None;
            events.push(LatheReplayEvent::PeckDrill {
                line: line_no,
                z: z_end,
                peck_mm,
            });
            moves_by_setup.entry(cur_setup_idx).or_default().push(Move {
                kind: "cycle_peck".into(),
                dia: Some(0.0),
                z: Some(z_end),
                feed,
                tool_name: active_tool_name.clone(),
                setup_title: format!("Setup {cur_setup_idx}"),
                step_index: cur_step_index,
                step_title: cur_step_title.clone(),
                op_kind: "drill".into(),
                source_line: line_no,
                meta: json!({
                    "depth_mm": z_end.abs(),
                    "retract_z_mm": retract_z
                }),
                ..Default::default()
            });
            cur_z = retract_z;
            continue;
        }

        if pl.has_g(84) {
            in_tap_cycle = true;
            if css_g96_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Lathe tap cycle G84 executed in G96 CSS mode instead of G97 constant RPM.".into(),
                    hint: Some("Switch to G97 constant RPM before tapping.".into()),
                    setup_index: Some(cur_setup_idx),
                    source_line: None,
                });
            }
            let z_end = pl.z.unwrap_or(cur_z);
            let retract_z = cur_z;
            events.push(LatheReplayEvent::Tap { line: line_no, z: z_end });
            moves_by_setup.entry(cur_setup_idx).or_default().push(Move {
                kind: "cycle_tap".into(),
                dia: Some(0.0),
                z: Some(z_end),
                feed,
                tool_name: active_tool_name.clone(),
                setup_title: format!("Setup {cur_setup_idx}"),
                step_index: cur_step_index,
                step_title: cur_step_title.clone(),
                op_kind: "tap".into(),
                source_line: line_no,
                meta: json!({
                    "depth_mm": z_end.abs(),
                    "retract_z_mm": retract_z
                }),
                ..Default::default()
            });
            cur_z = retract_z;
            continue;
        }

        if pl.has_g(92) {
            if css_g96_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Threading pass G92 executed in G96 CSS mode instead of G97 constant RPM!".into(),
                    hint: Some("Threading must always run in G97 fixed RPM mode so pitch stays synchronized.".into()),
                    setup_index: Some(cur_setup_idx),
                    source_line: None,
                });
            }
            if !spindle_on || feed.unwrap_or(0.0) <= 0.0 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Threading pass G92 has spindle stopped or missing/zero pitch F.".into(),
                    hint: None,
                    setup_index: Some(cur_setup_idx),
                    source_line: None,
                });
            }
            let pass_dia = pl.x.unwrap_or(cur_dia);
            let z_end = pl.z.unwrap_or(cur_z);
            let pitch = feed.unwrap_or(1.5);
            events.push(LatheReplayEvent::ThreadPass {
                line: line_no,
                dia: pass_dia,
                z: z_end,
                pitch,
            });
            let side = lathe_tool_thread_side(prog, active_tool_name.as_deref());
            moves_by_setup.entry(cur_setup_idx).or_default().push(Move {
                kind: "cycle_thread".into(),
                dia: Some(pass_dia),
                z: Some(z_end),
                feed: Some(pitch),
                tool_name: active_tool_name.clone(),
                setup_title: format!("Setup {cur_setup_idx}"),
                step_index: cur_step_index,
                step_title: cur_step_title.clone(),
                op_kind: "thread".into(),
                source_line: line_no,
                meta: json!({
                    "z_start_mm": cur_z,
                    "z_end_mm": z_end,
                    "major_dia_mm": if side == "od" { pass_dia + 0.65 * pitch } else { pass_dia },
                    "pitch_mm": pitch,
                    "side": side
                }),
                ..Default::default()
            });
            continue;
        }

        let is_motion_g = pl.g_codes.iter().any(|g| matches!(g, 0 | 1 | 2 | 3));
        if is_motion_g || (pl.has_axis_word() && matches!(motion_mode, Some(0 | 1 | 2 | 3))) {
            let mode = pl
                .g_codes
                .iter()
                .rev()
                .find(|g| matches!(g, 0 | 1 | 2 | 3))
                .copied()
                .or(motion_mode)
                .unwrap_or(0);

            if in_tap_cycle {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Lathe motion G{mode:02} issued while G84 tap cycle is still active (missing G80)."),
                    hint: None,
                    setup_index: Some(cur_setup_idx),
                    source_line: None,
                });
            }

            let next_dia = pl.x.unwrap_or(cur_dia);
            let next_z = pl.z.unwrap_or(cur_z);

            if mode != 0 {
                if !metric_g21 || !plane_g18 || !comp_g40 || !feed_rev_g99 {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Lathe cut G{mode:02} executed before G21 G40 G99 G18 safety header."),
                        hint: None,
                        setup_index: Some(cur_setup_idx),
                        source_line: None,
                    });
                }
                if !spindle_on {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Lathe cutting move G{mode:02} executed while spindle is stopped."),
                        hint: Some("Start spindle (G96/G97 S.. M03) before any feed cut.".into()),
                        setup_index: Some(cur_setup_idx),
                        source_line: None,
                    });
                }
                if feed.unwrap_or(0.0) <= 0.0 {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Lathe cutting move G{mode:02} has missing or zero feedrate F."),
                        hint: None,
                        setup_index: Some(cur_setup_idx),
                        source_line: None,
                    });
                }
            }

            if mode == 2 || mode == 3 {
                if let Some(rv) = pl.r {
                    let dr = (next_dia - cur_dia) * 0.5;
                    let dz = next_z - cur_z;
                    let chord = dr.hypot(dz);
                    if rv.abs() < 1e-4 || 2.0 * rv.abs() + ARC_RAD_TOL_MM < chord {
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC03".into(),
                            severity: Severity::Error,
                            rule: "gcode_invalid_arc".into(),
                            program_key: program_key.into(),
                            gcode_line: line_no,
                            message: format!(
                                "Impossible lathe arc radius R{:.3}mm for radial/Z chord {:.3}mm.",
                                rv, chord
                            ),
                            hint: None,
                            setup_index: Some(cur_setup_idx),
                            source_line: None,
                        });
                    }
                } else if pl.i.is_none() && pl.k.is_none() {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC03".into(),
                        severity: Severity::Error,
                        rule: "gcode_invalid_arc".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: "Lathe arc move (G02/G03) is missing both R and I/K.".into(),
                        hint: None,
                        setup_index: Some(cur_setup_idx),
                        source_line: None,
                    });
                }
            }

            match mode {
                0 => events.push(LatheReplayEvent::Rapid { line: line_no, dia: next_dia, z: next_z }),
                1 => events.push(LatheReplayEvent::Linear { line: line_no, dia: next_dia, z: next_z }),
                2 | 3 => events.push(LatheReplayEvent::Arc {
                    line: line_no,
                    cw: mode == 2,
                    dia: next_dia,
                    z: next_z,
                    r: pl.r,
                }),
                _ => {}
            }

            let tool_type = active_tool_name
                .as_deref()
                .and_then(|n| prog.tools.get(n))
                .and_then(|tf| tf.get("type"))
                .and_then(EvalVal::as_str)
                .unwrap_or("");

            let (sim_kind, op_kind, meta) = if mode == 0 {
                ("rapid", "rapid", json!({}))
            } else if matches!(tool_type, "twist_drill" | "center_drill") && next_z < cur_z - 0.1 {
                (
                    "cycle_drill",
                    "drill",
                    json!({ "depth_mm": next_z.abs(), "retract_z_mm": cur_z.max(2.0) }),
                )
            } else {
                let kind_str = match mode {
                    2 => "arc_cw",
                    3 => "arc_ccw",
                    _ => "linear",
                };
                let okind = match tool_type {
                    "part_off" => "part_off",
                    "od_groove" | "id_groove" => "groove",
                    "id_bore" => "bore_rough",
                    _ => {
                        let is_radial_inward = (next_z - cur_z).abs() < 0.05
                            && next_dia < cur_dia - 0.1
                            && next_dia <= pre_bore + 0.5
                            && next_z >= -0.05;
                        if is_radial_inward { "face" } else { "turn_rough" }
                    }
                };
                (kind_str, okind, json!({}))
            };

            moves_by_setup.entry(cur_setup_idx).or_default().push(Move {
                kind: sim_kind.into(),
                dia: Some(next_dia),
                z: Some(next_z),
                r: pl.r,
                feed,
                tool_name: active_tool_name.clone(),
                setup_title: format!("Setup {cur_setup_idx}"),
                step_index: cur_step_index,
                step_title: cur_step_title.clone(),
                op_kind: op_kind.into(),
                source_line: line_no,
                meta,
                ..Default::default()
            });

            cur_dia = next_dia;
            cur_z = next_z;
        }
    }

    if !saw_o {
        issues.push(GcodeVerifyIssue {
            code: "CNC-GC01".into(),
            severity: Severity::Error,
            rule: "gcode_syntax_error".into(),
            program_key: program_key.into(),
            gcode_line: 1,
            message: "Lathe G-code program is missing an O<number> header.".into(),
            hint: None,
            setup_index: Some(first_setup_idx),
            source_line: None,
        });
    }
    if !saw_m30 {
        issues.push(GcodeVerifyIssue {
            code: "CNC-GC01".into(),
            severity: Severity::Error,
            rule: "gcode_syntax_error".into(),
            program_key: program_key.into(),
            gcode_line: lines.len().max(1),
            message: "Lathe G-code program is missing M30 program end.".into(),
            hint: None,
            setup_index: Some(cur_setup_idx),
            source_line: None,
        });
    }

    let modal_errors = issues.iter().filter(|i| i.severity == Severity::Error).count();

    let eq_start = issues.len();
    let mut max_dev = 0.0f64;
    if !expected_setups.is_empty() {
        for exp in expected_setups {
            if let Some(obs_wo) = work_offset_by_setup.get(&exp.index) {
                if obs_wo != &exp.work_offset {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: 1,
                        message: format!(
                            "Lathe Setup {} work offset mismatch: G-code used '{}', expected '{}'.",
                            exp.index, obs_wo, exp.work_offset
                        ),
                        hint: None,
                        setup_index: Some(exp.index),
                        source_line: None,
                    });
                }
            }
        }
        let expected_events = expand_expected_lathe_events(prog, expected_setups, pocket_map);
        max_dev = compare_lathe_events(
            program_key,
            first_setup_idx,
            &expected_events,
            &events,
            &mut issues,
        );
    }
    let equivalence_errors = issues[eq_start..]
        .iter()
        .filter(|i| i.severity == Severity::Error)
        .count();

    let summary = GcodeProgramSummary {
        program_key: program_key.to_string(),
        kind: "lathe_combined".into(),
        ok: modal_errors == 0 && equivalence_errors == 0,
        total_lines: lines.len(),
        replayed_moves: events.len(),
        modal_errors,
        equivalence_errors,
        sim_collisions: 0,
        part_gouges: 0,
        max_deviation_mm: r3(max_dev),
    };

    let mut out_setups = Vec::new();
    for exp in expected_setups {
        let mvs = moves_by_setup.remove(&exp.index).unwrap_or_default();
        out_setups.push(SetupMotion {
            index: exp.index,
            title: exp.title.clone(),
            orientation: exp.orientation.clone(),
            work_offset: work_offset_by_setup
                .get(&exp.index)
                .cloned()
                .unwrap_or_else(|| exp.work_offset.clone()),
            moves: mvs,
        });
    }
    for (idx, mvs) in moves_by_setup {
        out_setups.push(SetupMotion {
            index: idx,
            title: format!("Setup {idx}"),
            orientation: "lathe".into(),
            work_offset: work_offset_by_setup
                .get(&idx)
                .cloned()
                .unwrap_or_else(|| "G54".into()),
            moves: mvs,
        });
    }

    (summary, issues, out_setups)
}

fn lathe_tool_thread_side(prog: &ExpandedProgram, tool_name: Option<&str>) -> &'static str {
    let ttype = tool_name
        .and_then(|n| prog.tools.get(n))
        .and_then(|tf| tf.get("type"))
        .and_then(EvalVal::as_str)
        .unwrap_or("od_thread");
    if ttype.starts_with("id") { "id" } else { "od" }
}

fn expand_expected_lathe_events(
    prog: &ExpandedProgram,
    setups: &[SetupMotion],
    pocket_map: &HashMap<String, usize>,
) -> Vec<LatheReplayEvent> {
    let stock_dia = q_val(prog.stock.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(40.0);
    let mut out = Vec::new();

    for setup in setups {
        let exp_s = prog.setups.get(setup.index.saturating_sub(1));
        let (mut cd, mut cz) = match exp_s.and_then(|s| s.safety.get("safe_index")) {
            Some(EvalVal::Tuple(t)) if t.len() == 2 => (
                t[0].as_qty().map(|q| q.value).unwrap_or(stock_dia + 80.0),
                t[1].as_qty().map(|q| q.value).unwrap_or(50.0),
            ),
            _ => (stock_dia + 80.0, 50.0),
        };
        let mut mx: Option<String> = None;
        let mut mz: Option<String> = None;

        for mv in &setup.moves {
            match mv.kind.as_str() {
                "tool_change" => {
                    let tn = mv.tool_name.as_deref().unwrap_or("TOOL");
                    let st = pocket_map.get(tn).copied().unwrap_or(1);
                    mx = None;
                    mz = None;
                    out.push(LatheReplayEvent::ToolChange {
                        line: mv.source_line,
                        station: st,
                        offset: st,
                    });
                }
                "rapid" => {
                    let fx = mv.dia.map(fmt_modal);
                    let fz = mv.z.map(fmt_modal);
                    let changed = fx.as_ref().is_some_and(|s| mx.as_deref() != Some(s.as_str()))
                        || fz.as_ref().is_some_and(|s| mz.as_deref() != Some(s.as_str()));
                    if changed {
                        cd = mv.dia.unwrap_or(cd);
                        cz = mv.z.unwrap_or(cz);
                        if let Some(s) = fx { mx = Some(s); }
                        if let Some(s) = fz { mz = Some(s); }
                        out.push(LatheReplayEvent::Rapid { line: mv.source_line, dia: cd, z: cz });
                    }
                }
                "linear" => {
                    let fx = mv.dia.map(fmt_modal);
                    let fz = mv.z.map(fmt_modal);
                    let changed = fx.as_ref().is_some_and(|s| mx.as_deref() != Some(s.as_str()))
                        || fz.as_ref().is_some_and(|s| mz.as_deref() != Some(s.as_str()));
                    if changed {
                        cd = mv.dia.unwrap_or(cd);
                        cz = mv.z.unwrap_or(cz);
                        if let Some(s) = fx { mx = Some(s); }
                        if let Some(s) = fz { mz = Some(s); }
                        out.push(LatheReplayEvent::Linear { line: mv.source_line, dia: cd, z: cz });
                    }
                }
                "arc_cw" | "arc_ccw" => {
                    cd = mv.dia.unwrap_or(cd);
                    cz = mv.z.unwrap_or(cz);
                    if let Some(d) = mv.dia { mx = Some(fmt_modal(d)); }
                    if let Some(z) = mv.z { mz = Some(fmt_modal(z)); }
                    out.push(LatheReplayEvent::Arc {
                        line: mv.source_line,
                        cw: mv.kind == "arc_cw",
                        dia: cd,
                        z: cz,
                        r: mv.r,
                    });
                }
                "cycle_drill" | "cycle_peck" => {
                    let depth = mv.meta["depth_mm"].as_f64().unwrap_or(10.0);
                    let peck = mv.meta["peck_mm"].as_f64().unwrap_or(0.0);
                    let retract = mv.meta["retract_z_mm"].as_f64().unwrap_or(2.0);
                    if peck > 0.0 {
                        out.push(LatheReplayEvent::PeckDrill {
                            line: mv.source_line,
                            z: -depth,
                            peck_mm: peck,
                        });
                    } else {
                        out.push(LatheReplayEvent::Linear { line: mv.source_line, dia: cd, z: -depth });
                        out.push(LatheReplayEvent::Rapid { line: mv.source_line, dia: cd, z: retract });
                    }
                    cz = retract;
                    mx = None;
                    mz = None;
                }
                "cycle_tap" => {
                    let depth = mv.meta["depth_mm"].as_f64().unwrap_or(10.0);
                    out.push(LatheReplayEvent::Tap { line: mv.source_line, z: -depth });
                    mx = None;
                    mz = None;
                }
                "cycle_thread" => {
                    let major = mv.meta["major_dia_mm"].as_f64().unwrap_or(20.0);
                    let pitch = mv.meta["pitch_mm"].as_f64().unwrap_or(1.5);
                    let z_end = mv.meta["z_end_mm"].as_f64().unwrap_or(-20.0);
                    if let Some(arr) = mv.meta["pass_depths_mm"].as_array() {
                        for d in arr {
                            if let Some(dv) = d.as_f64() {
                                let pass_dia = major - 2.0 * dv;
                                out.push(LatheReplayEvent::ThreadPass {
                                    line: mv.source_line,
                                    dia: pass_dia,
                                    z: z_end,
                                    pitch,
                                });
                            }
                        }
                    }
                    mx = None;
                    mz = None;
                }
                _ => {}
            }
        }
    }
    out
}

fn compare_lathe_events(
    program_key: &str,
    setup_idx: usize,
    expected: &[LatheReplayEvent],
    actual: &[LatheReplayEvent],
    issues: &mut Vec<GcodeVerifyIssue>,
) -> f64 {
    let mut max_dev = 0.0f64;
    let n = expected.len().min(actual.len());
    let mut reported = 0usize;
    const MAX_MISMATCH_ISSUES: usize = 8;

    for idx in 0..n {
        if reported >= MAX_MISMATCH_ISSUES {
            break;
        }
        match (&expected[idx], &actual[idx]) {
            (
                LatheReplayEvent::ToolChange { station: es, offset: eo, line: src_ln },
                LatheReplayEvent::ToolChange { station: as_, offset: ao, line: gc_ln },
            ) => {
                if es != as_ || eo != ao {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!(
                            "Lathe tool call mismatch: G-code emitted T{as_:02}{ao:02}, expected T{es:02}{eo:02}."
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (
                LatheReplayEvent::Rapid { dia: ed, z: ez, line: src_ln },
                LatheReplayEvent::Rapid { dia: ad, z: az, line: gc_ln },
            )
            | (
                LatheReplayEvent::Linear { dia: ed, z: ez, line: src_ln },
                LatheReplayEvent::Linear { dia: ad, z: az, line: gc_ln },
            ) => {
                let d = ((ed - ad).powi(2) + (ez - az).powi(2)).sqrt();
                max_dev = max_dev.max(d);
                if d > POS_TOL_MM {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!(
                            "Lathe {} endpoint diverged by {:.3}mm: G-code (X{:.3}, Z{:.3}) vs ClearNC (X{:.3}, Z{:.3}).",
                            actual[idx].label(),
                            d,
                            ad,
                            az,
                            ed,
                            ez
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (
                LatheReplayEvent::Arc { cw: ecw, dia: ed, z: ez, r: er, line: src_ln },
                LatheReplayEvent::Arc { cw: acw, dia: ad, z: az, r: ar, line: gc_ln },
            ) => {
                if ecw != acw {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!(
                            "Lathe arc direction mismatch: G-code emitted {}, expected {}.",
                            if *acw { "G02" } else { "G03" },
                            if *ecw { "G02" } else { "G03" }
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
                let d = ((ed - ad).powi(2) + (ez - az).powi(2)).sqrt();
                let dr = match (er, ar) {
                    (Some(a), Some(b)) => (a - b).abs(),
                    _ => 0.0,
                };
                max_dev = max_dev.max(d).max(dr);
                if d > POS_TOL_MM || dr > POS_TOL_MM {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!(
                            "Lathe arc diverged: G-code (X{:.3}, Z{:.3}, R{:?}) vs ClearNC (X{:.3}, Z{:.3}, R{:?}).",
                            ad, az, ar, ed, ez, er
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (
                LatheReplayEvent::PeckDrill { z: ez, peck_mm: ep, line: src_ln },
                LatheReplayEvent::PeckDrill { z: az, peck_mm: ap, line: gc_ln },
            ) => {
                let d = (ez - az).abs().max((ep - ap).abs());
                max_dev = max_dev.max(d);
                if d > POS_TOL_MM {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!(
                            "G74 peck drill mismatch: G-code Z{:.3} Q{:.3}mm vs ClearNC Z{:.3} Q{:.3}mm.",
                            az, ap, ez, ep
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (
                LatheReplayEvent::Tap { z: ez, line: src_ln },
                LatheReplayEvent::Tap { z: az, line: gc_ln },
            ) => {
                let d = (ez - az).abs();
                max_dev = max_dev.max(d);
                if d > POS_TOL_MM {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!("Lathe G84 tap depth mismatch: G-code Z{:.3} vs ClearNC Z{:.3}.", az, ez),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (
                LatheReplayEvent::ThreadPass { dia: ed, z: ez, pitch: ep, line: src_ln },
                LatheReplayEvent::ThreadPass { dia: ad, z: az, pitch: ap, line: gc_ln },
            ) => {
                let d = (ed - ad).abs().max((ez - az).abs()).max((ep - ap).abs());
                max_dev = max_dev.max(d);
                if d > POS_TOL_MM {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!(
                            "G92 thread pass mismatch: G-code (X{:.3}, Z{:.3}, F{:.3}) vs ClearNC (X{:.3}, Z{:.3}, F{:.3}).",
                            ad, az, ap, ed, ez, ep
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (e, a) => {
                reported += 1;
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC04".into(),
                    severity: Severity::Error,
                    rule: "gcode_motion_mismatch".into(),
                    program_key: program_key.into(),
                    gcode_line: a.line(),
                    message: format!(
                        "Lathe motion sequence mismatch at move #{}: G-code emitted {}, expected {}.",
                        idx + 1,
                        a.label(),
                        e.label()
                    ),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: Some(e.line()),
                });
                break;
            }
        }
    }

    if expected.len() != actual.len() && reported == 0 {
        let last_line = actual.last().map(LatheReplayEvent::line).unwrap_or(1);
        issues.push(GcodeVerifyIssue {
            code: "CNC-GC04".into(),
            severity: Severity::Error,
            rule: "gcode_motion_mismatch".into(),
            program_key: program_key.into(),
            gcode_line: last_line,
            message: format!(
                "Lathe motion count mismatch: G-code replayed {} move(s), expected {} from ClearNC motion plan.",
                actual.len(),
                expected.len()
            ),
            hint: None,
            setup_index: Some(setup_idx),
            source_line: None,
        });
    }

    max_dev
}

fn parse_setup_key(key: &str) -> Option<usize> {
    key.strip_prefix("setup_")?.parse::<usize>().ok()
}

// ============================================================================
// 5-AXIS MILLING G-CODE REPLAY, MODAL SAFETY, EQUIVALENCE & 3D CRASH VERIFICATION
// ============================================================================

fn parse_word_map_5x(line: &str) -> (Vec<String>, HashMap<char, f64>) {
    // Strip (...) comments and Siemens `; ...` comments
    let mut cleaned = String::with_capacity(line.len());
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
            cleaned.push(ch);
        }
    }
    let trimmed = cleaned.trim();
    let mut codes: Vec<String> = Vec::new();
    let mut words: HashMap<char, f64> = HashMap::new();
    let bytes = trimmed.as_bytes();
    let mut i = 0usize;
    while i < bytes.len() {
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= bytes.len() {
            break;
        }
        let ch = (bytes[i] as char).to_ascii_uppercase();
        if !ch.is_ascii_alphabetic() {
            i += 1;
            continue;
        }
        // Check multi-letter Siemens keywords (CYCLE800, TRAORI, TRAFOOF, SUPA)
        let start = i;
        while i < bytes.len() && (bytes[i].is_ascii_alphanumeric() || bytes[i] == b'.') {
            i += 1;
        }
        let tok = &trimmed[start..i];
        let upper = tok.to_ascii_uppercase();
        if upper.starts_with("CYCLE800") || upper.starts_with("TRAORI") || upper == "TRAFOOF" || upper == "SUPA" {
            codes.push(upper);
            if i < bytes.len() && bytes[i] == b'(' {
                let mut depth = 0i32;
                while i < bytes.len() {
                    if bytes[i] == b'(' { depth += 1; }
                    else if bytes[i] == b')' {
                        depth -= 1;
                        if depth <= 0 { i += 1; break; }
                    }
                    i += 1;
                }
            }
            continue;
        }
        // Single-letter G/M/axis word: e.g. G68.2, G43.4, X10.5, A-35.
        let mut j = start + 1;
        let num_start = j;
        if j < bytes.len() && (bytes[j] == b'-' || bytes[j] == b'+') {
            j += 1;
        }
        while j < bytes.len() && (bytes[j].is_ascii_digit() || bytes[j] == b'.') {
            j += 1;
        }
        if j > num_start {
            let num_str = &trimmed[num_start..j];
            if ch == 'G' || ch == 'M' {
                codes.push(format!("{ch}{num_str}"));
            } else if let Ok(v) = num_str.parse::<f64>() {
                words.insert(ch, v);
            }
            i = j;
        }
    }
    (codes, words)
}

fn parse_cycle800_args(line: &str) -> Option<([f64; 3], f64, f64, f64)> {
    let upper = line.to_ascii_uppercase();
    let idx = upper.find("CYCLE800(")?;
    let rest = &line[idx + "CYCLE800(".len()..];
    let end = rest.find(')')?;
    let inner = rest[..end].trim();
    if inner.is_empty() {
        return None;
    }
    let parts: Vec<&str> = inner.split(',').map(str::trim).collect();
    if parts.len() < 10 {
        return None;
    }
    let ox = parts[4].parse::<f64>().ok()?;
    let oy = parts[5].parse::<f64>().ok()?;
    let oz = parts[6].parse::<f64>().ok()?;
    let c = parts[7].parse::<f64>().ok()?;
    let b = parts[8].parse::<f64>().ok()?;
    let a = parts[9].parse::<f64>().ok()?;
    Some(([ox, oy, oz], a, b, c))
}

fn eval_machine_range(prog: &ExpandedProgram, key: &str, default: (f64, f64)) -> (f64, f64) {
    if let Some(EvalVal::Range(a, b)) = prog.machine.get(key) {
        if let (Some(qa), Some(qb)) = (a.as_qty(), b.as_qty()) {
            return (qa.value.min(qb.value), qa.value.max(qb.value));
        }
    }
    default
}

fn has_g_code(codes: &[String], target: &str) -> bool {
    codes.iter().any(|c| {
        if c == target {
            return true;
        }
        // Handle leading-zero variants like G00 vs G0, G01 vs G1, M06 vs M6
        if let (Some(cp), Some(tp)) = (c.chars().next(), target.chars().next()) {
            if cp == tp && !c.contains('.') && !target.contains('.') {
                if let (Ok(cn), Ok(tn)) = (c[1..].parse::<i32>(), target[1..].parse::<i32>()) {
                    return cn == tn;
                }
            }
        }
        false
    })
}

pub fn verify_mill5_gcode(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    resolution: SimResolution,
) -> GcodeVerificationReport {
    let pocket_map = build_pocket_map(plan, tooling_map);
    let pocket_to_tool: HashMap<usize, String> = pocket_map.iter().map(|(k, &v)| (v, k.clone())).collect();
    let a_lim = eval_machine_range(prog, "a_limits", (-120.0, 120.0));
    let b_lim = eval_machine_range(prog, "b_limits", (-120.0, 120.0));
    let c_lim = eval_machine_range(prog, "c_limits", (-360.0, 360.0));

    let nc_map: BTreeMap<String, String> = match gcode {
        CompiledGcode::Setups(m) => m.clone(),
        CompiledGcode::Single(s) => {
            let mut m = BTreeMap::new();
            m.insert("setup_1".into(), s.clone());
            m
        }
    };

    let mut issues: Vec<GcodeVerifyIssue> = Vec::new();
    let mut programs: Vec<GcodeProgramSummary> = Vec::new();
    let mut replayed_setups: Vec<SetupMotion> = Vec::new();
    let mut total_replayed_moves = 0usize;
    let mut global_max_dev = 0.0f64;

    for (prog_key, nc_text) in &nc_map {
        let setup_idx = parse_setup_key(prog_key).unwrap_or(1);
        let setup_plan = plan.setups.iter().find(|s| s.index == setup_idx);
        let exp_setup = prog.setups.get(setup_idx.saturating_sub(1));
        let retract_z = exp_setup
            .and_then(|s| s.safety.get("retract_z"))
            .and_then(EvalVal::as_qty)
            .map(|q| q.value)
            .unwrap_or(30.0);

        let mut modal_errors = 0usize;
        let mut eq_errors = 0usize;
        let mut sim_moves: Vec<Move> = Vec::new();
        let mut replayed_endpoints: Vec<(usize, String, [f64; 3])> = Vec::new();

        let mut twp_active = false;
        let mut twp_origin = [0.0f64; 3];
        let mut twp_basis = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
        let mut rtcp_active = false;
        let mut g93_active = false;
        let mut safe_retracted = true;
        let mut motion_mode = 0i32; // 0=G00, 1=G01, 2=G02, 3=G03, 81, 83, 84
        let mut active_tool: Option<String> = None;
        let mut cur_local = [0.0, 0.0, retract_z];
        let mut cur_rot = [0.0, 0.0, 0.0];
        let mut cur_axis = [0.0, 0.0, 1.0];
        let mut cur_feed = 600.0;
        let mut saw_m30 = false;

        let to_global = |twp_on: bool,
                         orig: [f64; 3],
                         basis: ([f64; 3], [f64; 3], [f64; 3]),
                         pt: [f64; 3]|
         -> [f64; 3] {
            if twp_on {
                let (u, v, w) = basis;
                [
                    orig[0] + pt[0] * u[0] + pt[1] * v[0] + pt[2] * w[0],
                    orig[1] + pt[0] * u[1] + pt[1] * v[1] + pt[2] * w[1],
                    orig[2] + pt[0] * u[2] + pt[1] * v[2] + pt[2] * w[2],
                ]
            } else {
                pt
            }
        };

        let check_rot_limits = |ln: usize,
                                a: f64,
                                b: f64,
                                c: f64,
                                modal_errors: &mut usize,
                                issues: &mut Vec<GcodeVerifyIssue>| {
            if a < a_lim.0 - 0.01 || a > a_lim.1 + 0.01 {
                *modal_errors += 1;
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC03".into(),
                    severity: Severity::Error,
                    rule: "gcode_rotary_limit".into(),
                    program_key: prog_key.clone(),
                    gcode_line: ln,
                    message: format!("G-code rotary angle A={a:.2}deg exceeds machine A limits ({:.1}..{:.1}deg).", a_lim.0, a_lim.1),
                    hint: Some("Keep all emitted A-axis indexes within machine travel limits.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if b < b_lim.0 - 0.01 || b > b_lim.1 + 0.01 {
                *modal_errors += 1;
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC03".into(),
                    severity: Severity::Error,
                    rule: "gcode_rotary_limit".into(),
                    program_key: prog_key.clone(),
                    gcode_line: ln,
                    message: format!("G-code rotary angle B={b:.2}deg exceeds machine B limits ({:.1}..{:.1}deg).", b_lim.0, b_lim.1),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if c < c_lim.0 - 0.01 || c > c_lim.1 + 0.01 {
                *modal_errors += 1;
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC03".into(),
                    severity: Severity::Error,
                    rule: "gcode_rotary_limit".into(),
                    program_key: prog_key.clone(),
                    gcode_line: ln,
                    message: format!("G-code rotary angle C={c:.2}deg exceeds machine C limits ({:.1}..{:.1}deg).", c_lim.0, c_lim.1),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
        };

        let raw_lines: Vec<&str> = nc_text.lines().collect();
        for (i_ln, raw_line) in raw_lines.iter().enumerate() {
            let ln = i_ln + 1;
            let trim = raw_line.trim();
            if trim.is_empty() || trim == "%" || trim.starts_with('(') || trim.starts_with(';') || trim.starts_with('O') {
                continue;
            }
            let (codes, words) = parse_word_map_5x(trim);

            if has_g_code(&codes, "G28") || has_g_code(&codes, "SUPA") {
                safe_retracted = true;
                cur_local[2] = retract_z;
                continue;
            }
            if has_g_code(&codes, "G93") {
                g93_active = true;
            }
            if has_g_code(&codes, "G94") {
                g93_active = false;
            }
            if has_g_code(&codes, "G80") {
                motion_mode = 0;
            }

            // Tool change modal safety checks
            if has_g_code(&codes, "M06") {
                if twp_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_twp_active_at_tool_change".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Tool change (M06) commanded while tilted work plane (G68.2/CYCLE800) is still active.".into(),
                        hint: Some("Cancel tilted work plane with G69 / CYCLE800() before tool change.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if rtcp_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_rtcp_active_at_tool_change".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Tool change (M06) commanded while 5-axis RTCP (G43.4/TRAORI) is still active.".into(),
                        hint: Some("Cancel RTCP with G49 / TRAFOOF before tool change.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if g93_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_g93_active_at_tool_change".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Tool change (M06) commanded while G93 inverse-time feed is still active.".into(),
                        hint: Some("Restore G94 feed-per-minute before tool change.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if let Some(&t_num) = words.get(&'T') {
                    let pk = t_num.round() as usize;
                    let tname = pocket_to_tool
                        .get(&pk)
                        .cloned()
                        .unwrap_or_else(|| format!("T{pk:02}"));
                    active_tool = Some(tname.clone());
                    sim_moves.push(Move {
                        kind: "tool_change".into(),
                        tool_name: Some(tname),
                        source_line: ln,
                        setup_title: prog_key.clone(),
                        step_index: 1,
                        step_title: prog_key.clone(),
                        ..Default::default()
                    });
                }
                continue;
            }

            // Program end modal safety checks
            if has_g_code(&codes, "M30") {
                saw_m30 = true;
                if twp_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_twp_uncancelled_at_end".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Program ended (M30) with tilted work plane (G68.2/CYCLE800) still active.".into(),
                        hint: Some("Emit G69 or CYCLE800() before M30.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if rtcp_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_rtcp_uncancelled_at_end".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Program ended (M30) with 5-axis RTCP (G43.4/TRAORI) still active.".into(),
                        hint: Some("Emit G49 or TRAFOOF before M30.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if g93_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_g93_uncancelled_at_end".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Program ended (M30) with G93 inverse-time feed still active.".into(),
                        hint: Some("Emit G94 before M30.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                continue;
            }

            // Tilted work plane ON / OFF
            if has_g_code(&codes, "G68.2") {
                if !safe_retracted {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_index_without_retract".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "G68.2 tilted work plane activated without a prior safe-Z retract (G28 Z0.).".into(),
                        hint: Some("Retract to safe Z before indexing rotary axes.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                let ox = *words.get(&'X').unwrap_or(&0.0);
                let oy = *words.get(&'Y').unwrap_or(&0.0);
                let oz = *words.get(&'Z').unwrap_or(&0.0);
                let c_deg = *words.get(&'I').unwrap_or(&0.0);
                let b_deg = *words.get(&'J').unwrap_or(&0.0);
                let a_deg = *words.get(&'K').unwrap_or(&0.0);
                check_rot_limits(ln, a_deg, b_deg, c_deg, &mut modal_errors, &mut issues);
                twp_active = true;
                twp_origin = [ox, oy, oz];
                twp_basis = crate::compiler_mill5::work_plane_basis(a_deg, b_deg, c_deg);
                cur_rot = [a_deg, b_deg, c_deg];
                cur_axis = twp_basis.2;
                cur_local = [0.0, 0.0, retract_z];
                sim_moves.push(Move {
                    kind: "work_plane_on".into(),
                    x: Some(ox),
                    y: Some(oy),
                    z: Some(oz),
                    a: Some(a_deg),
                    b: Some(b_deg),
                    c: Some(c_deg),
                    tx: Some(cur_axis[0]),
                    ty: Some(cur_axis[1]),
                    tz: Some(cur_axis[2]),
                    meta: json!({
                        "origin": [ox, oy, oz],
                        "tilt_a_deg": a_deg,
                        "tilt_b_deg": b_deg,
                        "rotate_c_deg": c_deg,
                        "axis": cur_axis,
                    }),
                    source_line: ln,
                    setup_title: prog_key.clone(),
                    step_index: 1,
                    step_title: prog_key.clone(),
                    ..Default::default()
                });
                continue;
            }
            if has_g_code(&codes, "G69") {
                twp_active = false;
                twp_origin = [0.0, 0.0, 0.0];
                twp_basis = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
                cur_rot = [0.0, 0.0, 0.0];
                cur_axis = [0.0, 0.0, 1.0];
                sim_moves.push(Move {
                    kind: "work_plane_off".into(),
                    source_line: ln,
                    setup_title: prog_key.clone(),
                    step_index: 1,
                    step_title: prog_key.clone(),
                    ..Default::default()
                });
                continue;
            }
            if codes.iter().any(|c| c.starts_with("CYCLE800")) {
                if let Some((orig, a_deg, b_deg, c_deg)) = parse_cycle800_args(trim) {
                    if !safe_retracted {
                        modal_errors += 1;
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_index_without_retract".into(),
                            program_key: prog_key.clone(),
                            gcode_line: ln,
                            message: "CYCLE800 tilted work plane activated without a prior SUPA G00 Z0. safe retract.".into(),
                            hint: None,
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    check_rot_limits(ln, a_deg, b_deg, c_deg, &mut modal_errors, &mut issues);
                    twp_active = true;
                    twp_origin = orig;
                    twp_basis = crate::compiler_mill5::work_plane_basis(a_deg, b_deg, c_deg);
                    cur_rot = [a_deg, b_deg, c_deg];
                    cur_axis = twp_basis.2;
                    cur_local = [0.0, 0.0, retract_z];
                    sim_moves.push(Move {
                        kind: "work_plane_on".into(),
                        x: Some(orig[0]),
                        y: Some(orig[1]),
                        z: Some(orig[2]),
                        a: Some(a_deg),
                        b: Some(b_deg),
                        c: Some(c_deg),
                        tx: Some(cur_axis[0]),
                        ty: Some(cur_axis[1]),
                        tz: Some(cur_axis[2]),
                        meta: json!({
                            "origin": orig,
                            "tilt_a_deg": a_deg,
                            "tilt_b_deg": b_deg,
                            "rotate_c_deg": c_deg,
                            "axis": cur_axis,
                        }),
                        source_line: ln,
                        setup_title: prog_key.clone(),
                        step_index: 1,
                        step_title: prog_key.clone(),
                        ..Default::default()
                    });
                } else {
                    twp_active = false;
                    twp_origin = [0.0, 0.0, 0.0];
                    twp_basis = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
                    cur_rot = [0.0, 0.0, 0.0];
                    cur_axis = [0.0, 0.0, 1.0];
                    sim_moves.push(Move {
                        kind: "work_plane_off".into(),
                        source_line: ln,
                        setup_title: prog_key.clone(),
                        step_index: 1,
                        step_title: prog_key.clone(),
                        ..Default::default()
                    });
                }
                continue;
            }

            // RTCP ON / OFF
            if has_g_code(&codes, "G43.4") || codes.iter().any(|c| c.starts_with("TRAORI")) {
                rtcp_active = true;
                sim_moves.push(Move {
                    kind: "rtcp_on".into(),
                    tool_name: active_tool.clone(),
                    source_line: ln,
                    setup_title: prog_key.clone(),
                    step_index: 1,
                    step_title: prog_key.clone(),
                    ..Default::default()
                });
                continue;
            }
            if has_g_code(&codes, "G49") || codes.iter().any(|c| c == "TRAFOOF") {
                if rtcp_active {
                    rtcp_active = false;
                    sim_moves.push(Move {
                        kind: "rtcp_off".into(),
                        tool_name: active_tool.clone(),
                        source_line: ln,
                        setup_title: prog_key.clone(),
                        step_index: 1,
                        step_title: prog_key.clone(),
                        ..Default::default()
                    });
                }
                continue;
            }
            if has_g_code(&codes, "G53.1") {
                continue;
            }

            // Update motion mode
            if has_g_code(&codes, "G00") { motion_mode = 0; }
            else if has_g_code(&codes, "G01") { motion_mode = 1; }
            else if has_g_code(&codes, "G02") { motion_mode = 2; }
            else if has_g_code(&codes, "G03") { motion_mode = 3; }
            else if has_g_code(&codes, "G81") { motion_mode = 81; }
            else if has_g_code(&codes, "G83") { motion_mode = 83; }
            else if has_g_code(&codes, "G84") { motion_mode = 84; }

            if let Some(&f) = words.get(&'F') {
                cur_feed = f;
            }

            // Skip pure G43 H.. Z.. tool-length pickup if it's just rapid Z
            let has_xyz = words.contains_key(&'X') || words.contains_key(&'Y') || words.contains_key(&'Z');
            let has_rot = words.contains_key(&'A') || words.contains_key(&'B') || words.contains_key(&'C');
            let has_ij = words.contains_key(&'I') || words.contains_key(&'J');
            if !has_xyz && !has_rot && !has_ij {
                continue;
            }

            // Pure rotary unwind/home (G00 A0. B0. C0.) outside RTCP
            if has_rot && !has_xyz && !rtcp_active {
                let na = *words.get(&'A').unwrap_or(&cur_rot[0]);
                let nb = *words.get(&'B').unwrap_or(&cur_rot[1]);
                let nc = *words.get(&'C').unwrap_or(&cur_rot[2]);
                check_rot_limits(ln, na, nb, nc, &mut modal_errors, &mut issues);
                cur_rot = [na, nb, nc];
                continue;
            }

            let nx = *words.get(&'X').unwrap_or(&cur_local[0]);
            let ny = *words.get(&'Y').unwrap_or(&cur_local[1]);
            let nz = *words.get(&'Z').unwrap_or(&cur_local[2]);

            if rtcp_active {
                let na = *words.get(&'A').unwrap_or(&cur_rot[0]);
                let nb = *words.get(&'B').unwrap_or(&cur_rot[1]);
                let nc = *words.get(&'C').unwrap_or(&cur_rot[2]);
                check_rot_limits(ln, na, nb, nc, &mut modal_errors, &mut issues);
                cur_rot = [na, nb, nc];
                cur_axis = crate::compiler_mill5::work_plane_basis(na, nb, nc).2;
            }

            let g = if rtcp_active {
                [nx, ny, nz]
            } else {
                to_global(twp_active, twp_origin, twp_basis, [nx, ny, nz])
            };

            // Ignore pure tool-length-pickup G43 Z line if we already know it's safe air
            let is_g43 = has_g_code(&codes, "G43");
            if is_g43 {
                cur_local = [nx, ny, nz];
                safe_retracted = false;
                continue;
            }

            safe_retracted = false;

            if g93_active && matches!(motion_mode, 1 | 2 | 3) && !words.contains_key(&'F') {
                modal_errors += 1;
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_g93_missing_feed".into(),
                    program_key: prog_key.clone(),
                    gcode_line: ln,
                    message: "G93 inverse-time feed cutting move is missing a required non-modal F word.".into(),
                    hint: Some("In G93 mode, every cutting block must include an explicit F word.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }

            let kind = match motion_mode {
                0 => "rapid",
                1 => "linear",
                2 => "arc_cw",
                3 => "arc_ccw",
                81 => "cycle_drill",
                83 => "cycle_peck",
                84 => "cycle_tap",
                _ => "linear",
            };

            let mut post_local_z = nz;
            let mut meta = serde_json::Map::new();
            if matches!(motion_mode, 81 | 83 | 84) {
                let r_pl = *words.get(&'R').unwrap_or(&2.0);
                let entry = to_global(twp_active, twp_origin, twp_basis, [nx, ny, r_pl]);
                meta.insert("r_plane_mm".into(), json!(r_pl));
                meta.insert("entry_xyz".into(), json!(entry));
                meta.insert("r_plane_pt".into(), json!(entry));
                meta.insert("depth_mm".into(), json!((r_pl - nz).abs()));
                if let Some(&q) = words.get(&'Q') {
                    meta.insert("peck_mm".into(), json!(q));
                }
                post_local_z = r_pl;
            } else if matches!(motion_mode, 2 | 3) {
                let before_issues = issues.len();
                validate_mill_arc(
                    ln,
                    prog_key,
                    setup_idx,
                    cur_local[0],
                    cur_local[1],
                    nx,
                    ny,
                    words.get(&'I').copied(),
                    words.get(&'J').copied(),
                    words.get(&'R').copied(),
                    &mut issues,
                );
                if issues.len() > before_issues {
                    modal_errors += issues.len() - before_issues;
                }
                let ii = *words.get(&'I').unwrap_or(&0.0);
                let jj = *words.get(&'J').unwrap_or(&0.0);
                let gc = to_global(twp_active, twp_origin, twp_basis, [cur_local[0] + ii, cur_local[1] + jj, nz]);
                meta.insert("arc_center".into(), json!(gc));
                meta.insert("plane_u".into(), json!(twp_basis.0));
                meta.insert("plane_v".into(), json!(twp_basis.1));
                meta.insert("plane_w".into(), json!(twp_basis.2));
            }

            let mv = Move {
                kind: kind.to_string(),
                x: Some(g[0]),
                y: Some(g[1]),
                z: Some(g[2]),
                a: Some(cur_rot[0]),
                b: Some(cur_rot[1]),
                c: Some(cur_rot[2]),
                tx: Some(cur_axis[0]),
                ty: Some(cur_axis[1]),
                tz: Some(cur_axis[2]),
                i: words.get(&'I').copied(),
                j: words.get(&'J').copied(),
                feed: if motion_mode != 0 { Some(cur_feed) } else { None },
                tool_name: active_tool.clone(),
                meta: serde_json::Value::Object(meta),
                setup_title: prog_key.clone(),
                step_index: 1,
                step_title: prog_key.clone(),
                op_kind: kind.to_string(),
                source_line: ln,
                ..Default::default()
            };
            sim_moves.push(mv);
            if matches!(kind, "linear" | "arc_cw" | "arc_ccw" | "cycle_drill" | "cycle_peck" | "cycle_tap") {
                replayed_endpoints.push((ln, kind.to_string(), g));
            }
            cur_local = [nx, ny, post_local_z];
        }

        if !saw_m30 {
            modal_errors += 1;
            issues.push(GcodeVerifyIssue {
                code: "CNC-GC01".into(),
                severity: Severity::Error,
                rule: "gcode_missing_m30".into(),
                program_key: prog_key.clone(),
                gcode_line: raw_lines.len().max(1),
                message: "5-axis NC program missing M30 program end.".into(),
                hint: None,
                setup_index: Some(setup_idx),
                source_line: None,
            });
        }

        // Compare replayed cutting endpoints against expected MotionPlan cutting endpoints
        let mut prog_max_dev = 0.0f64;
        if let Some(sp) = setup_plan {
            let mut expected: Vec<(usize, &str, [f64; 3])> = Vec::new();
            let mut exp_rtcp = false;
            let mut emx: Option<String> = None;
            let mut emy: Option<String> = None;
            let mut emz: Option<String> = None;
            let mut ema: Option<String> = None;
            let mut emb: Option<String> = None;
            let mut emc: Option<String> = None;
            for m in &sp.moves {
                match m.kind.as_str() {
                    "tool_change" | "work_plane_on" | "work_plane_off" => {
                        emx = None; emy = None; emz = None; ema = None; emb = None; emc = None;
                    }
                    "rtcp_on" => {
                        exp_rtcp = true;
                        emx = None; emy = None; emz = None; ema = None; emb = None; emc = None;
                    }
                    "rtcp_off" => {
                        exp_rtcp = false;
                        emx = None; emy = None; emz = None; ema = None; emb = None; emc = None;
                    }
                    "rapid" => {
                        let (px, py, pz) = if exp_rtcp {
                            (m.x, m.y, m.z)
                        } else {
                            (
                                m.meta["local_x"].as_f64().or(m.x),
                                m.meta["local_y"].as_f64().or(m.y),
                                m.meta["local_z"].as_f64().or(m.z),
                            )
                        };
                        if let Some(v) = px { emx = Some(fmt_modal(v)); }
                        if let Some(v) = py { emy = Some(fmt_modal(v)); }
                        if let Some(v) = pz { emz = Some(fmt_modal(v)); }
                        if exp_rtcp {
                            if let Some(a) = m.a.filter(|&a| a.abs() > 1e-4 || m.b.map_or(true, |b| b.abs() <= 1e-4) || ema.is_some()) {
                                ema = Some(fmt_modal(a));
                            }
                            if let Some(b) = m.b.filter(|&b| b.abs() > 1e-4 || emb.is_some()) {
                                emb = Some(fmt_modal(b));
                            }
                            if let Some(c) = m.c { emc = Some(fmt_modal(c)); }
                        }
                    }
                    "linear" => {
                        let (px, py, pz) = if exp_rtcp {
                            (m.x, m.y, m.z)
                        } else {
                            (
                                m.meta["local_x"].as_f64().or(m.x),
                                m.meta["local_y"].as_f64().or(m.y),
                                m.meta["local_z"].as_f64().or(m.z),
                            )
                        };
                        let fx = px.map(fmt_modal);
                        let fy = py.map(fmt_modal);
                        let fz = pz.map(fmt_modal);
                        let fa = if exp_rtcp {
                            m.a.filter(|&a| a.abs() > 1e-4 || m.b.map_or(true, |b| b.abs() <= 1e-4) || ema.is_some()).map(fmt_modal)
                        } else { None };
                        let fb = if exp_rtcp {
                            m.b.filter(|&b| b.abs() > 1e-4 || emb.is_some()).map(fmt_modal)
                        } else { None };
                        let fc = if exp_rtcp { m.c.map(fmt_modal) } else { None };
                        let changed = fx.as_ref().is_some_and(|s| emx.as_deref() != Some(s.as_str()))
                            || fy.as_ref().is_some_and(|s| emy.as_deref() != Some(s.as_str()))
                            || fz.as_ref().is_some_and(|s| emz.as_deref() != Some(s.as_str()))
                            || fa.as_ref().is_some_and(|s| ema.as_deref() != Some(s.as_str()))
                            || fb.as_ref().is_some_and(|s| emb.as_deref() != Some(s.as_str()))
                            || fc.as_ref().is_some_and(|s| emc.as_deref() != Some(s.as_str()));
                        if changed {
                            if let Some(s) = fx { emx = Some(s); }
                            if let Some(s) = fy { emy = Some(s); }
                            if let Some(s) = fz { emz = Some(s); }
                            if let Some(s) = fa { ema = Some(s); }
                            if let Some(s) = fb { emb = Some(s); }
                            if let Some(s) = fc { emc = Some(s); }
                            if let (Some(x), Some(y), Some(z)) = (m.x, m.y, m.z) {
                                expected.push((m.source_line, m.kind.as_str(), [x, y, z]));
                            }
                        }
                    }
                    "arc_cw" | "arc_ccw" => {
                        let px = m.meta["local_x"].as_f64().or(m.x);
                        let py = m.meta["local_y"].as_f64().or(m.y);
                        let pz = m.meta["local_z"].as_f64().or(m.z);
                        if let Some(v) = px { emx = Some(fmt_modal(v)); }
                        if let Some(v) = py { emy = Some(fmt_modal(v)); }
                        if let Some(v) = pz { emz = Some(fmt_modal(v)); }
                        if let (Some(x), Some(y), Some(z)) = (m.x, m.y, m.z) {
                            expected.push((m.source_line, m.kind.as_str(), [x, y, z]));
                        }
                    }
                    "cycle_drill" | "cycle_peck" | "cycle_tap" => {
                        emx = None; emy = None; emz = None; ema = None; emb = None; emc = None;
                        if let (Some(x), Some(y), Some(z)) = (m.x, m.y, m.z) {
                            expected.push((m.source_line, m.kind.as_str(), [x, y, z]));
                        }
                    }
                    _ => {}
                }
            }

            let n_cmp = expected.len().min(replayed_endpoints.len());
            let mut reported = 0usize;
            for k in 0..n_cmp {
                let (src_ln, ek, ep) = expected[k];
                let (gc_ln, ref ak, ap) = replayed_endpoints[k];
                if ek != ak {
                    eq_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: prog_key.clone(),
                        gcode_line: gc_ln,
                        message: format!("5-axis motion type mismatch at cut #{}: G-code '{}', expected '{}'.", k + 1, ak, ek),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(src_ln),
                    });
                    break;
                }
                let d = ((ep[0] - ap[0]).powi(2) + (ep[1] - ap[1]).powi(2) + (ep[2] - ap[2]).powi(2)).sqrt();
                prog_max_dev = prog_max_dev.max(d);
                if d > POS_TOL_MM && reported < 5 {
                    reported += 1;
                    eq_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: prog_key.clone(),
                        gcode_line: gc_ln,
                        message: format!(
                            "5-axis endpoint mismatch ({d:.3}mm): G-code ({:.3}, {:.3}, {:.3}) vs ClearNC ({:.3}, {:.3}, {:.3}).",
                            ap[0], ap[1], ap[2], ep[0], ep[1], ep[2]
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(src_ln),
                    });
                }
            }
            if expected.len() != replayed_endpoints.len() && reported == 0 {
                eq_errors += 1;
                let last_ln = replayed_endpoints.last().map(|x| x.0).unwrap_or(1);
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC04".into(),
                    severity: Severity::Error,
                    rule: "gcode_motion_mismatch".into(),
                    program_key: prog_key.clone(),
                    gcode_line: last_ln,
                    message: format!(
                        "5-axis cut move count mismatch: G-code replayed {}, expected {}.",
                        replayed_endpoints.len(),
                        expected.len()
                    ),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
        }

        let replayed_count = sim_moves.len();
        total_replayed_moves += replayed_count;
        global_max_dev = global_max_dev.max(prog_max_dev);

        replayed_setups.push(SetupMotion {
            index: setup_idx,
            title: setup_plan.map(|s| s.title.clone()).unwrap_or_else(|| prog_key.clone()),
            orientation: setup_plan.map(|s| s.orientation.clone()).unwrap_or_else(|| "+Z".into()),
            work_offset: setup_plan.map(|s| s.work_offset.clone()).unwrap_or_else(|| "G54".into()),
            moves: sim_moves,
        });

        programs.push(GcodeProgramSummary {
            program_key: prog_key.clone(),
            kind: "mill_5axis".into(),
            ok: modal_errors == 0 && eq_errors == 0,
            total_lines: raw_lines.len(),
            replayed_moves: replayed_count,
            modal_errors,
            equivalence_errors: eq_errors,
            sim_collisions: 0,
            part_gouges: 0,
            max_deviation_mm: (prog_max_dev * 10000.0).round() / 10000.0,
        });
    }

    // Feed replayed 5-axis G-code directly through 3D volumetric simulate_mill5!
    let replay_plan = MotionPlan {
        program_name: plan.program_name.clone(),
        flavor: prog.flavor.clone(),
        material: prog.material.clone(),
        tools_used: plan.tools_used.clone(),
        setups: replayed_setups,
    };
    let gc_sim = simulate_program_with_resolution(prog, &replay_plan, resolution);
    let mut sim_collisions_total = 0usize;
    for col in &gc_sim.collisions {
        sim_collisions_total += 1;
        let pk = format!("setup_{}", col.setup_index);
        if let Some(ps) = programs.iter_mut().find(|p| p.program_key == pk) {
            ps.sim_collisions += 1;
            ps.ok = false;
        }
        issues.push(GcodeVerifyIssue {
            code: "CNC-GC05".into(),
            severity: Severity::Error,
            rule: "gcode_replay_crash".into(),
            program_key: pk,
            gcode_line: col.source_line.max(1),
            message: format!("G-code 3D 5-axis replay collision [{}]: {}", col.code, col.message),
            hint: Some("Inspect highlighted G-code line and tool/fixture clearance.".into()),
            setup_index: Some(col.setup_index),
            source_line: None,
        });
    }

    let error_count = issues.iter().filter(|i| i.severity == Severity::Error).count();
    let warning_count = issues.iter().filter(|i| i.severity == Severity::Warning).count();

    GcodeVerificationReport {
        ok: error_count == 0,
        controller: controller.to_string(),
        flavor: prog.flavor.clone(),
        programs_checked: programs.len(),
        total_replayed_moves,
        max_deviation_mm: (global_max_dev * 10000.0).round() / 10000.0,
        error_count,
        warning_count,
        sim_collisions_total,
        part_gouges_total: 0,
        programs,
        issues,
        gouges: Vec::new(),
        gcode_simulation: Some(gc_sim),
    }
}

// ============================================================================
// MILL-TURN (MAZAK INTEGREX i-200ST) G-CODE VERIFIER
// ============================================================================

pub fn verify_millturn_gcode(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    resolution: SimResolution,
) -> GcodeVerificationReport {
    let pocket_map = build_pocket_map(plan, tooling_map);
    let pocket_to_tool: HashMap<usize, String> = pocket_map.iter().map(|(k, &v)| (v, k.clone())).collect();
    let b_lim = eval_machine_range(prog, "b_limits", (-30.0, 210.0));
    let c_lim = eval_machine_range(prog, "c_limits", (-360.0, 360.0));
    let stock_dia = q_val(prog.stock.get("dia").or_else(|| prog.stock.get("od")), &[Dimension::Length, Dimension::Diameter])
        .unwrap_or(50.0);

    let nc_map: BTreeMap<String, String> = match gcode {
        CompiledGcode::Setups(m) => m.clone(),
        CompiledGcode::Single(s) => {
            let mut m = BTreeMap::new();
            m.insert("setup_1".into(), s.clone());
            m
        }
    };

    let mut issues: Vec<GcodeVerifyIssue> = Vec::new();
    let mut programs: Vec<GcodeProgramSummary> = Vec::new();
    let mut replayed_setups: Vec<SetupMotion> = Vec::new();
    let mut total_replayed_moves = 0usize;
    let mut global_max_dev = 0.0f64;

    for (prog_key, nc_text) in &nc_map {
        let setup_idx = parse_setup_key(prog_key).unwrap_or(1);
        let setup_plan = plan.setups.iter().find(|s| s.index == setup_idx);
        let exp_setup = prog.setups.get(setup_idx.saturating_sub(1));
        let retract_z = exp_setup
            .and_then(|s| s.safety.get("retract_z"))
            .and_then(EvalVal::as_qty)
            .map(|q| q.value)
            .unwrap_or(30.0);

        let mut modal_errors = 0usize;
        let mut eq_errors = 0usize;
        let mut sim_moves: Vec<Move> = Vec::new();
        let mut replayed_endpoints: Vec<(usize, String, [f64; 3])> = Vec::new();

        let mut in_mill_mode = false;
        let mut cur_spindle = "main".to_string();
        let mut g50_set = false;
        let mut g96_active = false;
        let mut twp_active = false;
        let mut twp_origin = [0.0f64; 3];
        let mut twp_basis = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
        let mut cur_b = 90.0f64;
        let mut cur_c = 0.0f64;
        let mut cur_axis = [1.0, 0.0, 0.0];
        let mut motion_mode = 0i32;
        let mut active_tool: Option<String> = None;
        let mut cur_local = [0.0, 0.0, retract_z];
        let mut cur_dia = stock_dia + 80.0;
        let mut cur_z = 50.0;
        let mut cur_feed = 0.2;
        let mut sync_active = false;
        let mut in_transfer_block = false;
        let mut saw_m30 = false;
        let mut pending_g74_r: Option<f64> = None;

        let to_global = |twp_on: bool,
                         orig: [f64; 3],
                         basis: ([f64; 3], [f64; 3], [f64; 3]),
                         pt: [f64; 3]|
         -> [f64; 3] {
            if twp_on {
                let (u, v, w) = basis;
                [
                    orig[0] + pt[0] * u[0] + pt[1] * v[0] + pt[2] * w[0],
                    orig[1] + pt[0] * u[1] + pt[1] * v[1] + pt[2] * w[1],
                    orig[2] + pt[0] * u[2] + pt[1] * v[2] + pt[2] * w[2],
                ]
            } else {
                pt
            }
        };

        let raw_lines: Vec<&str> = nc_text.lines().collect();
        for (i_ln, raw_line) in raw_lines.iter().enumerate() {
            let ln = i_ln + 1;
            let trim = raw_line.trim();
            if trim.is_empty() || trim == "%" || trim.starts_with('(') || trim.starts_with(';') || trim.starts_with('O') {
                continue;
            }
            let (codes, words) = parse_word_map_5x(trim);

            if has_g_code(&codes, "G28") {
                cur_local[2] = retract_z;
                continue;
            }
            if has_g_code(&codes, "G80") {
                motion_mode = 0;
            }
            if has_g_code(&codes, "G55") {
                cur_spindle = "sub".into();
                in_transfer_block = false;
                continue;
            }
            if has_g_code(&codes, "G54") {
                continue;
            }

            // Mazak mode switches
            if has_g_code(&codes, "M202") {
                if twp_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_twp_uncancelled".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Switched to turning mode (M202) while tilted work plane G68.2 is still active (missing G69).".into(),
                        hint: Some("Cancel tilted work plane with G69 before M202.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                in_mill_mode = false;
                sim_moves.push(Move {
                    kind: "mode_turn".into(),
                    meta: json!({ "spindle": cur_spindle, "mt_mode": "turn" }),
                    source_line: ln,
                    setup_title: prog_key.clone(),
                    step_index: 1,
                    step_title: prog_key.clone(),
                    ..Default::default()
                });
                continue;
            }
            if has_g_code(&codes, "M200") {
                in_mill_mode = true;
                sim_moves.push(Move {
                    kind: "mode_mill".into(),
                    meta: json!({ "spindle": cur_spindle, "mt_mode": "mill" }),
                    source_line: ln,
                    setup_title: prog_key.clone(),
                    step_index: 1,
                    step_title: prog_key.clone(),
                    ..Default::default()
                });
                continue;
            }

            // Live milling spindle interlock
            if has_g_code(&codes, "M203") {
                if !in_mill_mode {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_mill_in_turn_mode".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Live milling spindle M203 commanded while machine is in turning mode (M202).".into(),
                        hint: Some("Switch to Mazak milling mode (M200) before starting the live milling spindle.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                continue;
            }

            // Spindle sync & sub-spindle transfer
            if has_g_code(&codes, "M511") {
                sync_active = true;
                in_transfer_block = true;
                continue;
            }
            if has_g_code(&codes, "M510") {
                sync_active = false;
                continue;
            }
            if has_g_code(&codes, "M306") {
                if !sync_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_transfer_without_sync".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Sub-spindle chuck clamp (M306) commanded without prior spindle phase sync (M511).".into(),
                        hint: Some("Emit M511 before gripping the rotating part with M306.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                continue;
            }

            // G50 / G96 / G97 checks
            if has_g_code(&codes, "G50") {
                if words.get(&'S').is_some_and(|&v| v > 0.0) {
                    g50_set = true;
                }
                continue;
            }
            if has_g_code(&codes, "G96") {
                g96_active = true;
                if !g50_set {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_g96_without_g50".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Constant surface speed G96 activated without prior G50 S<max_rpm> spindle clamp!".into(),
                        hint: Some("Emit G50 S<max_rpm> before G96.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                continue;
            }
            if has_g_code(&codes, "G97") {
                g96_active = false;
                continue;
            }

            // Tool change (M06 in mill mode, or Txxxx in turn mode)
            if has_g_code(&codes, "M06") {
                if twp_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_twp_uncancelled".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Tool change M06 commanded while tilted work plane G68.2 is still active.".into(),
                        hint: Some("Emit G69 before M06.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if let Some(&t_num) = words.get(&'T') {
                    let pk = t_num.round() as usize;
                    active_tool = Some(pocket_to_tool.get(&pk).cloned().unwrap_or_else(|| format!("T{pk:02}")));
                    sim_moves.push(Move {
                        kind: "tool_change".into(),
                        tool_name: active_tool.clone(),
                        source_line: ln,
                        setup_title: prog_key.clone(),
                        step_index: 1,
                        step_title: prog_key.clone(),
                        ..Default::default()
                    });
                }
                continue;
            }
            if !in_mill_mode && words.contains_key(&'T') && !has_g_code(&codes, "M06") {
                let t_raw = words[&'T'].round() as usize;
                let st = if t_raw >= 100 { t_raw / 100 } else { t_raw };
                active_tool = Some(pocket_to_tool.get(&st).cloned().unwrap_or_else(|| format!("T{st:02}")));
                sim_moves.push(Move {
                    kind: "tool_change".into(),
                    tool_name: active_tool.clone(),
                    source_line: ln,
                    setup_title: prog_key.clone(),
                    step_index: 1,
                    step_title: prog_key.clone(),
                    ..Default::default()
                });
                continue;
            }

            // M30 end checks
            if has_g_code(&codes, "M30") {
                saw_m30 = true;
                if twp_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_twp_uncancelled".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Program ended (M30) with tilted work plane G68.2 still active (missing G69).".into(),
                        hint: Some("Emit G69 before M30.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                continue;
            }

            // G68.2 / G69 tilted working plane
            if has_g_code(&codes, "G68.2") {
                if !in_mill_mode {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_mill_in_turn_mode".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Tilted work plane G68.2 activated while in turning mode (M202).".into(),
                        hint: Some("Emit M200 (mill mode) before G68.2.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                let ox = *words.get(&'X').unwrap_or(&0.0);
                let oy = *words.get(&'Y').unwrap_or(&0.0);
                let oz = *words.get(&'Z').unwrap_or(&0.0);
                let c_deg = *words.get(&'I').unwrap_or(&0.0);
                let b_deg = *words.get(&'J').unwrap_or(&0.0);
                if b_deg < b_lim.0 - 0.01 || b_deg > b_lim.1 + 0.01 {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC03".into(),
                        severity: Severity::Error,
                        rule: "gcode_rotary_limit".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: format!("INTEGREX B-axis angle B={b_deg:.2}deg exceeds b_limits ({:.1}..{:.1}deg).", b_lim.0, b_lim.1),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if c_deg < c_lim.0 - 0.01 || c_deg > c_lim.1 + 0.01 {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC03".into(),
                        severity: Severity::Error,
                        rule: "gcode_rotary_limit".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: format!("INTEGREX C-axis angle C={c_deg:.2}deg exceeds c_limits ({:.1}..{:.1}deg).", c_lim.0, c_lim.1),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                twp_active = true;
                twp_origin = [ox, oy, oz];
                twp_basis = crate::compiler_millturn::integrex_work_plane_basis(b_deg, c_deg);
                cur_b = b_deg;
                cur_c = c_deg;
                cur_axis = twp_basis.2;
                cur_local = [0.0, 0.0, retract_z];
                sim_moves.push(Move {
                    kind: "work_plane_on".into(),
                    x: Some(ox),
                    y: Some(oy),
                    z: Some(oz),
                    b: Some(b_deg),
                    c: Some(c_deg),
                    tx: Some(cur_axis[0]),
                    ty: Some(cur_axis[1]),
                    tz: Some(cur_axis[2]),
                    meta: json!({
                        "origin": [ox, oy, oz],
                        "tilt_b_deg": b_deg,
                        "rotate_c_deg": c_deg,
                        "axis": cur_axis,
                        "mt_mode": "mill",
                    }),
                    source_line: ln,
                    setup_title: prog_key.clone(),
                    step_index: 1,
                    step_title: prog_key.clone(),
                    ..Default::default()
                });
                continue;
            }
            if has_g_code(&codes, "G69") {
                twp_active = false;
                twp_origin = [0.0, 0.0, 0.0];
                twp_basis = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
                cur_b = 0.0;
                cur_c = 0.0;
                cur_axis = [0.0, 0.0, 1.0];
                sim_moves.push(Move {
                    kind: "work_plane_off".into(),
                    source_line: ln,
                    setup_title: prog_key.clone(),
                    step_index: 1,
                    step_title: prog_key.clone(),
                    ..Default::default()
                });
                continue;
            }
            if has_g_code(&codes, "G53.1") || has_g_code(&codes, "G49") {
                continue;
            }

            // Threading G92
            if has_g_code(&codes, "G92") {
                if g96_active {
                    modal_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_thread_in_g96".into(),
                        program_key: prog_key.clone(),
                        gcode_line: ln,
                        message: "Threading pass G92 executed in G96 CSS mode instead of G97 constant RPM!".into(),
                        hint: Some("Switch to G97 fixed RPM before threading.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                let pass_dia = *words.get(&'X').unwrap_or(&cur_dia);
                let z_end = *words.get(&'Z').unwrap_or(&cur_z);
                let pitch = *words.get(&'F').unwrap_or(&1.5);
                sim_moves.push(Move {
                    kind: "cycle_thread".into(),
                    dia: Some(pass_dia),
                    x: Some(pass_dia * 0.5),
                    y: Some(0.0),
                    z: Some(z_end),
                    feed: Some(pitch),
                    tool_name: active_tool.clone(),
                    op_kind: "thread".into(),
                    meta: json!({
                        "mt_turn": true,
                        "mt_mode": "turn",
                        "spindle": cur_spindle,
                        "z_start_mm": cur_z,
                        "z_end_mm": z_end,
                        "major_dia_mm": pass_dia + 0.65 * pitch,
                        "pitch_mm": pitch,
                    }),
                    source_line: ln,
                    setup_title: prog_key.clone(),
                    step_index: 1,
                    step_title: prog_key.clone(),
                    ..Default::default()
                });
                continue;
            }

            // Lathe peck drill G74
            if has_g_code(&codes, "G74") {
                if !words.contains_key(&'Z') && words.contains_key(&'R') {
                    pending_g74_r = words.get(&'R').copied();
                    continue;
                }
                let z_end = *words.get(&'Z').unwrap_or(&cur_z);
                let _r = pending_g74_r.take().unwrap_or(2.0);
                sim_moves.push(Move {
                    kind: "cycle_peck".into(),
                    dia: Some(0.0),
                    x: Some(0.0),
                    y: Some(0.0),
                    z: Some(z_end),
                    feed: words.get(&'F').copied().or(Some(cur_feed)),
                    tool_name: active_tool.clone(),
                    op_kind: "drill".into(),
                    meta: json!({
                        "mt_turn": true,
                        "mt_mode": "turn",
                        "spindle": cur_spindle,
                        "depth_mm": (z_end - cur_z).abs(),
                    }),
                    source_line: ln,
                    setup_title: prog_key.clone(),
                    step_index: 1,
                    step_title: prog_key.clone(),
                    ..Default::default()
                });
                continue;
            }

            // Update motion mode & feed
            if has_g_code(&codes, "G00") { motion_mode = 0; }
            else if has_g_code(&codes, "G01") { motion_mode = 1; }
            else if has_g_code(&codes, "G02") { motion_mode = 2; }
            else if has_g_code(&codes, "G03") { motion_mode = 3; }
            else if has_g_code(&codes, "G81") { motion_mode = 81; }
            else if has_g_code(&codes, "G83") { motion_mode = 83; }
            else if has_g_code(&codes, "G84") { motion_mode = 84; }

            if let Some(&f) = words.get(&'F') {
                cur_feed = f;
            }

            // Sub-spindle W-axis positioning
            if words.contains_key(&'W') && !words.contains_key(&'X') && !words.contains_key(&'Z') {
                continue;
            }

            let has_xyz = words.contains_key(&'X') || words.contains_key(&'Y') || words.contains_key(&'Z');
            let has_ij = words.contains_key(&'I') || words.contains_key(&'J');
            if !has_xyz && !has_ij {
                continue;
            }

            // Skip pure G43 H.. Z.. tool length pickup
            if has_g_code(&codes, "G43") {
                let nx = *words.get(&'X').unwrap_or(&cur_local[0]);
                let ny = *words.get(&'Y').unwrap_or(&cur_local[1]);
                let nz = *words.get(&'Z').unwrap_or(&cur_local[2]);
                cur_local = [nx, ny, nz];
                continue;
            }

            if in_mill_mode {
                let nx = *words.get(&'X').unwrap_or(&cur_local[0]);
                let ny = *words.get(&'Y').unwrap_or(&cur_local[1]);
                let nz = *words.get(&'Z').unwrap_or(&cur_local[2]);
                let g = to_global(twp_active, twp_origin, twp_basis, [nx, ny, nz]);
                let kind = match motion_mode {
                    0 => "rapid",
                    1 => "linear",
                    2 => "arc_cw",
                    3 => "arc_ccw",
                    81 => "cycle_drill",
                    83 => "cycle_peck",
                    84 => "cycle_tap",
                    _ => "linear",
                };
                let mut post_lz = nz;
                let mut meta = serde_json::Map::new();
                meta.insert("mt_mode".into(), json!("mill"));
                meta.insert("spindle".into(), json!(cur_spindle));
                if matches!(motion_mode, 81 | 83 | 84) {
                    let r_pl = *words.get(&'R').unwrap_or(&2.0);
                    let entry = to_global(twp_active, twp_origin, twp_basis, [nx, ny, r_pl]);
                    meta.insert("r_plane_mm".into(), json!(r_pl));
                    meta.insert("entry_xyz".into(), json!(entry));
                    meta.insert("r_plane_pt".into(), json!(entry));
                    meta.insert("depth_mm".into(), json!((r_pl - nz).abs()));
                    if let Some(&q) = words.get(&'Q') { meta.insert("peck_mm".into(), json!(q)); }
                    post_lz = r_pl;
                } else if matches!(motion_mode, 2 | 3) {
                    let before = issues.len();
                    validate_mill_arc(
                        ln,
                        prog_key,
                        setup_idx,
                        cur_local[0],
                        cur_local[1],
                        nx,
                        ny,
                        words.get(&'I').copied(),
                        words.get(&'J').copied(),
                        words.get(&'R').copied(),
                        &mut issues,
                    );
                    if issues.len() > before {
                        modal_errors += issues.len() - before;
                    }
                    let ii = *words.get(&'I').unwrap_or(&0.0);
                    let jj = *words.get(&'J').unwrap_or(&0.0);
                    let gc = to_global(twp_active, twp_origin, twp_basis, [cur_local[0] + ii, cur_local[1] + jj, nz]);
                    meta.insert("arc_center".into(), json!(gc));
                    meta.insert("plane_u".into(), json!(twp_basis.0));
                    meta.insert("plane_v".into(), json!(twp_basis.1));
                    meta.insert("plane_w".into(), json!(twp_basis.2));
                }
                sim_moves.push(Move {
                    kind: kind.to_string(),
                    x: Some(g[0]),
                    y: Some(g[1]),
                    z: Some(g[2]),
                    b: Some(cur_b),
                    c: Some(cur_c),
                    tx: Some(cur_axis[0]),
                    ty: Some(cur_axis[1]),
                    tz: Some(cur_axis[2]),
                    i: words.get(&'I').copied(),
                    j: words.get(&'J').copied(),
                    feed: if motion_mode != 0 { Some(cur_feed) } else { None },
                    tool_name: active_tool.clone(),
                    meta: serde_json::Value::Object(meta),
                    setup_title: prog_key.clone(),
                    step_index: 1,
                    step_title: prog_key.clone(),
                    op_kind: kind.to_string(),
                    source_line: ln,
                    ..Default::default()
                });
                if matches!(kind, "linear" | "arc_cw" | "arc_ccw" | "cycle_drill" | "cycle_peck" | "cycle_tap") {
                    replayed_endpoints.push((ln, kind.to_string(), g));
                }
                cur_local = [nx, ny, post_lz];
            } else {
                // Turning mode block
                let next_dia = *words.get(&'X').unwrap_or(&cur_dia);
                let next_z = *words.get(&'Z').unwrap_or(&cur_z);

                if matches!(motion_mode, 2 | 3) {
                    if let Some(&rv) = words.get(&'R') {
                        let dr = (next_dia - cur_dia) * 0.5;
                        let dz = next_z - cur_z;
                        let chord = dr.hypot(dz);
                        if rv.abs() < 1e-4 || 2.0 * rv.abs() + ARC_RAD_TOL_MM < chord {
                            modal_errors += 1;
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC03".into(),
                                severity: Severity::Error,
                                rule: "gcode_invalid_arc".into(),
                                program_key: prog_key.clone(),
                                gcode_line: ln,
                                message: format!("Impossible mill-turn turning arc R{rv:.3}mm for chord {chord:.3}mm."),
                                hint: None,
                                setup_index: Some(setup_idx),
                                source_line: None,
                            });
                        }
                    }
                }

                if in_transfer_block && motion_mode == 1 && next_dia.abs() <= 0.1 {
                    sim_moves.push(Move {
                        kind: "part_transfer".into(),
                        dia: Some(next_dia),
                        x: Some(next_dia * 0.5),
                        y: Some(0.0),
                        z: Some(next_z),
                        tool_name: active_tool.clone(),
                        op_kind: "part_transfer".into(),
                        meta: json!({ "at_z_mm": next_z, "spindle": "sub", "mt_mode": "turn" }),
                        source_line: ln,
                        setup_title: prog_key.clone(),
                        step_index: 1,
                        step_title: prog_key.clone(),
                        ..Default::default()
                    });
                } else {
                    let kind = match motion_mode {
                        0 => "rapid",
                        1 => "linear",
                        2 => "arc_cw",
                        3 => "arc_ccw",
                        _ => "linear",
                    };
                    let tool_type = active_tool
                        .as_deref()
                        .and_then(|n| prog.tools.get(n))
                        .and_then(|tf| tf.get("type"))
                        .and_then(EvalVal::as_str)
                        .unwrap_or("");
                    let op_k = if motion_mode == 0 {
                        "rapid"
                    } else if tool_type == "id_bore" {
                        "bore_finish"
                    } else if tool_type == "od_groove" {
                        "groove"
                    } else if tool_type == "part_off" {
                        "part_off"
                    } else if (next_z - cur_z).abs() < 0.05 && next_dia < cur_dia - 0.1 && next_dia <= 0.5 {
                        if cur_spindle == "sub" { "back_face" } else { "face" }
                    } else {
                        "turn_finish"
                    };
                    let g = [next_dia * 0.5, 0.0, next_z];
                    sim_moves.push(Move {
                        kind: kind.to_string(),
                        dia: Some(next_dia),
                        x: Some(g[0]),
                        y: Some(0.0),
                        z: Some(next_z),
                        r: words.get(&'R').copied(),
                        feed: if motion_mode != 0 { Some(cur_feed) } else { None },
                        tool_name: active_tool.clone(),
                        op_kind: op_k.into(),
                        meta: json!({ "mt_turn": true, "mt_mode": "turn", "spindle": cur_spindle }),
                        source_line: ln,
                        setup_title: prog_key.clone(),
                        step_index: 1,
                        step_title: prog_key.clone(),
                        ..Default::default()
                    });
                    if !in_transfer_block && matches!(kind, "linear" | "arc_cw" | "arc_ccw") {
                        replayed_endpoints.push((ln, kind.to_string(), g));
                    }
                }
                cur_dia = next_dia;
                cur_z = next_z;
            }
        }

        if !saw_m30 {
            modal_errors += 1;
            issues.push(GcodeVerifyIssue {
                code: "CNC-GC01".into(),
                severity: Severity::Error,
                rule: "gcode_missing_m30".into(),
                program_key: prog_key.clone(),
                gcode_line: raw_lines.len().max(1),
                message: "Mill-turn NC program missing M30 program end.".into(),
                hint: None,
                setup_index: Some(setup_idx),
                source_line: None,
            });
        }

        // Compare replayed cutting endpoints against expected MotionPlan cutting endpoints
        let mut prog_max_dev = 0.0f64;
        if let Some(sp) = setup_plan {
            let mut expected: Vec<(usize, &str, [f64; 3])> = Vec::new();
            let mut exp_mill = false;
            let mut emx: Option<String> = None;
            let mut emy: Option<String> = None;
            let mut emz: Option<String> = None;
            for m in &sp.moves {
                match m.kind.as_str() {
                    "mode_turn" => { exp_mill = false; emx = None; emy = None; emz = None; }
                    "mode_mill" => { exp_mill = true; emx = None; emy = None; emz = None; }
                    "tool_change" | "work_plane_on" | "work_plane_off" | "part_transfer" | "cycle_thread" => {
                        emx = None; emy = None; emz = None;
                    }
                    "rapid" => {
                        if exp_mill {
                            if let Some(v) = m.meta["local_x"].as_f64().or(m.x) { emx = Some(fmt_modal(v)); }
                            if let Some(v) = m.meta["local_y"].as_f64().or(m.y) { emy = Some(fmt_modal(v)); }
                            if let Some(v) = m.meta["local_z"].as_f64().or(m.z) { emz = Some(fmt_modal(v)); }
                        } else {
                            if let Some(v) = m.dia { emx = Some(fmt_modal(v)); }
                            if let Some(v) = m.z { emz = Some(fmt_modal(v)); }
                        }
                    }
                    "linear" => {
                        let changed = if exp_mill {
                            let fx = m.meta["local_x"].as_f64().or(m.x).map(fmt_modal);
                            let fy = m.meta["local_y"].as_f64().or(m.y).map(fmt_modal);
                            let fz = m.meta["local_z"].as_f64().or(m.z).map(fmt_modal);
                            let c = fx.as_ref().is_some_and(|s| emx.as_deref() != Some(s.as_str()))
                                || fy.as_ref().is_some_and(|s| emy.as_deref() != Some(s.as_str()))
                                || fz.as_ref().is_some_and(|s| emz.as_deref() != Some(s.as_str()));
                            if c {
                                if let Some(s) = fx { emx = Some(s); }
                                if let Some(s) = fy { emy = Some(s); }
                                if let Some(s) = fz { emz = Some(s); }
                            }
                            c
                        } else {
                            let fx = m.dia.map(fmt_modal);
                            let fz = m.z.map(fmt_modal);
                            let c = fx.as_ref().is_some_and(|s| emx.as_deref() != Some(s.as_str()))
                                || fz.as_ref().is_some_and(|s| emz.as_deref() != Some(s.as_str()));
                            if c {
                                if let Some(s) = fx { emx = Some(s); }
                                if let Some(s) = fz { emz = Some(s); }
                            }
                            c
                        };
                        if changed {
                            if let (Some(x), Some(y), Some(z)) = (m.x, m.y, m.z) {
                                expected.push((m.source_line, m.kind.as_str(), [x, y, z]));
                            }
                        }
                    }
                    "arc_cw" | "arc_ccw" => {
                        if exp_mill {
                            if let Some(v) = m.meta["local_x"].as_f64().or(m.x) { emx = Some(fmt_modal(v)); }
                            if let Some(v) = m.meta["local_y"].as_f64().or(m.y) { emy = Some(fmt_modal(v)); }
                            if let Some(v) = m.meta["local_z"].as_f64().or(m.z) { emz = Some(fmt_modal(v)); }
                        } else {
                            if let Some(v) = m.dia { emx = Some(fmt_modal(v)); }
                            if let Some(v) = m.z { emz = Some(fmt_modal(v)); }
                        }
                        if let (Some(x), Some(y), Some(z)) = (m.x, m.y, m.z) {
                            expected.push((m.source_line, m.kind.as_str(), [x, y, z]));
                        }
                    }
                    "cycle_drill" | "cycle_peck" | "cycle_tap" => {
                        emx = None; emy = None; emz = None;
                        if exp_mill {
                            if let (Some(x), Some(y), Some(z)) = (m.x, m.y, m.z) {
                                expected.push((m.source_line, m.kind.as_str(), [x, y, z]));
                            }
                        }
                    }
                    _ => {}
                }
            }

            let n_cmp = expected.len().min(replayed_endpoints.len());
            let mut reported = 0usize;
            for k in 0..n_cmp {
                let (src_ln, ek, ep) = expected[k];
                let (gc_ln, ref ak, ap) = replayed_endpoints[k];
                if ek != ak {
                    eq_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: prog_key.clone(),
                        gcode_line: gc_ln,
                        message: format!("Mill-turn motion mismatch at cut #{}: G-code '{ak}', expected '{ek}'.", k + 1),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(src_ln),
                    });
                    break;
                }
                let d = ((ep[0] - ap[0]).powi(2) + (ep[1] - ap[1]).powi(2) + (ep[2] - ap[2]).powi(2)).sqrt();
                prog_max_dev = prog_max_dev.max(d);
                if d > POS_TOL_MM && reported < 5 {
                    reported += 1;
                    eq_errors += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: prog_key.clone(),
                        gcode_line: gc_ln,
                        message: format!(
                            "Mill-turn endpoint mismatch ({d:.3}mm): G-code ({:.3}, {:.3}, {:.3}) vs ClearNC ({:.3}, {:.3}, {:.3}).",
                            ap[0], ap[1], ap[2], ep[0], ep[1], ep[2]
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(src_ln),
                    });
                }
            }
            if expected.len() != replayed_endpoints.len() && reported == 0 {
                eq_errors += 1;
                let last_ln = replayed_endpoints.last().map(|x| x.0).unwrap_or(1);
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC04".into(),
                    severity: Severity::Error,
                    rule: "gcode_motion_mismatch".into(),
                    program_key: prog_key.clone(),
                    gcode_line: last_ln,
                    message: format!(
                        "Mill-turn cut move count mismatch: G-code replayed {}, expected {}.",
                        replayed_endpoints.len(),
                        expected.len()
                    ),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
        }

        let replayed_count = sim_moves.len();
        total_replayed_moves += replayed_count;
        global_max_dev = global_max_dev.max(prog_max_dev);

        replayed_setups.push(SetupMotion {
            index: setup_idx,
            title: setup_plan.map(|s| s.title.clone()).unwrap_or_else(|| prog_key.clone()),
            orientation: setup_plan.map(|s| s.orientation.clone()).unwrap_or_else(|| "Z".into()),
            work_offset: setup_plan.map(|s| s.work_offset.clone()).unwrap_or_else(|| "G54".into()),
            moves: sim_moves,
        });

        programs.push(GcodeProgramSummary {
            program_key: prog_key.clone(),
            kind: "mill_turn".into(),
            ok: modal_errors == 0 && eq_errors == 0,
            total_lines: raw_lines.len(),
            replayed_moves: replayed_count,
            modal_errors,
            equivalence_errors: eq_errors,
            sim_collisions: 0,
            part_gouges: 0,
            max_deviation_mm: (prog_max_dev * 10000.0).round() / 10000.0,
        });
    }

    let replay_plan = MotionPlan {
        program_name: plan.program_name.clone(),
        flavor: prog.flavor.clone(),
        material: prog.material.clone(),
        tools_used: plan.tools_used.clone(),
        setups: replayed_setups,
    };
    let gc_sim = simulate_program_with_resolution(prog, &replay_plan, resolution);
    let mut sim_collisions_total = 0usize;
    for col in &gc_sim.collisions {
        sim_collisions_total += 1;
        let pk = format!("setup_{}", col.setup_index);
        if let Some(ps) = programs.iter_mut().find(|p| p.program_key == pk) {
            ps.sim_collisions += 1;
            ps.ok = false;
        }
        issues.push(GcodeVerifyIssue {
            code: "CNC-GC05".into(),
            severity: Severity::Error,
            rule: "gcode_replay_crash".into(),
            program_key: pk,
            gcode_line: col.source_line.max(1),
            message: format!("G-code 3D mill-turn replay collision [{}]: {}", col.code, col.message),
            hint: Some("Inspect highlighted G-code line and chuck/holder clearance.".into()),
            setup_index: Some(col.setup_index),
            source_line: None,
        });
    }

    let error_count = issues.iter().filter(|i| i.severity == Severity::Error).count();
    let warning_count = issues.iter().filter(|i| i.severity == Severity::Warning).count();

    GcodeVerificationReport {
        ok: error_count == 0,
        controller: controller.to_string(),
        flavor: prog.flavor.clone(),
        programs_checked: programs.len(),
        total_replayed_moves,
        max_deviation_mm: (global_max_dev * 10000.0).round() / 10000.0,
        error_count,
        warning_count,
        sim_collisions_total,
        part_gouges_total: 0,
        programs,
        issues,
        gouges: Vec::new(),
        gcode_simulation: Some(gc_sim),
    }
}

fn finalize_report(
    controller: &str,
    flavor: &str,
    total_replayed_moves: usize,
    max_deviation_mm: f64,
    programs: Vec<GcodeProgramSummary>,
    issues: Vec<GcodeVerifyIssue>,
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
        programs,
        issues,
        gouges: Vec::new(),
        gcode_simulation,
    }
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
        no_g43.insert("setup_1".into(), nc_map["setup_1"].replacen("G43 H01\n", "", 1));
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
}
