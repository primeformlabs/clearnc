//! Shared G-code line lexer & word parser across all flavors and controller dialects.
//!
//! Supports ISO RS274D (Fanuc, Mitsubishi M80 comma words, Mazak EIA, Syntec, Haas NGC)
//! as well as Siemens SINUMERIK native syntax (`%_N_..._MPF`, `;` comments, `SUPA`,
//! `DIAMON`/`DIAMOF`, `MCALL`, `TRAFOOF`, `CR=`, `LIMS=`, and `CYCLExxx(...)` / `TRAORI(...)`).

use std::collections::HashMap;

use crate::diagnostics::Severity;
use crate::machines::ControllerDialect;

use super::GcodeVerifyIssue;

/// High-level lexical syntax family used by the independent G-code verifier.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DialectSyntax {
    #[default]
    Iso,
    SiemensSinumerik,
    BrotherSpeedio,
    OkumaOsp,
}

impl DialectSyntax {
    pub fn from_dialect(dialect: ControllerDialect) -> Self {
        match dialect {
            ControllerDialect::Siemens840d => Self::SiemensSinumerik,
            ControllerDialect::BrotherSpeedio => Self::BrotherSpeedio,
            ControllerDialect::OkumaOsp => Self::OkumaOsp,
            _ => Self::Iso,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct ParsedLine {
    pub is_percent: bool,
    pub is_siemens_header: bool,
    pub is_okuma_header: bool,
    pub is_macro_b: bool,
    pub has_paren_comment: bool,
    pub program_number: Option<u32>,
    pub comments: Vec<String>,
    pub g_codes: Vec<i32>,
    pub g_sub_codes: Vec<(i32, i32)>,
    pub m_codes: Vec<i32>,
    pub comma_words: Vec<(char, f64)>,
    pub siemens_keywords: Vec<String>,
    pub cycle_call: Option<(String, Vec<String>)>,
    pub okuma_call: Option<(String, Vec<(String, f64)>)>,
    pub x: Option<f64>,
    pub y: Option<f64>,
    pub z: Option<f64>,
    pub u: Option<f64>,
    pub w: Option<f64>,
    pub i: Option<f64>,
    pub j: Option<f64>,
    pub k: Option<f64>,
    pub l: Option<i64>,
    pub r: Option<f64>,
    pub e: Option<f64>,
    pub cr: Option<f64>,
    pub lims: Option<f64>,
    pub f: Option<f64>,
    pub s: Option<f64>,
    pub t: Option<i64>,
    pub h: Option<i64>,
    pub d: Option<f64>,
    pub p: Option<f64>,
    pub q: Option<f64>,
    pub a: Option<f64>,
    pub b: Option<f64>,
    pub c: Option<f64>,
    pub has_macro_ref: bool,
}

impl ParsedLine {
    pub fn has_g(&self, code: i32) -> bool {
        self.g_codes.contains(&code)
    }
    pub fn has_g_sub(&self, major: i32, minor: i32) -> bool {
        self.g_sub_codes.contains(&(major, minor))
    }
    pub fn has_m(&self, code: i32) -> bool {
        self.m_codes.contains(&code)
    }
    pub fn has_comma_word(&self, letter: char) -> Option<f64> {
        let up = letter.to_ascii_uppercase();
        self.comma_words
            .iter()
            .find(|(c, _)| *c == up)
            .map(|(_, v)| *v)
    }
    pub fn has_axis_word(&self) -> bool {
        self.x.is_some()
            || self.y.is_some()
            || self.z.is_some()
            || self.u.is_some()
            || self.w.is_some()
    }
    pub fn has_siemens_keyword(&self, kw: &str) -> bool {
        self.siemens_keywords
            .iter()
            .any(|k| k.eq_ignore_ascii_case(kw))
    }
}

/// If `code` currently ends with a Siemens cycle/transform identifier (`CYCLE81`..`CYCLE952`, `TRAORI`),
/// pop that identifier from `code` and return its uppercase name.
fn pop_trailing_siemens_call(code: &mut String) -> Option<String> {
    let trimmed_end = code.trim_end();
    if trimmed_end.is_empty() {
        return None;
    }
    let bytes = trimmed_end.as_bytes();
    let mut start = bytes.len();
    while start > 0 && (bytes[start - 1].is_ascii_alphanumeric() || bytes[start - 1] == b'_') {
        start -= 1;
    }
    if start == bytes.len() {
        return None;
    }
    let ident = &trimmed_end[start..];
    let upper = ident.to_ascii_uppercase();
    let is_cycle = upper.starts_with("CYCLE")
        && upper.len() > 5
        && upper[5..].bytes().all(|b| b.is_ascii_digit());
    if is_cycle || upper == "TRAORI" {
        code.truncate(start);
        Some(upper)
    } else {
        None
    }
}

/// Decode a lathe tool word into `(station, offset)`:
/// - 6-digit Okuma `Tttxxoo` (`T<TNRC><Station><Offset>`, `>= 10000`) -> `((t / 100) % 100, t % 100)`
/// - 4-digit Fanuc/Haas/Syntec `Txxoo` (`>= 100`) -> `(t / 100, t % 100)`
/// - 1-2 digit Siemens `T<st>` (`< 100`) -> `(t, t)`
pub fn decode_lathe_tool_word(t_raw: i64) -> (usize, usize) {
    let t = t_raw.max(0) as usize;
    if t >= 10_000 {
        ((t / 100) % 100, t % 100)
    } else if t >= 100 {
        (t / 100, t % 100)
    } else {
        (t, t)
    }
}

/// Decode an Okuma OSP-L tool word into `(tnrc_offset_opt, station, tool_offset)`:
/// - 6-digit `Tttxxoo` (`>= 10000`) -> `(Some(t / 10000), (t / 100) % 100, t % 100)`
/// - 4-digit `Txxoo` (`>= 100`) -> `(None, t / 100, t % 100)`
/// - 1-2 digit `T<st>` -> `(None, t, t)`
pub fn decode_okuma_tool_word(t_raw: i64) -> (Option<usize>, usize, usize) {
    let t = t_raw.max(0) as usize;
    if t >= 10_000 {
        (Some(t / 10_000), (t / 100) % 100, t % 100)
    } else {
        let (st, off) = decode_lathe_tool_word(t_raw);
        (None, st, off)
    }
}

/// Parse Okuma 3D Coordinate Conversion macro `CALL OO88 PX=.. PY=.. PZ=.. PH=.. PA=.. PB=.. PC=..`.
/// Returns `Some(([px, py, pz], pa, pb, pc, ph))` when parameters are present, or `None` for bare `CALL OO88` / non-OO88 lines.
pub fn parse_okuma_oo88_args(line: &str) -> Option<([f64; 3], f64, f64, f64, Option<i32>)> {
    let stripped = line.split(';').next().unwrap_or(line);
    let mut cleaned = String::with_capacity(stripped.len());
    let mut in_paren = false;
    for ch in stripped.chars() {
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
    let tokens: Vec<&str> = cleaned.split_whitespace().collect();
    if tokens.len() < 2 || !tokens[0].eq_ignore_ascii_case("CALL") || !tokens[1].eq_ignore_ascii_case("OO88") {
        return None;
    }
    if tokens.len() == 2 {
        return None;
    }
    let (mut px, mut py, mut pz) = (0.0, 0.0, 0.0);
    let (mut pa, mut pb, mut pc) = (0.0, 0.0, 0.0);
    let mut ph: Option<i32> = None;
    let mut saw_any = false;
    for tok in &tokens[2..] {
        if let Some((k, v)) = tok.split_once('=') {
            if let Ok(val) = v.parse::<f64>() {
                match k.to_ascii_uppercase().as_str() {
                    "PX" => { px = val; saw_any = true; }
                    "PY" => { py = val; saw_any = true; }
                    "PZ" => { pz = val; saw_any = true; }
                    "PA" => { pa = val; saw_any = true; }
                    "PB" => { pb = val; saw_any = true; }
                    "PC" => { pc = val; saw_any = true; }
                    "PH" => { ph = Some(val.round() as i32); saw_any = true; }
                    _ => {}
                }
            }
        }
    }
    if saw_any {
        Some(([px, py, pz], pa, pb, pc, ph))
    } else {
        None
    }
}

pub fn parse_gcode_line(
    line_no: usize,
    raw: &str,
    program_key: &str,
    setup_index: Option<usize>,
    issues: &mut Vec<GcodeVerifyIssue>,
) -> ParsedLine {
    parse_gcode_line_with_syntax(
        line_no,
        raw,
        program_key,
        setup_index,
        DialectSyntax::Iso,
        issues,
    )
}

pub fn parse_gcode_line_with_syntax(
    line_no: usize,
    raw: &str,
    program_key: &str,
    setup_index: Option<usize>,
    syntax: DialectSyntax,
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
    if trimmed.len() >= 4 && trimmed[..4].eq_ignore_ascii_case("%_N_") {
        pl.is_siemens_header = true;
        return pl;
    }
    if trimmed.starts_with('$')
        && (trimmed.to_ascii_uppercase().ends_with(".MIN%") || syntax == DialectSyntax::OkumaOsp)
    {
        pl.is_okuma_header = true;
        return pl;
    }
    // Siemens SINUMERIK NC control / system-variable statements (`$TC_DP12[...]=...`, `IF ABS(_OVR[16])... SETAL(...)`)
    // use parentheses for math/function calls rather than illegal parenthetical comments.
    if syntax == DialectSyntax::SiemensSinumerik {
        let up = trimmed.to_ascii_uppercase();
        if trimmed.starts_with('$') || up.starts_with("IF ") || up.starts_with("IF(") {
            pl.is_macro_b = true;
            return pl;
        }
    }

    // Separate comments (...) and ;... from active NC code, while preserving Siemens CYCLExxx(...) / TRAORI(...) calls.
    let mut code = String::with_capacity(trimmed.len());
    let mut chars = trimmed.chars().peekable();
    while let Some(ch) = chars.next() {
        if ch == '(' {
            if let Some(call_name) = pop_trailing_siemens_call(&mut code) {
                let mut inner = String::new();
                let mut depth = 1i32;
                let mut closed = false;
                for c2 in chars.by_ref() {
                    if c2 == '(' {
                        depth += 1;
                        inner.push(c2);
                    } else if c2 == ')' {
                        depth -= 1;
                        if depth == 0 {
                            closed = true;
                            break;
                        }
                        inner.push(c2);
                    } else {
                        inner.push(c2);
                    }
                }
                if !closed {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC01".into(),
                        severity: Severity::Error,
                        rule: "gcode_syntax_error".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Unclosed parenthesis in Siemens cycle call '{call_name}('."),
                        hint: Some("Close every cycle argument list with a matching ')'.".into()),
                        setup_index,
                        source_line: None,
                    });
                }
                let inner_trim = inner.trim();
                let args = if inner_trim.is_empty() {
                    Vec::new()
                } else {
                    inner_trim.split(',').map(|s| s.trim().to_string()).collect()
                };
                pl.cycle_call = Some((call_name, args));
                code.push(' ');
            } else {
                pl.has_paren_comment = true;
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
            }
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

    // Macro B variable assignment (`#101=...`, `#3006=1`), conditional (`IF [...] ...`),
    // or loop/jump (`WHILE [...] DO k`, `END k`, `GOTO n`), optionally preceded by `N<seq>`.
    let macro_head = {
        let mut s = code_trim;
        let b = s.as_bytes();
        if !b.is_empty() && (b[0] == b'N' || b[0] == b'n') {
            let mut k = 1usize;
            while k < b.len() && b[k].is_ascii_digit() {
                k += 1;
            }
            if k > 1 && (k == b.len() || b[k].is_ascii_whitespace()) {
                s = s[k..].trim_start();
            }
        }
        s
    };
    let macro_up = macro_head.to_ascii_uppercase();
    if macro_head.starts_with('#')
        || macro_up.starts_with("IF ")
        || macro_up.starts_with("IF[")
        || macro_up.starts_with("WHILE ")
        || macro_up.starts_with("WHILE[")
        || macro_up.starts_with("GOTO ")
        || (macro_up.starts_with("GOTO") && macro_up[4..].bytes().all(|b| b.is_ascii_digit()) && macro_up.len() > 4)
        || macro_up.starts_with("END ")
        || (macro_up.starts_with("END") && macro_up[3..].bytes().all(|b| b.is_ascii_digit()) && macro_up.len() > 3)
    {
        pl.is_macro_b = true;
        return pl;
    }

    // Okuma OSP subprogram / 3D coordinate conversion call (`CALL OO88 PX=.. PY=.. ...`)
    if code_trim.len() >= 5 && code_trim[..5].eq_ignore_ascii_case("CALL ") {
        let mut toks = code_trim.split_whitespace();
        let _call = toks.next();
        if let Some(target) = toks.next() {
            let mut params = Vec::new();
            for tok in toks {
                if let Some((k, v)) = tok.split_once('=') {
                    if let Ok(val) = v.parse::<f64>() {
                        params.push((k.to_ascii_uppercase(), val));
                    } else {
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC01".into(),
                            severity: Severity::Error,
                            rule: "gcode_syntax_error".into(),
                            program_key: program_key.into(),
                            gcode_line: line_no,
                            message: format!("Invalid numeric value '{v}' in Okuma CALL parameter '{tok}'."),
                            hint: None,
                            setup_index,
                            source_line: None,
                        });
                    }
                }
            }
            pl.okuma_call = Some((target.to_ascii_uppercase(), params));
            return pl;
        }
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

        // Check multi-letter Siemens keywords (`SUPA`, `DIAMON`, `DIAMOF`, `MCALL`, `TRAFOOF`)
        // and key=value words (`CR=<rad>`, `LIMS=<rpm>`).
        if !is_comma_word {
            let mut alpha_end = idx;
            while alpha_end < bytes.len() && bytes[alpha_end].is_ascii_alphabetic() {
                alpha_end += 1;
            }
            let alpha_len = alpha_end - idx;
            if alpha_len >= 2 {
                let ident = code[idx..alpha_end].to_ascii_uppercase();
                if alpha_end < bytes.len() && bytes[alpha_end] == b'=' && (ident == "CR" || ident == "LIMS") {
                    idx = alpha_end + 1;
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
                            message: format!("Siemens parameter '{ident}=' is missing a numeric value."),
                            hint: None,
                            setup_index,
                            source_line: None,
                        });
                        continue;
                    }
                    let num_str = &code[num_start..idx];
                    match num_str.parse::<f64>() {
                        Ok(val) => {
                            if ident == "CR" {
                                pl.cr = Some(val);
                            } else {
                                pl.lims = Some(val);
                            }
                        }
                        Err(_) => {
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC01".into(),
                                severity: Severity::Error,
                                rule: "gcode_syntax_error".into(),
                                program_key: program_key.into(),
                                gcode_line: line_no,
                                message: format!("Invalid numeric value '{num_str}' on '{ident}='."),
                                hint: None,
                                setup_index,
                                source_line: None,
                            });
                        }
                    }
                    continue;
                }
                if (alpha_end == bytes.len() || bytes[alpha_end].is_ascii_whitespace())
                    && matches!(
                        ident.as_str(),
                        "SUPA" | "DIAMON" | "DIAMOF" | "MCALL" | "TRAFOOF" | "TRANS" | "ATRANS"
                    )
                {
                    pl.siemens_keywords.push(ident);
                    idx = alpha_end;
                    continue;
                }
            }
        }

        let letter = (bytes[idx] as char).to_ascii_uppercase();
        idx += 1;

        // Allow Okuma OSP alphanumeric main/subprogram labels (e.g. `OMAIN`, `OPART`) when not purely numeric.
        if syntax == DialectSyntax::OkumaOsp
            && !is_comma_word
            && letter == 'O'
            && idx < bytes.len()
            && bytes[idx].is_ascii_alphabetic()
        {
            while idx < bytes.len() && bytes[idx].is_ascii_alphanumeric() {
                idx += 1;
            }
            continue;
        }

        // Allow Siemens quoted named tool call (`T="ENDMILL_10"`) in SiemensSinumerik syntax.
        if syntax == DialectSyntax::SiemensSinumerik
            && !is_comma_word
            && letter == 'T'
            && idx < bytes.len()
            && bytes[idx] == b'='
        {
            idx += 1;
            if idx < bytes.len() && bytes[idx] == b'"' {
                idx += 1;
                while idx < bytes.len() && bytes[idx] != b'"' {
                    idx += 1;
                }
                if idx < bytes.len() && bytes[idx] == b'"' {
                    idx += 1;
                }
                continue;
            }
        }

        // Allow Macro B variable/expression reference on an address word (`X#101`, `X-#101`, `X[#101+5.]`, `X-[#101]`)
        let has_signed_macro = idx + 1 < bytes.len()
            && (bytes[idx] == b'-' || bytes[idx] == b'+')
            && (bytes[idx + 1] == b'#' || bytes[idx + 1] == b'[');
        if idx < bytes.len() && (bytes[idx] == b'#' || bytes[idx] == b'[' || has_signed_macro) {
            if has_signed_macro {
                idx += 1;
            }
            if bytes[idx] == b'#' {
                idx += 1;
                if idx < bytes.len() && bytes[idx] == b'[' {
                    let mut depth = 0i32;
                    while idx < bytes.len() {
                        if bytes[idx] == b'[' {
                            depth += 1;
                        } else if bytes[idx] == b']' {
                            depth -= 1;
                            if depth == 0 {
                                idx += 1;
                                break;
                            }
                        }
                        idx += 1;
                    }
                    pl.has_macro_ref = true;
                } else {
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
                }
            } else if bytes[idx] == b'[' {
                let mut depth = 0i32;
                let mut closed = false;
                while idx < bytes.len() {
                    if bytes[idx] == b'[' {
                        depth += 1;
                    } else if bytes[idx] == b']' {
                        depth -= 1;
                        if depth == 0 {
                            idx += 1;
                            closed = true;
                            break;
                        }
                    }
                    idx += 1;
                }
                if !closed {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC01".into(),
                        severity: Severity::Error,
                        rule: "gcode_syntax_error".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Unclosed Macro B bracket expression '[' on '{letter}'."),
                        hint: None,
                        setup_index,
                        source_line: None,
                    });
                } else {
                    pl.has_macro_ref = true;
                }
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
            'E' => pl.e = Some(val),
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

pub fn parse_word_map_5x(line: &str) -> (Vec<String>, HashMap<char, f64>) {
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
    if trimmed.starts_with('$') {
        return (Vec::new(), HashMap::new());
    }
    let mut codes: Vec<String> = Vec::new();
    let mut words: HashMap<char, f64> = HashMap::new();
    if trimmed.len() >= 5 && trimmed[..5].eq_ignore_ascii_case("CALL ") {
        let mut toks = trimmed.split_whitespace();
        if let Some(c) = toks.next() {
            codes.push(c.to_ascii_uppercase());
        }
        if let Some(target) = toks.next() {
            codes.push(target.to_ascii_uppercase());
        }
        return (codes, words);
    }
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
        // Check multi-letter Siemens keywords (`CYCLExxx`, `TRAORI`, `TRAFOOF`, `SUPA`, `MCALL`, `DIAMON`, `DIAMOF`)
        // and key=value words (`CR=`, `LIMS=`).
        let start = i;
        while i < bytes.len() && (bytes[i].is_ascii_alphanumeric() || bytes[i] == b'.') {
            i += 1;
        }
        let tok = &trimmed[start..i];
        let upper = tok.to_ascii_uppercase();
        if i < bytes.len() && bytes[i] == b'=' && (upper == "CR" || upper == "LIMS") {
            let mut j = i + 1;
            let num_start = j;
            if j < bytes.len() && (bytes[j] == b'-' || bytes[j] == b'+') {
                j += 1;
            }
            while j < bytes.len() && (bytes[j].is_ascii_digit() || bytes[j] == b'.') {
                j += 1;
            }
            if j > num_start {
                if let Ok(v) = trimmed[num_start..j].parse::<f64>() {
                    if upper == "CR" {
                        words.insert('R', v);
                    }
                    codes.push(format!("{upper}={}", &trimmed[num_start..j]));
                }
            }
            i = j;
            continue;
        }
        if upper.starts_with("CYCLE")
            || upper.starts_with("TRAORI")
            || matches!(
                upper.as_str(),
                "TRAFOOF" | "SUPA" | "MCALL" | "DIAMON" | "DIAMOF" | "TRANS" | "ATRANS"
            )
        {
            codes.push(upper);
            if i < bytes.len() && bytes[i] == b'(' {
                let mut depth = 0i32;
                while i < bytes.len() {
                    if bytes[i] == b'(' {
                        depth += 1;
                    } else if bytes[i] == b')' {
                        depth -= 1;
                        if depth <= 0 {
                            i += 1;
                            break;
                        }
                    }
                    i += 1;
                }
            }
            continue;
        }
        // Single-letter G/M/axis word: e.g. G68.2, G43.4, G234, G254, G255, X10.5, A-35., E0.01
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

pub type PlaneBasis = ([f64; 3], [f64; 3], [f64; 3]);

/// The trimmed arguments of a Siemens call `NAME(a, b, ...)` on `line`, empty ones kept as `""`;
/// `None` when the line has no such call or it has no arguments.
pub fn siemens_call_args(line: &str, name: &str) -> Option<Vec<String>> {
    let upper = line.to_ascii_uppercase();
    let open = format!("{name}(");
    let idx = upper.find(&open)?;
    let rest = &line[idx + open.len()..];
    let inner = rest[..rest.find(')')?].trim();
    if inner.is_empty() {
        return None;
    }
    Some(inner.split(',').map(|s| s.trim().to_string()).collect())
}

/// Parse `CYCLE800(_FR,_TC,_ST,_MODE,_X0,_Y0,_Z0,_A,_B,_C,...)`.
/// `None` for the cancel form `CYCLE800()`; `Some(Err(mode))` for a `_MODE` other than axis by axis;
/// otherwise the plane origin and its basis.
///
/// Axis-by-axis `_MODE` names the rotation axes in two-bit pairs from the low bits
/// (1 = X, 2 = Y, 3 = Z): 27 is Z, Y, X and 57 is X, Y, Z. `_A`, `_B`, `_C` rotate about them in turn,
/// each about the frame the previous one left.
pub fn parse_cycle800_args(line: &str) -> Option<Result<([f64; 3], PlaneBasis), i64>> {
    let parts = siemens_call_args(line, "CYCLE800")?;
    if parts.len() < 10 {
        return None;
    }
    let mode = parts[3].parse::<f64>().ok()? as i64;
    let ox = parts[4].parse::<f64>().ok()?;
    let oy = parts[5].parse::<f64>().ok()?;
    let oz = parts[6].parse::<f64>().ok()?;
    let angles = [
        parts[7].parse::<f64>().ok()?,
        parts[8].parse::<f64>().ok()?,
        parts[9].parse::<f64>().ok()?,
    ];
    if mode >> 6 != 0 {
        return Some(Err(mode));
    }
    let mut r = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for (k, deg) in angles.iter().enumerate() {
        let (s, c) = deg.to_radians().sin_cos();
        let step = match (mode >> (2 * k)) & 3 {
            1 => [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]],
            2 => [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]],
            3 => [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]],
            _ => return Some(Err(mode)),
        };
        let mut next = [[0.0; 3]; 3];
        for (i, row) in next.iter_mut().enumerate() {
            for (j, cell) in row.iter_mut().enumerate() {
                *cell = (0..3).map(|m| r[i][m] * step[m][j]).sum();
            }
        }
        r = next;
    }
    let col = |j: usize| [r[0][j], r[1][j], r[2][j]];
    Some(Ok(([ox, oy, oz], (col(0), col(1), col(2)))))
}

pub fn has_g_code(codes: &[String], target: &str) -> bool {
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lexer_parses_siemens_cycles_keywords_cr_lims_and_comments() {
        let mut issues = Vec::new();
        let h = parse_gcode_line_with_syntax(
            1,
            "%_N_SENSOR_BRACKET_S1_MPF",
            "setup_1",
            Some(1),
            DialectSyntax::SiemensSinumerik,
            &mut issues,
        );
        assert!(h.is_siemens_header);
        assert!(issues.is_empty());

        let c84 = parse_gcode_line_with_syntax(
            2,
            "MCALL CYCLE84(50., 0., 2., -20., , 0., 3, , 1.25, 0., 600., 1200.) ; TAP M8",
            "setup_1",
            Some(1),
            DialectSyntax::SiemensSinumerik,
            &mut issues,
        );
        assert!(c84.has_siemens_keyword("MCALL"));
        assert!(!c84.has_paren_comment);
        assert_eq!(c84.comments, vec!["TAP M8"]);
        let (cname, cargs) = c84.cycle_call.expect("cycle84 call");
        assert_eq!(cname, "CYCLE84");
        assert_eq!(cargs.len(), 12);
        assert_eq!(cargs[8], "1.25");
        assert!(issues.is_empty());

        let c832_off = parse_gcode_line_with_syntax(
            3,
            "CYCLE832() ; CANCEL HSC",
            "setup_1",
            Some(1),
            DialectSyntax::SiemensSinumerik,
            &mut issues,
        );
        assert_eq!(c832_off.cycle_call, Some(("CYCLE832".into(), vec![])));
        assert!(!c832_off.has_paren_comment);

        let arc = parse_gcode_line_with_syntax(
            4,
            "G02 X30. Z-15. CR=2.5 F0.12",
            "main",
            Some(1),
            DialectSyntax::SiemensSinumerik,
            &mut issues,
        );
        assert!(arc.has_g(2));
        assert_eq!(arc.x, Some(30.0));
        assert_eq!(arc.z, Some(-15.0));
        assert_eq!(arc.cr, Some(2.5));

        let css = parse_gcode_line_with_syntax(
            5,
            "G96 S200 M3 LIMS=3000",
            "main",
            Some(1),
            DialectSyntax::SiemensSinumerik,
            &mut issues,
        );
        assert!(css.has_g(96));
        assert_eq!(css.lims, Some(3000.0));

        let supa = parse_gcode_line_with_syntax(
            6,
            "SUPA G00 Z0. D0",
            "setup_1",
            Some(1),
            DialectSyntax::SiemensSinumerik,
            &mut issues,
        );
        assert!(supa.has_siemens_keyword("SUPA"));
        assert!(supa.has_g(0));
        assert_eq!(supa.d, Some(0.0));

        let paren = parse_gcode_line_with_syntax(
            7,
            "G00 X0. (ILLEGAL SIEMENS PAREN)",
            "setup_1",
            Some(1),
            DialectSyntax::SiemensSinumerik,
            &mut issues,
        );
        assert!(paren.has_paren_comment);
        assert!(issues.is_empty());
    }

    #[test]
    fn lexer_parses_haas_5axis_and_e_word_and_lathe_tool_decoder() {
        let mut issues = Vec::new();
        let pl = parse_gcode_line(1, "G187 P2 E0.015", "setup_1", Some(1), &mut issues);
        assert!(pl.has_g(187));
        assert_eq!(pl.p, Some(2.0));
        assert_eq!(pl.e, Some(0.015));
        assert!(issues.is_empty());

        let (codes, words) = parse_word_map_5x("G234 H01 X10. Y20. Z30. B45. C90. (TCPC)");
        assert!(has_g_code(&codes, "G234"));
        assert_eq!(words.get(&'H'), Some(&1.0));
        assert_eq!(words.get(&'B'), Some(&45.0));

        let (codes2, _) = parse_word_map_5x("G254 ; DWO ON");
        assert!(has_g_code(&codes2, "G254"));
        let (codes3, _) = parse_word_map_5x("G255 (DWO OFF)");
        assert!(has_g_code(&codes3, "G255"));

        assert_eq!(decode_lathe_tool_word(101), (1, 1));
        assert_eq!(decode_lathe_tool_word(1200), (12, 0));
        assert_eq!(decode_lathe_tool_word(3), (3, 3));
        assert_eq!(decode_lathe_tool_word(10503), (5, 3));
    }

    #[test]
    fn lexer_parses_okuma_osp_mill_5axis_lathe_and_millturn_constructs() {
        assert_eq!(
            DialectSyntax::from_dialect(ControllerDialect::OkumaOsp),
            DialectSyntax::OkumaOsp
        );
        let mut issues = Vec::new();

        let hdr = parse_gcode_line_with_syntax(
            1,
            "$SENSOR_BRACKET.MIN%",
            "setup_1",
            Some(1),
            DialectSyntax::OkumaOsp,
            &mut issues,
        );
        assert!(hdr.is_okuma_header);

        let wcs = parse_gcode_line_with_syntax(
            2,
            "G15 H1 (WCS 1)",
            "setup_1",
            Some(1),
            DialectSyntax::OkumaOsp,
            &mut issues,
        );
        assert!(wcs.has_g(15));
        assert_eq!(wcs.h, Some(1));

        let tlo = parse_gcode_line_with_syntax(
            3,
            "G56 H01 Z50.",
            "setup_1",
            Some(1),
            DialectSyntax::OkumaOsp,
            &mut issues,
        );
        assert!(tlo.has_g(56));
        assert_eq!(tlo.h, Some(1));
        assert_eq!(tlo.z, Some(50.0));

        let nurbs = parse_gcode_line_with_syntax(
            4,
            "G131 F5000. E0.01 J1",
            "setup_1",
            Some(1),
            DialectSyntax::OkumaOsp,
            &mut issues,
        );
        assert!(nurbs.has_g(131));
        assert_eq!(nurbs.f, Some(5000.0));
        assert_eq!(nurbs.e, Some(0.01));
        assert_eq!(nurbs.j, Some(1.0));

        let tap_ret = parse_gcode_line_with_syntax(
            5,
            "G71 Z50.",
            "setup_1",
            Some(1),
            DialectSyntax::OkumaOsp,
            &mut issues,
        );
        assert!(tap_ret.has_g(71));
        assert_eq!(tap_ret.z, Some(50.0));

        let tap = parse_gcode_line_with_syntax(
            6,
            "G284 X25. Y25. Z-20. R3. F1000. M53",
            "setup_1",
            Some(1),
            DialectSyntax::OkumaOsp,
            &mut issues,
        );
        assert!(tap.has_g(284));
        assert!(tap.has_m(53));
        assert_eq!(tap.f, Some(1000.0));

        let tcp = parse_gcode_line_with_syntax(
            7,
            "G169 X10. Y20. Z30. A-30. C90. H1",
            "setup_1",
            Some(1),
            DialectSyntax::OkumaOsp,
            &mut issues,
        );
        assert!(tcp.has_g(169));
        assert_eq!(tcp.h, Some(1));
        assert_eq!(tcp.a, Some(-30.0));

        let (codes_tcp, words_tcp) = parse_word_map_5x("G169 X10. Y20. Z30. A-30. C90. H1");
        assert!(has_g_code(&codes_tcp, "G169"));
        assert_eq!(words_tcp.get(&'H'), Some(&1.0));

        let oo88 = parse_gcode_line_with_syntax(
            8,
            "CALL OO88 PX=10. PY=-5. PZ=2. PH=1 PA=0. PB=45. PC=90.",
            "setup_1",
            Some(1),
            DialectSyntax::OkumaOsp,
            &mut issues,
        );
        let (target, params) = oo88.okuma_call.expect("CALL OO88 parsed");
        assert_eq!(target, "OO88");
        assert_eq!(params.len(), 7);
        let parsed_oo88 =
            parse_okuma_oo88_args("CALL OO88 PX=10. PY=-5. PZ=2. PH=1 PA=0. PB=45. PC=90.")
                .expect("oo88 args");
        assert_eq!(parsed_oo88, ([10.0, -5.0, 2.0], 0.0, 45.0, 90.0, Some(1)));
        assert_eq!(parse_okuma_oo88_args("CALL OO88"), None);
        let (codes_call, _) = parse_word_map_5x("CALL OO88 PX=0. PY=0. PZ=0. PH=1 PA=0. PB=45. PC=0.");
        assert_eq!(codes_call, vec!["CALL", "OO88"]);

        let lathe_t = parse_gcode_line_with_syntax(
            9,
            "G140 T010101 M02",
            "main",
            Some(1),
            DialectSyntax::OkumaOsp,
            &mut issues,
        );
        assert!(lathe_t.has_g(140));
        assert!(lathe_t.has_m(2));
        assert_eq!(lathe_t.t, Some(10101));
        assert_eq!(decode_lathe_tool_word(10101), (1, 1));
        assert_eq!(decode_okuma_tool_word(10101), (Some(1), 1, 1));
        assert_eq!(decode_okuma_tool_word(20503), (Some(2), 5, 3));
        assert_eq!(decode_okuma_tool_word(101), (None, 1, 1));

        assert!(issues.is_empty(), "Unexpected Okuma lexer issues: {issues:?}");
    }

    #[test]
    fn lexer_parses_brother_speedio_g77_m298_and_g100() {
        assert_eq!(
            DialectSyntax::from_dialect(ControllerDialect::BrotherSpeedio),
            DialectSyntax::BrotherSpeedio
        );
        let mut issues = Vec::new();

        let smooth_on = parse_gcode_line_with_syntax(
            1,
            "M298 L3",
            "setup_1",
            Some(1),
            DialectSyntax::BrotherSpeedio,
            &mut issues,
        );
        assert!(smooth_on.has_m(298));
        assert_eq!(smooth_on.l, Some(3));

        let smooth_off = parse_gcode_line_with_syntax(
            2,
            "M299",
            "setup_1",
            Some(1),
            DialectSyntax::BrotherSpeedio,
            &mut issues,
        );
        assert!(smooth_off.has_m(299));

        let g77 = parse_gcode_line_with_syntax(
            3,
            "G99 G77 X10. Y20. Z-15. R2. I1.25 Q4. S1200",
            "setup_1",
            Some(1),
            DialectSyntax::BrotherSpeedio,
            &mut issues,
        );
        assert!(g77.has_g(99));
        assert!(g77.has_g(77));
        assert_eq!(g77.i, Some(1.25));
        assert_eq!(g77.q, Some(4.0));
        assert_eq!(g77.s, Some(1200.0));
        assert_eq!(g77.f, None);

        let g100 = parse_gcode_line_with_syntax(
            4,
            "G100 T02 X100. Y50. G43 H02 Z50. S12000 M03",
            "setup_1",
            Some(1),
            DialectSyntax::BrotherSpeedio,
            &mut issues,
        );
        assert!(g100.has_g(100));
        assert!(g100.has_g(43));
        assert!(g100.has_m(3));
        assert_eq!(g100.t, Some(2));
        assert_eq!(g100.h, Some(2));

        assert!(issues.is_empty(), "Unexpected Brother lexer issues: {issues:?}");
    }
}
