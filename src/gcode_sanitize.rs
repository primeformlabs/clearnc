//! Universal Controller-Aware G-Code Output Sanitizer & Hardware-Compliance Auditor (`CNC-GC12`).
//!
//! Enforces strict physical CNC controller grammar limits across every ClearNC post-processor
//! and independent verifier (`gcode_verify` + `certify`):
//! 1. Pure 7-bit printable ASCII (`0x20..=0x7E`), zero UTF-8 multibyte bytes (`0x80..=0xFF`),
//!    zero UTF-8 BOM, zero control characters.
//! 2. Zero nested or unbalanced parentheses (`((...))`, unclosed `(`, stray `)`) on ISO
//!    controllers (Mitsubishi M80, Fanuc, Haas, Mazak, Syntec, Brother, Okuma).
//! 3. Zero unsafe/macro-triggering special symbols (`[ ] { } | < > ! & % ; # $ @ \ "`)
//!    inside ISO `(...)` comments while preserving executable code tokens such as Fanuc Macro B
//!    (`#3006=1 (...)`, `#101=[#111+#113]/2.`), Siemens cycles (`CYCLE800(1,"TABLE",...)`),
//!    Siemens `;` comments, and Okuma `$NAME.MIN%` headers.
//! 4. Controller-safe comment line lengths (`<= 72` chars for ISO parens controllers;
//!    `<= 100` chars for Siemens / Heidenhain semicolon controllers).
//! 5. Exact 1:1 `SourceMap` line-count preservation via [`sanitize_line_in_place`] and
//!    [`sanitize_lines_in_place`].

use serde::{Deserialize, Serialize};

use crate::machines::ControllerDialect;

/// Native comment delimiter style for a CNC controller family.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CommentStyle {
    /// ISO RS274D parenthetical comments `(...)` — strictly NO nested `(` or `)`.
    Parens,
    /// Semicolon comments `; ...` (Siemens SINUMERIK / Heidenhain).
    Semicolon,
}

/// Hardware-level G-code lexical & comment limits for a CNC controller dialect.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct ControllerGcodeLimits {
    /// Enforce pure 7-bit printable ASCII (`0x20..=0x7E`), zero BOM, zero control bytes.
    pub strict_ascii: bool,
    /// Native comment syntax (`Parens` vs `Semicolon`).
    pub comment_style: CommentStyle,
    /// Maximum character length allowed for any comment-bearing NC line.
    pub max_comment_line_len: usize,
    /// When `true`, forbids macro brackets and unsafe control symbols
    /// (`[ ] { } | < > ! & % ; # $ @ \ "` and nested `(` / `)`) inside `(...)` comments.
    pub forbid_macro_brackets_in_comments: bool,
}

impl ControllerGcodeLimits {
    /// Resolve controller-specific G-code limits for a ClearNC [`ControllerDialect`].
    pub fn for_dialect(dialect: ControllerDialect) -> Self {
        match dialect {
            ControllerDialect::Siemens840d => Self {
                strict_ascii: true,
                comment_style: CommentStyle::Semicolon,
                max_comment_line_len: 100,
                forbid_macro_brackets_in_comments: false,
            },
            ControllerDialect::MitsubishiM80
            | ControllerDialect::FanucIso
            | ControllerDialect::MazakEia
            | ControllerDialect::SyntecTurn
            | ControllerDialect::HaasNgc
            | ControllerDialect::SyntecMill
            | ControllerDialect::BrotherSpeedio
            | ControllerDialect::OkumaOsp => Self {
                strict_ascii: true,
                comment_style: CommentStyle::Parens,
                max_comment_line_len: 72,
                forbid_macro_brackets_in_comments: true,
            },
        }
    }

    /// Limits for Heidenhain TNC controllers (`;` comments, 100-char line cap).
    pub fn heidenhain() -> Self {
        Self {
            strict_ascii: true,
            comment_style: CommentStyle::Semicolon,
            max_comment_line_len: 100,
            forbid_macro_brackets_in_comments: false,
        }
    }
}

/// Specific hardware-compliance violation category reported by [`audit_gcode_controller_compliance`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ComplianceViolationKind {
    NonAsciiByte,
    ControlCharacter,
    NestedParenthesis,
    UnbalancedParenthesis,
    ForbiddenCommentSymbol,
    CommentLineTooLong,
    ParenCommentOnSemicolonController,
}

/// A single hardware-compliance violation found on a specific 1-based NC line.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct GcodeComplianceIssue {
    /// 1-based line number in the audited NC text.
    pub line: usize,
    pub kind: ComplianceViolationKind,
    pub message: String,
    pub hint: String,
}

/// Returns `true` if `ch` is forbidden inside an ISO RS274D `(...)` comment on
/// Mitsubishi M80 / Fanuc / Haas / Mazak / Syntec / Brother / Okuma controls.
#[inline]
pub fn is_forbidden_iso_comment_char(ch: char) -> bool {
    matches!(
        ch,
        '(' | ')'
            | '['
            | ']'
            | '{'
            | '}'
            | '|'
            | '<'
            | '>'
            | '!'
            | '&'
            | '%'
            | ';'
            | '#'
            | '$'
            | '@'
            | '\\'
            | '"'
    )
}

/// Sanitize free-form comment text into strictly controller-safe, readable, uppercase
/// 7-bit printable ASCII with zero nested parens, zero non-ASCII bytes, and zero
/// unsafe control/macro symbols (`( ) [ ] { } | < > ! & % ; # $ @ \ "`).
pub fn sanitize_comment_body(text: &str, _dialect: ControllerDialect) -> String {
    let mut raw = String::with_capacity(text.len() + 16);
    let mut chars = text.chars().peekable();
    while let Some(ch) = chars.next() {
        match ch {
            '\u{FEFF}' => {}
            '-' if chars.peek() == Some(&'>') => {
                chars.next();
                raw.push_str(" TO ");
            }
            '>' if chars.peek() == Some(&'=') => {
                chars.next();
                raw.push_str(" MIN ");
            }
            '<' if chars.peek() == Some(&'=') => {
                chars.next();
                raw.push_str(" MAX ");
            }
            'Ø' | 'ø' | '⌀' => raw.push_str(" DIA "),
            '—' | '–' | '−' => raw.push_str(" - "),
            '→' | '⇒' | '➜' => raw.push_str(" TO "),
            '±' => raw.push_str("+-"),
            '≥' => raw.push_str(" MIN "),
            '≤' => raw.push_str(" MAX "),
            '°' => raw.push_str(" DEG "),
            '×' => raw.push('X'),
            'θ' | 'Θ' => raw.push_str(" THETA "),
            '·' | '•' => raw.push_str(" / "),
            'µ' | 'μ' => raw.push('U'),
            '²' => raw.push('2'),
            '³' => raw.push('3'),
            '½' => raw.push_str("1/2"),
            '¼' => raw.push_str("1/4"),
            '¾' => raw.push_str("3/4"),
            '|' => raw.push_str(" / "),
            '&' => raw.push_str(" AND "),
            ';' => raw.push_str(", "),
            '(' | ')' | '[' | ']' | '{' | '}' | '<' | '>' | '!' | '%' | '#' | '$' | '@' | '\\'
            | '"' | '\'' | '`' | '~' | '^' | '?' | '’' | '‘' | '“' | '”' => raw.push(' '),
            c if c.is_ascii_alphanumeric() => raw.push(c.to_ascii_uppercase()),
            ' ' | '.' | '_' | '/' | '+' | '-' | ':' | '=' | ',' | '*' => raw.push(ch),
            _ => raw.push(' '),
        }
    }

    let mut out = String::with_capacity(raw.len());
    let mut prev_space = true;
    for ch in raw.chars() {
        if ch == ' ' {
            if !prev_space {
                out.push(' ');
                prev_space = true;
            }
        } else {
            if matches!(ch, ':' | ',') && out.ends_with(' ') {
                out.pop();
            }
            out.push(ch);
            prev_space = false;
        }
    }
    while out.ends_with(' ') {
        out.pop();
    }
    out
}

/// Truncate an already-sanitized ASCII comment body to at most `max_len` bytes,
/// preferring a clean word boundary when possible.
pub fn truncate_comment_body(body: &str, max_len: usize) -> String {
    if body.len() <= max_len {
        return body.to_string();
    }
    if max_len == 0 {
        return String::new();
    }
    let slice = &body[..max_len];
    let cut = if body.as_bytes().get(max_len) == Some(&b' ') {
        slice
    } else if let Some(sp) = slice.rfind(' ') {
        if sp >= max_len / 2 {
            &slice[..sp]
        } else {
            slice
        }
    } else {
        slice
    };
    cut.trim_end().to_string()
}

/// Format a single controller comment line (truncated safely to `max_comment_line_len`).
pub fn format_comment_line(text: &str, dialect: ControllerDialect) -> String {
    let limits = ControllerGcodeLimits::for_dialect(dialect);
    let body = sanitize_comment_body(text, dialect);
    let body = if body.is_empty() {
        "CLEARNC".to_string()
    } else {
        body
    };
    let max_body = limits.max_comment_line_len.saturating_sub(2).max(1);
    let cut = truncate_comment_body(&body, max_body);
    match limits.comment_style {
        CommentStyle::Parens => format!("({cut})"),
        CommentStyle::Semicolon => format!("; {cut}"),
    }
}

/// Format a code block with an inline controller comment, strictly respecting
/// `max_comment_line_len` without ever truncating executable G-code.
pub fn format_inline_comment(code: &str, text: &str, dialect: ControllerDialect) -> String {
    let limits = ControllerGcodeLimits::for_dialect(dialect);
    let code_clean = sanitize_code_fragment(code);
    let body = sanitize_comment_body(text, dialect);
    if body.is_empty() {
        return code_clean;
    }
    if code_clean.is_empty() {
        return format_comment_line(&body, dialect);
    }
    let overhead = code_clean.len() + 3; // " (" + ")" OR " ; "
    if overhead + 4 > limits.max_comment_line_len {
        return code_clean;
    }
    let max_body = limits.max_comment_line_len - overhead;
    let cut = truncate_comment_body(&body, max_body);
    if cut.is_empty() {
        return code_clean;
    }
    match limits.comment_style {
        CommentStyle::Parens => format!("{code_clean} ({cut})"),
        CommentStyle::Semicolon => format!("{code_clean} ; {cut}"),
    }
}

/// Word-wrap `text` into 1..N controller-compliant comment lines, each guaranteed to be
/// strictly `<= ControllerGcodeLimits::for_dialect(dialect).max_comment_line_len`.
pub fn wrap_comment_lines(text: &str, dialect: ControllerDialect) -> Vec<String> {
    wrap_comment_lines_with_indent(text, dialect, "")
}

/// Word-wrap `text` into 1..N controller-compliant comment lines with an optional
/// ASCII continuation prefix (e.g. `"  "` for operator checklists).
pub fn wrap_comment_lines_with_indent(
    text: &str,
    dialect: ControllerDialect,
    cont_prefix: &str,
) -> Vec<String> {
    wrap_comment_lines_with_options(text, dialect, cont_prefix, None)
}

/// Word-wrap `text` into 1..N controller-compliant comment lines with an optional
/// continuation prefix and optional inner-length cap (always clamped to controller limits).
pub fn wrap_comment_lines_with_options(
    text: &str,
    dialect: ControllerDialect,
    cont_prefix: &str,
    max_inner_override: Option<usize>,
) -> Vec<String> {
    let limits = ControllerGcodeLimits::for_dialect(dialect);
    let clean = sanitize_comment_body(text, dialect);
    if clean.is_empty() {
        return Vec::new();
    }
    let controller_inner = limits.max_comment_line_len.saturating_sub(2).max(8);
    let inner_limit = max_inner_override
        .map(|cap| cap.min(controller_inner).max(8))
        .unwrap_or(controller_inner);
    let safe_prefix: String = cont_prefix
        .chars()
        .filter(|c| c.is_ascii() && !c.is_ascii_control() && !is_forbidden_iso_comment_char(*c))
        .take(inner_limit / 4)
        .collect();

    let mut wrapped: Vec<String> = Vec::new();
    let mut current = String::new();

    for word in clean.split(' ') {
        if word.is_empty() {
            continue;
        }
        if current.is_empty() {
            let prefix = if wrapped.is_empty() { "" } else { safe_prefix.as_str() };
            let avail = inner_limit.saturating_sub(prefix.len()).max(1);
            if word.len() <= avail {
                current.push_str(prefix);
                current.push_str(word);
            } else {
                let mut rest = word;
                while !rest.is_empty() {
                    let p = if wrapped.is_empty() && current.is_empty() {
                        ""
                    } else {
                        safe_prefix.as_str()
                    };
                    let a = inner_limit.saturating_sub(p.len()).max(1);
                    let take = rest.len().min(a);
                    let (head, tail) = rest.split_at(take);
                    if tail.is_empty() {
                        current.push_str(p);
                        current.push_str(head);
                    } else {
                        wrapped.push(format!("{p}{head}"));
                    }
                    rest = tail;
                }
            }
        } else if current.len() + 1 + word.len() <= inner_limit {
            current.push(' ');
            current.push_str(word);
        } else {
            wrapped.push(std::mem::take(&mut current));
            let avail = inner_limit.saturating_sub(safe_prefix.len()).max(1);
            if word.len() <= avail {
                current.push_str(&safe_prefix);
                current.push_str(word);
            } else {
                let mut rest = word;
                while !rest.is_empty() {
                    let take = rest.len().min(avail);
                    let (head, tail) = rest.split_at(take);
                    if tail.is_empty() {
                        current.push_str(&safe_prefix);
                        current.push_str(head);
                    } else {
                        wrapped.push(format!("{safe_prefix}{head}"));
                    }
                    rest = tail;
                }
            }
        }
    }
    if !current.is_empty() {
        wrapped.push(current);
    }

    wrapped
        .into_iter()
        .map(|chunk| match limits.comment_style {
            CommentStyle::Parens => format!("({chunk})"),
            CommentStyle::Semicolon => format!("; {chunk}"),
        })
        .collect()
}

/// Sanitize the executable (non-comment) portion of an NC line into pure 7-bit printable ASCII
/// without altering valid G-code, Fanuc Macro B (`#101=[#111+#113]/2.`), Siemens cycles
/// (`CYCLE800(1,"TABLE",...)`), or Okuma `$NAME.MIN%` headers.
fn sanitize_code_fragment(code: &str) -> String {
    let mut out = String::with_capacity(code.len());
    for ch in code.chars() {
        match ch {
            '\u{FEFF}' => {}
            '—' | '–' | '−' => out.push('-'),
            '\t' | '\r' | '\n' => out.push(' '),
            c if c.is_ascii() && !c.is_ascii_control() => out.push(c),
            _ => out.push(' '),
        }
    }
    out.trim().to_string()
}

/// Find the byte index of the first `;` outside double-quoted string literals (`"..."`).
fn find_semicolon_outside_quotes(line: &str) -> Option<usize> {
    let mut in_quotes = false;
    for (idx, ch) in line.char_indices() {
        match ch {
            '"' => in_quotes = !in_quotes,
            ';' if !in_quotes => return Some(idx),
            _ => {}
        }
    }
    None
}

/// Collapse repeated ASCII spaces in a code fragment when an inline comment was extracted
/// from the middle of a line (leaving double spaces).
fn collapse_midline_spaces(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    let mut prev_space = false;
    for ch in s.chars() {
        if ch == ' ' {
            if !prev_space {
                out.push(' ');
                prev_space = true;
            }
        } else {
            out.push(ch);
            prev_space = false;
        }
    }
    out.trim().to_string()
}

/// Sanitize a single NC line strictly in-place (preserving exact 1:1 line count for `SourceMap`)
/// so it is guaranteed to pass [`audit_gcode_controller_compliance`] for `dialect`.
///
/// Preserves executable code including `#3006=1 (...)` Macro B messages, `[#100+#101]` macro
/// expressions, Siemens `CYCLExxx(...)` / `;` comments / `;$PATH=...`, and Okuma `$NAME.MIN%`.
pub fn sanitize_line_in_place(line: &str, dialect: ControllerDialect) -> String {
    let stripped = line
        .strip_prefix('\u{FEFF}')
        .unwrap_or(line)
        .trim_end_matches(&['\r', '\n'][..]);
    if stripped.trim().is_empty() {
        return String::new();
    }

    let limits = ControllerGcodeLimits::for_dialect(dialect);

    match limits.comment_style {
        CommentStyle::Semicolon => {
            let trimmed = stripped.trim();
            if trimmed.starts_with(";$PATH=") {
                let clean = sanitize_code_fragment(trimmed);
                return if clean.len() <= limits.max_comment_line_len {
                    clean
                } else {
                    clean[..limits.max_comment_line_len].trim_end().to_string()
                };
            }
            if let Some(semi_idx) = find_semicolon_outside_quotes(stripped) {
                let code_part = sanitize_code_fragment(&stripped[..semi_idx]);
                let comment_raw = &stripped[semi_idx + 1..];
                let body = sanitize_comment_body(comment_raw, dialect);
                if code_part.is_empty() {
                    if body.is_empty() {
                        return ";".into();
                    }
                    let max_body = limits.max_comment_line_len.saturating_sub(2).max(1);
                    let cut = truncate_comment_body(&body, max_body);
                    format!("; {cut}")
                } else {
                    if body.is_empty() {
                        return code_part;
                    }
                    let overhead = code_part.len() + 3; // " ; "
                    if overhead + 4 <= limits.max_comment_line_len {
                        let max_body = limits.max_comment_line_len - overhead;
                        let cut = truncate_comment_body(&body, max_body);
                        if cut.is_empty() {
                            code_part
                        } else {
                            format!("{code_part} ; {cut}")
                        }
                    } else {
                        code_part
                    }
                }
            } else if trimmed.starts_with('(') && trimmed.ends_with(')') && trimmed.len() >= 2 {
                // Convert accidental ISO parenthetical comment on a semicolon controller to `; ...`.
                let body = sanitize_comment_body(&trimmed[1..trimmed.len() - 1], dialect);
                if body.is_empty() {
                    ";".into()
                } else {
                    let max_body = limits.max_comment_line_len.saturating_sub(2).max(1);
                    let cut = truncate_comment_body(&body, max_body);
                    format!("; {cut}")
                }
            } else {
                sanitize_code_fragment(stripped)
            }
        }
        CommentStyle::Parens => {
            let trimmed = stripped.trim();
            if trimmed == "%" {
                return "%".into();
            }
            if dialect == ControllerDialect::OkumaOsp
                && trimmed.starts_with('$')
                && !trimmed.contains('(')
                && !trimmed.contains(')')
            {
                return sanitize_code_fragment(trimmed);
            }

            let mut code_buf = String::with_capacity(stripped.len());
            let mut comments: Vec<String> = Vec::new();
            let mut cur_comment = String::new();
            let mut depth: usize = 0;

            for ch in stripped.chars() {
                match ch {
                    '(' => {
                        if depth == 0 {
                            depth = 1;
                            cur_comment.clear();
                        } else {
                            depth += 1;
                            cur_comment.push('(');
                        }
                    }
                    ')' => {
                        if depth == 0 {
                            // Stray unbalanced closing paren outside comment — strip cleanly.
                        } else if depth == 1 {
                            depth = 0;
                            comments.push(std::mem::take(&mut cur_comment));
                        } else {
                            depth -= 1;
                            cur_comment.push(')');
                        }
                    }
                    other => {
                        if depth > 0 {
                            cur_comment.push(other);
                        } else {
                            code_buf.push(other);
                        }
                    }
                }
            }
            if depth > 0 {
                // Unclosed '(' — flush so the output comment is cleanly closed.
                comments.push(cur_comment);
            }

            let code_clean = if comments.is_empty() {
                sanitize_code_fragment(&code_buf)
            } else {
                collapse_midline_spaces(&sanitize_code_fragment(&code_buf))
            };

            if comments.is_empty() {
                return code_clean;
            }

            let sanitized_parts: Vec<String> = comments
                .iter()
                .map(|c| sanitize_comment_body(c, dialect))
                .filter(|s| !s.is_empty())
                .collect();
            let merged_body = sanitized_parts.join(" / ");

            if code_clean.is_empty() {
                let body = if merged_body.is_empty() {
                    "CLEARNC".to_string()
                } else {
                    merged_body
                };
                let max_body = limits.max_comment_line_len.saturating_sub(2).max(1);
                let cut = truncate_comment_body(&body, max_body);
                format!("({cut})")
            } else if merged_body.is_empty() {
                code_clean
            } else {
                let overhead = code_clean.len() + 3; // " (" + ")"
                if overhead + 4 <= limits.max_comment_line_len {
                    let max_body = limits.max_comment_line_len - overhead;
                    let cut = truncate_comment_body(&merged_body, max_body);
                    if cut.is_empty() {
                        code_clean
                    } else {
                        format!("{code_clean} ({cut})")
                    }
                } else {
                    code_clean
                }
            }
        }
    }
}

/// Sanitize every NC line in `lines` in-place while preserving exact 1:1 line count and
/// `SourceMap` line indices.
pub fn sanitize_lines_in_place(lines: &mut [String], dialect: ControllerDialect) {
    for line in lines.iter_mut() {
        *line = sanitize_line_in_place(line, dialect);
    }
}

/// Independently audit emitted G-code against physical CNC controller lexical & comment limits.
///
/// Checks every line for:
/// - Non-ASCII UTF-8 bytes (`0x80..=0xFF`) and UTF-8 BOM (`\u{FEFF}`).
/// - ASCII control characters (`< 0x20` or `0x7F`, e.g., tabs, NUL, ESC, stray CR).
/// - Nested or unbalanced parentheses (`((...))`, unclosed `(`, unmatched `)`) on ISO controls.
/// - Forbidden symbols inside ISO `(...)` comments (`[ ] { } | < > ! & % ; # $ @ \ "`).
/// - Parenthetical comments on semicolon-only controllers (Siemens / Heidenhain).
/// - Over-long comment-bearing lines (`> max_comment_line_len`).
pub fn audit_gcode_controller_compliance(
    gcode: &str,
    dialect: ControllerDialect,
) -> Vec<GcodeComplianceIssue> {
    let limits = ControllerGcodeLimits::for_dialect(dialect);
    let mut issues: Vec<GcodeComplianceIssue> = Vec::new();

    for (idx, raw_line) in gcode.lines().enumerate() {
        let line_no = idx + 1;

        if limits.strict_ascii {
            if let Some(bad_ch) = raw_line.chars().find(|c| !c.is_ascii()) {
                let is_bom = bad_ch == '\u{FEFF}';
                issues.push(GcodeComplianceIssue {
                    line: line_no,
                    kind: ComplianceViolationKind::NonAsciiByte,
                    message: if is_bom {
                        format!(
                            "UTF-8 BOM (U+FEFF) detected on {} NC output; controller requires pure 7-bit ASCII.",
                            dialect.display_name()
                        )
                    } else {
                        format!(
                            "Non-ASCII character '{}' (U+{:04X}) detected on {} NC output; controller requires pure 7-bit ASCII (0x20..0x7E).",
                            bad_ch,
                            bad_ch as u32,
                            dialect.display_name()
                        )
                    },
                    hint: "Transliterate Unicode symbols (e.g. Ø -> DIA, — -> -, ± -> +-, ° -> DEG, → -> TO) via gcode_sanitize.".into(),
                });
            }

            if let Some(ctrl_b) = raw_line
                .bytes()
                .find(|&b| b < 0x20 || b == 0x7F)
            {
                issues.push(GcodeComplianceIssue {
                    line: line_no,
                    kind: ComplianceViolationKind::ControlCharacter,
                    message: format!(
                        "Non-printable ASCII control byte 0x{ctrl_b:02X} detected on {} NC output.",
                        dialect.display_name()
                    ),
                    hint: "Emit only printable 7-bit ASCII (0x20..0x7E) separated by line feeds.".into(),
                });
            }
        }

        match limits.comment_style {
            CommentStyle::Parens => {
                let mut depth: usize = 0;
                let mut has_comment = false;
                let mut reported_nested = false;
                let mut reported_unbalanced = false;
                let mut forbidden: Vec<char> = Vec::new();

                for ch in raw_line.chars() {
                    match ch {
                        '(' => {
                            has_comment = true;
                            if depth >= 1 && !reported_nested {
                                issues.push(GcodeComplianceIssue {
                                    line: line_no,
                                    kind: ComplianceViolationKind::NestedParenthesis,
                                    message: format!(
                                        "Nested parenthesis inside comment on {} — ISO controllers close the comment at the first ')' and parse the remainder as broken G-code.",
                                        dialect.display_name()
                                    ),
                                    hint: "Strip inner '(' and ')' from all comment text before wrapping in (...).".into(),
                                });
                                reported_nested = true;
                            }
                            depth += 1;
                        }
                        ')' => {
                            if depth == 0 {
                                if !reported_unbalanced {
                                    issues.push(GcodeComplianceIssue {
                                        line: line_no,
                                        kind: ComplianceViolationKind::UnbalancedParenthesis,
                                        message: format!(
                                            "Unmatched closing parenthesis ')' outside comment on {}.",
                                            dialect.display_name()
                                        ),
                                        hint: "Every ')' must match an opening '(' on the same block.".into(),
                                    });
                                    reported_unbalanced = true;
                                }
                            } else {
                                depth -= 1;
                            }
                        }
                        other => {
                            if depth >= 1
                                && limits.forbid_macro_brackets_in_comments
                                && is_forbidden_iso_comment_char(other)
                                && !forbidden.contains(&other)
                            {
                                forbidden.push(other);
                            }
                        }
                    }
                }

                if depth > 0 && !reported_unbalanced {
                    issues.push(GcodeComplianceIssue {
                        line: line_no,
                        kind: ComplianceViolationKind::UnbalancedParenthesis,
                        message: format!(
                            "Unclosed opening parenthesis '(' on {} — controller will swallow subsequent blocks or alarm.",
                            dialect.display_name()
                        ),
                        hint: "Close every parenthetical comment with ')' on the same block.".into(),
                    });
                }

                if !forbidden.is_empty() {
                    let sym_list: String = forbidden
                        .iter()
                        .map(|c| format!("'{c}'"))
                        .collect::<Vec<_>>()
                        .join(", ");
                    issues.push(GcodeComplianceIssue {
                        line: line_no,
                        kind: ComplianceViolationKind::ForbiddenCommentSymbol,
                        message: format!(
                            "Forbidden symbol(s) {sym_list} inside ISO comment on {} (breaks screen scrolling, macro parser, or DNC framing).",
                            dialect.display_name()
                        ),
                        hint: "Sanitize comments to remove [ ] { } | < > ! & % ; # $ @ \\ \" before emitting (...).".into(),
                    });
                }

                let char_len = raw_line.chars().count();
                if has_comment && char_len > limits.max_comment_line_len {
                    issues.push(GcodeComplianceIssue {
                        line: line_no,
                        kind: ComplianceViolationKind::CommentLineTooLong,
                        message: format!(
                            "Comment line length {char_len} exceeds {} limit of {} characters.",
                            dialect.display_name(),
                            limits.max_comment_line_len
                        ),
                        hint: format!(
                            "Wrap or truncate comment lines to <= {} characters for {}.",
                            limits.max_comment_line_len,
                            dialect.display_name()
                        ),
                    });
                }
            }
            CommentStyle::Semicolon => {
                let semi_idx = find_semicolon_outside_quotes(raw_line);
                let code_part = match semi_idx {
                    Some(i) => &raw_line[..i],
                    None => raw_line,
                };
                if code_part.trim().starts_with('(') {
                    issues.push(GcodeComplianceIssue {
                        line: line_no,
                        kind: ComplianceViolationKind::ParenCommentOnSemicolonController,
                        message: format!(
                            "ISO parenthetical comment '(...)' emitted on {} — controller requires ';' comments.",
                            dialect.display_name()
                        ),
                        hint: "Use '; ...' comments on Siemens SINUMERIK / Heidenhain controllers.".into(),
                    });
                }
                let char_len = raw_line.chars().count();
                if semi_idx.is_some() && char_len > limits.max_comment_line_len {
                    issues.push(GcodeComplianceIssue {
                        line: line_no,
                        kind: ComplianceViolationKind::CommentLineTooLong,
                        message: format!(
                            "Comment line length {char_len} exceeds {} limit of {} characters.",
                            dialect.display_name(),
                            limits.max_comment_line_len
                        ),
                        hint: format!(
                            "Wrap or truncate comment lines to <= {} characters for {}.",
                            limits.max_comment_line_len,
                            dialect.display_name()
                        ),
                    });
                }
            }
        }
    }

    issues
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sanitize_comment_body_transliterates_cad_unicode_and_strips_unsafe_symbols() {
        let raw = "Bore Ø10.5 — ±0.02 @ 45° → ≥8.0 ≤12.0 [ROUGH] (nested) | A & B; 2×3! %#$\\\"";
        let clean = sanitize_comment_body(raw, ControllerDialect::MitsubishiM80);
        assert!(clean.is_ascii());
        assert!(clean.contains("DIA 10.5"));
        assert!(clean.contains("+-0.02"));
        assert!(clean.contains("45 DEG"));
        assert!(clean.contains("TO"));
        assert!(clean.contains("MIN 8.0"));
        assert!(clean.contains("MAX 12.0"));
        assert!(clean.contains("ROUGH"));
        assert!(clean.contains("NESTED"));
        assert!(clean.contains("A AND B, 2X3"));
        for ch in clean.chars() {
            assert!(
                !is_forbidden_iso_comment_char(ch),
                "Forbidden char '{ch}' leaked into '{clean}'"
            );
        }
    }

    #[test]
    fn sanitize_line_in_place_preserves_macro_b_siemens_and_okuma_headers() {
        let m80 = sanitize_line_in_place(
            "#3006=1 (JOG PROBE OVER BORE (Ø10.0) ±0.05 | [CHECK])",
            ControllerDialect::MitsubishiM80,
        );
        assert!(m80.starts_with("#3006=1 ("));
        assert!(m80.len() <= 72);
        assert!(audit_gcode_controller_compliance(&m80, ControllerDialect::MitsubishiM80).is_empty());

        let macro_expr = sanitize_line_in_place(
            "#101=[#111+#113]/2. (MIDPOINT (X))",
            ControllerDialect::MitsubishiM80,
        );
        assert!(macro_expr.starts_with("#101=[#111+#113]/2. (MIDPOINT X)"));
        assert!(audit_gcode_controller_compliance(&macro_expr, ControllerDialect::MitsubishiM80).is_empty());

        let okuma = sanitize_line_in_place("$PART_S1.MIN%", ControllerDialect::OkumaOsp);
        assert_eq!(okuma, "$PART_S1.MIN%");
        assert!(audit_gcode_controller_compliance(&okuma, ControllerDialect::OkumaOsp).is_empty());

        let siemens = sanitize_line_in_place(
            "CYCLE800(1,\"TABLE\",100000,57,0.,0.,0.,0.,45.,0.,0.,0.,0.,-1,100,1) ; TILT 45°",
            ControllerDialect::Siemens840d,
        );
        assert!(siemens.starts_with("CYCLE800(1,\"TABLE\""));
        assert!(siemens.contains("; TILT 45 DEG"));
        assert!(audit_gcode_controller_compliance(&siemens, ControllerDialect::Siemens840d).is_empty());
    }

    #[test]
    fn wrap_comment_lines_respects_controller_limits() {
        let long = "STEP 1: VERY LONG PROGRAM DESCRIPTION WITH Ø12.5 BORE — ±0.02 TOLERANCE → FINISH AT 45° [VERIFIED] | CHECK CLAMPS AND DATUM";
        let m80_lines = wrap_comment_lines(long, ControllerDialect::MitsubishiM80);
        assert!(m80_lines.len() >= 2);
        for l in &m80_lines {
            assert!(l.len() <= 72, "M80 line too long ({}): {l}", l.len());
            assert!(audit_gcode_controller_compliance(l, ControllerDialect::MitsubishiM80).is_empty());
        }

        let s840_lines = wrap_comment_lines(long, ControllerDialect::Siemens840d);
        for l in &s840_lines {
            assert!(l.len() <= 100, "Siemens line too long ({}): {l}", l.len());
            assert!(audit_gcode_controller_compliance(l, ControllerDialect::Siemens840d).is_empty());
        }
    }

    #[test]
    fn audit_catches_all_broken_m80_violations() {
        let broken = [
            "(STEP 1: POCKET (NESTED PAREN))",
            "(BORE Ø10 — ±0.05)",
            "(ROUGH [MACRO BRACKETS] | PIPE)",
            "(THIS COMMENT LINE IS WAY TOO LONG FOR MITSUBISHI M80 SCREEN SCROLLING AND EXCEEDS 72 CHARACTERS BY A LOT)",
            "(UNCLOSED PAREN",
            "G00 X10.) Y20.",
        ]
        .join("\n");
        let issues = audit_gcode_controller_compliance(&broken, ControllerDialect::MitsubishiM80);
        assert!(issues.iter().any(|i| i.line == 1 && i.kind == ComplianceViolationKind::NestedParenthesis));
        assert!(issues.iter().any(|i| i.line == 2 && i.kind == ComplianceViolationKind::NonAsciiByte));
        assert!(issues.iter().any(|i| i.line == 3 && i.kind == ComplianceViolationKind::ForbiddenCommentSymbol));
        assert!(issues.iter().any(|i| i.line == 4 && i.kind == ComplianceViolationKind::CommentLineTooLong));
        assert!(issues.iter().any(|i| i.line == 5 && i.kind == ComplianceViolationKind::UnbalancedParenthesis));
        assert!(issues.iter().any(|i| i.line == 6 && i.kind == ComplianceViolationKind::UnbalancedParenthesis));
    }
}
