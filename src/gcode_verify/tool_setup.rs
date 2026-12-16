//! Independent Safety & Dialect Verifier for Companion One-Time Tool Setup Programs (`tool_setup_gcode`).
//!
//! Independently lexes and validates the emitted Tool Setup NC text against 10 hard safety
//! invariants across all lathe, mill-turn, and milling controller dialects:
//! 1. Zero `G96`/`G961` (Constant Surface Speed) anywhere in the setup program.
//! 2. Zero `G00` workpiece rapids — permits only machine-home retracts (`SUPA G00`, `G53 G00`,
//!    `G28`/`G30`, or Okuma safe-home retract `G00 X{safe} Z{safe}` far clear of stock).
//! 3. Zero absolute `X`/`Y`/`Z` `G01` moves — all `G01` moves must be incremental (`U`/`W`,
//!    Siemens `IC(...)`, or strictly bracketed inside `G91`..`G90`).
//! 4. Spindle stopped (`M05`) before every `M00` pause, every tool change/index, and program end.
//! 5. Feed mode interlock: `G98`/`G94` (feed/min) active before every spindle-off `G01`;
//!    `G99`/`G95` (feed/rev) active before every spindle-on `G01`.
//! 6. Conservative RPM ceiling: every programmed `S` and Siemens `LIMS=` value
//!    `<= 1200 RPM` and `<= machine.kinematics.max_spindle_rpm`.
//! 7. Balanced `G91`/`G90`: never leave modal `G91` active across `M00`, safe home, tool change,
//!    or program end (`M30`/`M02`).
//! 8. Dialect syntax: zero parenthetical comments or stray `(` / `)` on Siemens (`Siemens840d`),
//!    valid NC lexing, and a valid program end (`M30` or `M02`) on all dialects.
//! 9. Tool slot parity: every tool number referenced in the setup program matches a resolved
//!    `ToolSlot` in the production program (`T{st:02}{off:02}`, Okuma `T00{st:02}00`/`T{off:02}{st:02}{off:02}`,
//!    Siemens `T{st}`, Brother `G100 T{st}`, Mill/Mill-Turn `T{st} M06`, and probe `G65 ... T{st} H{off}`).
//! 10. No `G28 W0.` on Mazak Integrex Mill-Turn (`MazakEia` + `mill_turn`, where `W` is the
//!     sub-spindle axis rather than incremental Z).

use std::collections::BTreeSet;

use crate::diagnostics::Severity;
use crate::expander::ExpandedProgram;
use crate::machines::{ControllerDialect, MachineProfile};
use crate::motion::{MotionPlan, ToolSlot, ToolingMap};

use super::lexer::{decode_lathe_tool_word, parse_gcode_line_with_syntax, DialectSyntax};
use super::{build_slot_map, GcodeProgramSummary, GcodeVerifyIssue};

pub const TOOL_SETUP_PROGRAM_KEY: &str = "tool_setup";
pub const TOOL_SETUP_MAX_RPM: f64 = 1200.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FeedMode {
    PerMin,
    PerRev,
}

#[derive(Debug, Default)]
struct SiemensAxisParse {
    ic_axes: Vec<char>,
    ac_axes: Vec<char>,
    sanitized_line: String,
    unclosed_axis_paren: bool,
    invalid_axis_number: Option<String>,
    stray_paren_in_code: bool,
}

/// Extract Siemens `X=IC(<val>)` / `Z=IC(<val>)` and `X=AC(<val>)` / `Z=AC(<val>)` tokens from the
/// active code portion (before `;`) of a SINUMERIK block so the shared ISO/Siemens lexer can parse
/// the remaining words cleanly while preserving full awareness of incremental vs absolute axes
/// and detecting any illegal parentheses outside `IC(...)`, `AC(...)`, `CYCLExxx(...)`, and `TRAORI(...)`.
fn preprocess_siemens_line(raw: &str) -> SiemensAxisParse {
    let mut res = SiemensAxisParse::default();

    let (code_part, comment_part) = match raw.find(';') {
        Some(idx) => (&raw[..idx], Some(&raw[idx..])),
        None => (raw, None),
    };

    let bytes = code_part.as_bytes();
    let len = bytes.len();
    let mut out_code = String::with_capacity(len);
    let mut i = 0usize;

    while i < len {
        let ch = bytes[i] as char;
        let is_axis_letter = matches!(ch.to_ascii_uppercase(), 'X' | 'Y' | 'Z');
        let prev_is_ident = i > 0 && (bytes[i - 1].is_ascii_alphanumeric() || bytes[i - 1] == b'_');

        if is_axis_letter && !prev_is_ident {
            let mut j = i + 1;
            while j < len && bytes[j].is_ascii_whitespace() {
                j += 1;
            }
            if j < len && bytes[j] == b'=' {
                j += 1;
                while j < len && bytes[j].is_ascii_whitespace() {
                    j += 1;
                }
                if j + 2 <= len {
                    let kw = &code_part[j..j + 2];
                    let is_ic = kw.eq_ignore_ascii_case("IC");
                    let is_ac = kw.eq_ignore_ascii_case("AC");
                    if is_ic || is_ac {
                        let mut k = j + 2;
                        while k < len && bytes[k].is_ascii_whitespace() {
                            k += 1;
                        }
                        if k < len && bytes[k] == b'(' {
                            let axis = ch.to_ascii_uppercase();
                            let val_start = k + 1;
                            let mut depth = 1i32;
                            let mut pos = val_start;
                            let mut closed = false;
                            while pos < len {
                                if bytes[pos] == b'(' {
                                    depth += 1;
                                } else if bytes[pos] == b')' {
                                    depth -= 1;
                                    if depth == 0 {
                                        closed = true;
                                        break;
                                    }
                                }
                                pos += 1;
                            }
                            if !closed {
                                res.unclosed_axis_paren = true;
                                out_code.push(' ');
                                i = len;
                                continue;
                            }
                            let inner = code_part[val_start..pos].trim();
                            if inner.parse::<f64>().ok().filter(|v| v.is_finite()).is_none() {
                                res.invalid_axis_number = Some(format!("{axis}={kw}({inner})"));
                            }
                            if is_ic {
                                res.ic_axes.push(axis);
                            } else {
                                res.ac_axes.push(axis);
                            }
                            out_code.push(' ');
                            i = pos + 1;
                            continue;
                        }
                    }
                }
            }
        }

        out_code.push(ch);
        i += 1;
    }

    // Check for any stray ')' in active code outside valid CYCLExxx(...) / TRAORI(...) calls
    // (opening '(' comments are caught via `pl.has_paren_comment`, while lone ')' would otherwise
    // only trigger a generic lexer token error).
    {
        let mut depth = 0i32;
        let ob = out_code.as_bytes();
        let mut idx = 0usize;
        while idx < ob.len() {
            if ob[idx] == b'(' {
                depth += 1;
            } else if ob[idx] == b')' {
                if depth == 0 {
                    res.stray_paren_in_code = true;
                } else {
                    depth -= 1;
                }
            }
            idx += 1;
        }
    }

    res.sanitized_line = match comment_part {
        Some(c) => format!("{out_code}{c}"),
        None => out_code,
    };
    res
}

fn push_error(
    issues: &mut Vec<GcodeVerifyIssue>,
    code: &str,
    rule: &str,
    gcode_line: usize,
    message: impl Into<String>,
    hint: Option<&str>,
) {
    issues.push(GcodeVerifyIssue {
        code: code.to_string(),
        severity: Severity::Error,
        rule: rule.to_string(),
        program_key: TOOL_SETUP_PROGRAM_KEY.to_string(),
        gcode_line,
        message: message.into(),
        hint: hint.map(str::to_string),
        setup_index: None,
        source_line: None,
    });
}

fn is_valid_okuma_safe_home(
    machine: &MachineProfile,
    is_lathe_like: bool,
    in_g91: bool,
    spindle_on: bool,
    x: Option<f64>,
    z: Option<f64>,
    u: Option<f64>,
    w: Option<f64>,
    stock_dia: f64,
) -> bool {
    if machine.dialect != ControllerDialect::OkumaOsp || !is_lathe_like {
        return false;
    }
    if in_g91 || spindle_on || u.is_some() || w.is_some() {
        return false;
    }
    let (Some(xv), Some(zv)) = (x, z) else {
        return false;
    };
    let min_safe_x = if machine.kinematics.x_travel_mm > 0.0 {
        (stock_dia + 30.0)
            .max(150.0)
            .min((machine.kinematics.x_travel_mm - 10.0).max(stock_dia + 10.0))
    } else {
        (stock_dia + 30.0).max(150.0)
    };
    let min_safe_z = 100.0;
    xv >= min_safe_x - 1e-6 && zv >= min_safe_z - 1e-6
}

/// Independently verify a companion Tool Setup G-code program (`tool_setup_gcode`) using the
/// default resolved tool slots from `plan`.
pub fn verify_tool_setup_gcode(
    gcode: &str,
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    machine: &MachineProfile,
) -> (GcodeProgramSummary, Vec<GcodeVerifyIssue>) {
    verify_tool_setup_gcode_with_tooling(gcode, prog, plan, machine, None)
}

/// Independently verify a companion Tool Setup G-code program (`tool_setup_gcode`) with an
/// optional custom `ToolingMap` (matching Tool Crib pocket/offset assignments).
pub fn verify_tool_setup_gcode_with_tooling(
    gcode: &str,
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    machine: &MachineProfile,
    tooling_map: Option<&ToolingMap>,
) -> (GcodeProgramSummary, Vec<GcodeVerifyIssue>) {
    let mut issues: Vec<GcodeVerifyIssue> = Vec::new();
    let lines: Vec<&str> = gcode.lines().collect();

    let dialect = machine.dialect;
    let syntax = DialectSyntax::from_dialect(dialect);
    let is_siemens = dialect == ControllerDialect::Siemens840d;
    let is_okuma = dialect == ControllerDialect::OkumaOsp;
    let is_mazak_millturn = dialect == ControllerDialect::MazakEia
        && (prog.flavor == "mill_turn" || machine.flavor == "mill_turn");
    let is_lathe_like = matches!(prog.flavor.as_str(), "lathe" | "mill_turn")
        || matches!(machine.flavor.as_str(), "lathe" | "mill_turn");

    let machine_max_rpm = if machine.kinematics.max_spindle_rpm > 0 {
        machine.kinematics.max_spindle_rpm as f64
    } else {
        TOOL_SETUP_MAX_RPM
    };
    let max_allowed_rpm = TOOL_SETUP_MAX_RPM.min(machine_max_rpm);
    let stock_dia = if is_lathe_like {
        crate::turning_geom::resolve_turning_stock(&prog.stock, 50.0).envelope_dia_mm
    } else {
        0.0
    };

    // Build resolved production ToolSlot set (scoped to plan.tools_used when non-empty).
    let slot_map = build_slot_map(plan, tooling_map);
    let allowed_slots: Vec<ToolSlot> = if !plan.tools_used.is_empty() {
        plan.tools_used
            .iter()
            .filter_map(|tname| slot_map.get(tname).copied())
            .collect()
    } else {
        slot_map.values().copied().collect()
    };
    let expected_stations: BTreeSet<usize> = allowed_slots.iter().map(|s| s.tool_number).collect();

    // Independent controller modal state
    let mut spindle_on = false;
    let mut active_feed_mode: Option<FeedMode> = None;
    let mut in_g91 = false;
    let mut motion_mode: Option<i32> = None;
    let mut saw_m30 = false;
    let mut saw_m02 = false;
    let mut reported_unbalanced_g91_at_end = false;
    let mut replayed_moves = 0usize;

    for (idx0, raw) in lines.iter().enumerate() {
        let line_no = idx0 + 1;

        let siemens_pre = if is_siemens {
            let p = preprocess_siemens_line(raw);
            if p.unclosed_axis_paren {
                push_error(
                    &mut issues,
                    "CNC-GC01",
                    "tool_setup_siemens_parentheses",
                    line_no,
                    "Unclosed parenthesis in Siemens IC(...)/AC(...) axis expression.",
                    Some("Close every Siemens IC(...) expression with a matching ')'."),
                );
            }
            if let Some(ref bad) = p.invalid_axis_number {
                push_error(
                    &mut issues,
                    "CNC-GC01",
                    "gcode_syntax_error",
                    line_no,
                    format!("Invalid numeric value inside Siemens axis expression '{bad}'."),
                    None,
                );
            }
            if p.stray_paren_in_code {
                push_error(
                    &mut issues,
                    "CNC-GC01",
                    "tool_setup_siemens_parentheses",
                    line_no,
                    "Stray parenthesis '(' / ')' is forbidden in Siemens SINUMERIK NC blocks; use ';' for comments.",
                    Some("Remove parentheses from Siemens blocks and comments; use ';' comments only."),
                );
            }
            Some(p)
        } else {
            None
        };

        let parse_target = siemens_pre
            .as_ref()
            .map(|p| p.sanitized_line.as_str())
            .unwrap_or(raw);

        let pl = parse_gcode_line_with_syntax(
            line_no,
            parse_target,
            TOOL_SETUP_PROGRAM_KEY,
            None,
            syntax,
            &mut issues,
        );

        // Invariant 8a: Zero parenthetical comments on Siemens (`Siemens840d`).
        if is_siemens && pl.has_paren_comment {
            push_error(
                &mut issues,
                "CNC-GC01",
                "tool_setup_siemens_parentheses",
                line_no,
                "Parentheses '(' / ')' are forbidden in Siemens SINUMERIK Tool Setup programs; use ';' comments only.",
                Some("Replace '(...)' comments with semicolon '; ...' comments."),
            );
        }

        // Invariant 1: Zero G96 / G961 (CSS) anywhere in the setup program.
        if pl.has_g(96) || pl.has_g(961) {
            push_error(
                &mut issues,
                "CNC-GC02",
                "tool_setup_forbidden_g96_css",
                line_no,
                "Constant surface speed (G96) is forbidden in a Tool Setup program; use fixed RPM (G97) only.",
                Some("Replace G96 with fixed conservative spindle speed G97 S<=1200."),
            );
        }

        // Invariant 10: No G28 W0. on Mazak Integrex Mill-Turn.
        if is_mazak_millturn && pl.has_g(28) && pl.w.is_some() {
            push_error(
                &mut issues,
                "CNC-GC02",
                "tool_setup_mazak_g28_w0",
                line_no,
                "G28 W0. is forbidden on Mazak Integrex Mill-Turn (W is the sub-spindle axis on Mazak EIA, not incremental Z).",
                Some("Use G91 G28 X0. Z0. followed by G90 to retract the tool spindle safely."),
            );
        }

        // Invariant 6: Conservative RPM ceiling on every S word and Siemens LIMS=.
        if let Some(sv) = pl.s {
            if sv > max_allowed_rpm + 1e-6 {
                push_error(
                    &mut issues,
                    "CNC-GC02",
                    "tool_setup_rpm_exceeds_ceiling",
                    line_no,
                    format!(
                        "Programmed spindle speed S{sv:.0} exceeds Tool Setup safety ceiling ({max_allowed_rpm:.0} RPM; limit min(1200, machine max {machine_max_rpm:.0}))."
                    ),
                    Some("Clamp all Tool Setup spindle speeds and G50/LIMS limits to <= 1200 RPM and <= machine max_spindle_rpm."),
                );
            }
        }
        if let Some(lv) = pl.lims {
            if lv > max_allowed_rpm + 1e-6 {
                push_error(
                    &mut issues,
                    "CNC-GC02",
                    "tool_setup_rpm_exceeds_ceiling",
                    line_no,
                    format!(
                        "Programmed Siemens LIMS={lv:.0} exceeds Tool Setup safety ceiling ({max_allowed_rpm:.0} RPM; limit min(1200, machine max {machine_max_rpm:.0}))."
                    ),
                    Some("Clamp Siemens LIMS= in Tool Setup programs to <= 1200 RPM and <= machine max_spindle_rpm."),
                );
            }
        }

        // Apply modal G-code updates for this block before evaluating motion/interlock rules.
        let mut line_has_g91 = false;
        let mut line_explicit_motion: Option<i32> = None;
        for &g in &pl.g_codes {
            match g {
                0 | 1 | 2 | 3 => {
                    motion_mode = Some(g);
                    line_explicit_motion = Some(g);
                }
                90 => in_g91 = false,
                91 => {
                    in_g91 = true;
                    line_has_g91 = true;
                }
                94 => active_feed_mode = Some(FeedMode::PerMin),
                95 => active_feed_mode = Some(FeedMode::PerRev),
                98 if !is_siemens && !is_okuma && is_lathe_like => {
                    active_feed_mode = Some(FeedMode::PerMin);
                }
                99 if !is_siemens && !is_okuma && is_lathe_like => {
                    active_feed_mode = Some(FeedMode::PerRev);
                }
                _ => {}
            }
        }

        // Apply spindle stop before M00/tool-change checks if M05 appears on this block without M03/M04.
        let starts_spindle = pl.has_m(3) || pl.has_m(4);
        let stops_spindle = pl.has_m(5);
        if stops_spindle && !starts_spindle {
            spindle_on = false;
        }

        // Detect safe-home retract commands on this line.
        let has_supa = is_siemens && pl.has_siemens_keyword("SUPA");
        let has_g53 = pl.has_g(53);
        let has_g28 = pl.has_g(28);
        let has_g30 = pl.has_g(30);
        let okuma_home = is_valid_okuma_safe_home(
            machine,
            is_lathe_like,
            in_g91,
            spindle_on,
            pl.x,
            pl.z,
            pl.u,
            pl.w,
            stock_dia,
        );

        let is_g53_motion = has_g53 && (pl.has_g(0) || pl.has_axis_word());
        let is_safe_home_retract = has_supa
            || is_g53_motion
            || has_g28
            || has_g30
            || (motion_mode == Some(0) && okuma_home);

        // Invariant 7 (part A): Balanced G91/G90 across safe-home retracts.
        // `G91 G28 Z0.` / `G91 G28 X0. Z0.` sets G91 on the same block and must be followed by `G90`.
        // Any other safe-home retract (`G53`, `SUPA`, `G30`, `G28 U0.`/`W0.`, Okuma `G00 X.. Z..`)
        // must never execute while modal G91 is active.
        if is_safe_home_retract && in_g91 && !(has_g28 && line_has_g91) {
            push_error(
                &mut issues,
                "CNC-GC02",
                "tool_setup_unbalanced_g91",
                line_no,
                "Modal G91 (incremental mode) is still active at safe-home retract; restore G90 before retracting to machine home.",
                Some("Emit G90 immediately after incremental G91 moves before any safe-home retract."),
            );
        }

        // Check axis words on this line (including Siemens IC(...) / AC(...)).
        let siemens_has_ic = siemens_pre.as_ref().is_some_and(|p| !p.ic_axes.is_empty());
        let siemens_has_ac = siemens_pre.as_ref().is_some_and(|p| !p.ac_axes.is_empty());
        let has_any_axis = pl.has_axis_word() || siemens_has_ic || siemens_has_ac;

        // Invariant 2: Zero G00 workpiece rapids.
        if !is_safe_home_retract {
            let explicit_g00 = line_explicit_motion == Some(0);
            let modal_g00_move = motion_mode == Some(0) && has_any_axis;
            if explicit_g00 || modal_g00_move {
                push_error(
                    &mut issues,
                    "CNC-GC02",
                    "tool_setup_forbidden_g00_rapid",
                    line_no,
                    "Workpiece rapid move (G00) is forbidden in a Tool Setup program; only machine-home retracts (G28/G30/G53/SUPA or Okuma safe home) are permitted.",
                    Some("Remove G00 workpiece positioning; operators jog manually in JOG/MPG mode and auto-skim uses incremental G01 only."),
                );
            }
        }

        // Replayed move accounting for motion blocks and tool-setter cycles.
        let is_g01_move = !is_safe_home_retract
            && (line_explicit_motion == Some(1) || (motion_mode == Some(1) && has_any_axis));
        if is_safe_home_retract
            || is_g01_move
            || (motion_mode == Some(0) && has_any_axis)
            || pl.cycle_call.is_some()
            || pl.okuma_call.is_some()
            || pl.has_g(65)
        {
            replayed_moves += 1;
        }

        // Invariant 3 & Invariant 5: G01 incremental-only + feed-mode interlock.
        if is_g01_move && has_any_axis {
            // Invariant 3: Zero absolute X/Y/Z G01 moves.
            let mut abs_axes: Vec<char> = Vec::new();
            if let Some(ref sp) = siemens_pre {
                for &ax in &sp.ac_axes {
                    abs_axes.push(ax);
                }
            }
            if !in_g91 {
                if pl.x.is_some() {
                    abs_axes.push('X');
                }
                if pl.y.is_some() {
                    abs_axes.push('Y');
                }
                if pl.z.is_some() {
                    abs_axes.push('Z');
                }
            }
            if !abs_axes.is_empty() {
                let axes_str: String = abs_axes
                    .iter()
                    .map(|c| c.to_string())
                    .collect::<Vec<_>>()
                    .join("/");
                push_error(
                    &mut issues,
                    "CNC-GC02",
                    "tool_setup_absolute_g01_move",
                    line_no,
                    format!(
                        "Absolute G01 move on axis {axes_str} is forbidden in a Tool Setup program; all G01 moves must use incremental U/W, Siemens IC(...), or be bracketed inside G91..G90."
                    ),
                    Some("Convert absolute X/Z G01 moves to incremental U/W (ISO), X=IC(..)/Z=IC(..) (Siemens), or G91..G90 (Okuma)."),
                );
            }

            // Invariant 5: Feed mode interlock (G98/G94 when spindle off; G99/G95 when spindle on).
            // Note: If M03/M04 is on this same block, treat spindle as ON for this move.
            let effective_spindle_on = spindle_on || starts_spindle;
            if effective_spindle_on {
                if active_feed_mode != Some(FeedMode::PerRev) {
                    push_error(
                        &mut issues,
                        "CNC-GC02",
                        "tool_setup_feed_mode_spindle_on",
                        line_no,
                        "Spindle-on G01 skim cut requires feed-per-revolution mode (G99/G95) to be active.",
                        Some("Emit G99 (ISO/Fanuc/Syntec/Haas) or G95 (Siemens/Okuma) before spindle-on G01 cutting moves."),
                    );
                }
            } else if active_feed_mode != Some(FeedMode::PerMin) {
                push_error(
                    &mut issues,
                    "CNC-GC02",
                    "tool_setup_feed_mode_spindle_off",
                    line_no,
                    "Spindle-off G01 move requires feed-per-minute mode (G98/G94); feed-per-revolution (G99/G95) stalls with spindle stopped.",
                    Some("Emit G98 (ISO/Fanuc/Syntec/Haas) or G94 (Siemens/Okuma) before every spindle-off G01 move."),
                );
            }
        }

        // Invariant 4a & Invariant 7 (part B): Checks at M00 operator pause.
        if pl.has_m(0) {
            if spindle_on || starts_spindle {
                push_error(
                    &mut issues,
                    "CNC-GC02",
                    "tool_setup_spindle_on_at_m00",
                    line_no,
                    "Spindle is still running at M00 operator pause; emit M05 before every M00.",
                    Some("Always stop the spindle with M05 before commanding M00."),
                );
            }
            if in_g91 {
                push_error(
                    &mut issues,
                    "CNC-GC02",
                    "tool_setup_unbalanced_g91",
                    line_no,
                    "Modal G91 (incremental mode) is still active at M00 pause; restore G90 before M00.",
                    Some("Emit G90 immediately after G91 incremental moves before any M00 pause."),
                );
            }
        }

        // Invariant 4b, 7 (part C), and 9: Tool change / turret index checks & ToolSlot parity.
        let is_macro_call = pl.has_g(65);
        let is_tool_change = (!is_macro_call && pl.t.is_some()) || pl.has_m(6) || pl.has_g(100);
        if is_tool_change {
            if spindle_on || starts_spindle {
                push_error(
                    &mut issues,
                    "CNC-GC02",
                    "tool_setup_spindle_on_at_tool_change",
                    line_no,
                    "Spindle is still running at tool change/index; emit M05 before indexing or changing tools.",
                    Some("Stop the spindle with M05 and retract to machine home before every tool call."),
                );
            }
            if in_g91 {
                push_error(
                    &mut issues,
                    "CNC-GC02",
                    "tool_setup_unbalanced_g91",
                    line_no,
                    "Modal G91 (incremental mode) is still active at tool change; restore G90 after G91 G28 retract.",
                    Some("Emit G90 immediately after G91 G28 Z0. / G91 G28 X0. Z0. before selecting the tool."),
                );
            }
        }

        // Invariant 9: Tool slot parity (covers Txxoo, Okuma T00xx00/Tttxxoo, Siemens Txx, Mill Txx M06,
        // Brother G100 Txx, and probe macro G65 P9858 Txx Hxx).
        if let Some(t_raw) = pl.t {
            let direct_station = !is_lathe_like
                || is_siemens
                || pl.has_m(6)
                || pl.has_g(100)
                || is_macro_call;

            let (station, offset_to_check): (usize, Option<usize>) = if direct_station {
                let st = t_raw.max(0) as usize;
                let off = if is_macro_call {
                    pl.h.map(|h| h.max(0) as usize)
                } else {
                    None
                };
                (st, off)
            } else {
                let (st, off) = decode_lathe_tool_word(t_raw);
                (st, if off == 0 { None } else { Some(off) })
            };

            let matched = if t_raw <= 0 || station == 0 {
                false
            } else if let Some(off) = offset_to_check {
                allowed_slots.iter().any(|s| {
                    s.tool_number == station && (s.h_offset() == off || s.d_offset() == off)
                })
            } else {
                allowed_slots.iter().any(|s| s.tool_number == station)
            };

            if !matched {
                let exp_list: String = if expected_stations.is_empty() {
                    "none".to_string()
                } else {
                    expected_stations
                        .iter()
                        .map(|n| format!("T{n:02}"))
                        .collect::<Vec<_>>()
                        .join(", ")
                };
                let off_desc = match offset_to_check {
                    Some(off) => format!(", offset {off:02}"),
                    None => String::new(),
                };
                push_error(
                    &mut issues,
                    "CNC-GC02",
                    "tool_setup_tool_slot_mismatch",
                    line_no,
                    format!(
                        "Tool call T{t_raw} (station T{station:02}{off_desc}) does not match any resolved ToolSlot in the production program (expected: {exp_list})."
                    ),
                    Some("Ensure every Tool Setup tool call matches its exact resolved production station/pocket and offset."),
                );
            }
        }

        // Update spindle-on state after M00/tool-change checks if M03/M04 appeared on this block.
        if starts_spindle {
            spindle_on = true;
        }

        // Program end tracking (M30 / M02) + end-of-program modal safety checks.
        if pl.has_m(30) || pl.has_m(2) {
            if pl.has_m(30) {
                saw_m30 = true;
            }
            if pl.has_m(2) {
                saw_m02 = true;
            }
            if spindle_on {
                push_error(
                    &mut issues,
                    "CNC-GC02",
                    "tool_setup_spindle_on_at_program_end",
                    line_no,
                    "Spindle is still running at program end (M30/M02); emit M05 before ending the Tool Setup program.",
                    Some("Always emit M05 and retract to safe home before M30/M02."),
                );
            }
            if in_g91 {
                reported_unbalanced_g91_at_end = true;
                push_error(
                    &mut issues,
                    "CNC-GC02",
                    "tool_setup_unbalanced_g91",
                    line_no,
                    "Modal G91 (incremental mode) is still active at program end (M30/M02); restore G90 before ending the program.",
                    Some("Always restore G90 before M30/M02 so the controller is never left in incremental mode."),
                );
            }
        }
    }

    // Invariant 7 (EOF fallback): Modal G91 left uncancelled at EOF without M30/M02.
    if in_g91 && !reported_unbalanced_g91_at_end {
        push_error(
            &mut issues,
            "CNC-GC02",
            "tool_setup_unbalanced_g91",
            lines.len().max(1),
            "Modal G91 (incremental mode) was never cancelled with G90 before end of Tool Setup program.",
            Some("Restore G90 after every G91 block before ending the program."),
        );
    }

    // Invariant 8b: Valid program end (M30 or M02) on all dialects.
    if !saw_m30 && !saw_m02 {
        push_error(
            &mut issues,
            "CNC-GC01",
            "tool_setup_missing_program_end",
            lines.len().max(1),
            "Tool Setup program is missing a valid program end (M30 or M02).",
            Some("Terminate every Tool Setup program with M30 (ISO/Siemens) or M02 (Okuma)."),
        );
    }

    super::append_controller_compliance_issues(
        gcode,
        dialect,
        TOOL_SETUP_PROGRAM_KEY,
        None,
        &mut issues,
    );

    let error_count = issues
        .iter()
        .filter(|i| i.severity == Severity::Error)
        .count();

    let summary = GcodeProgramSummary {
        program_key: TOOL_SETUP_PROGRAM_KEY.to_string(),
        kind: TOOL_SETUP_PROGRAM_KEY.to_string(),
        setup_index: None,
        ok: error_count == 0,
        total_lines: lines.len(),
        replayed_moves,
        modal_errors: error_count,
        equivalence_errors: 0,
        sim_collisions: 0,
        part_gouges: 0,
        max_deviation_mm: 0.0,
        plan_cutting_segments: 0,
        gcode_cutting_segments: 0,
        matched: error_count == 0,
    };

    (summary, issues)
}
