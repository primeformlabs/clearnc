//! 3-Axis Milling Post-Processor + exact step-to-G-code SourceMap.
//! Supports Mitsubishi M80, FANUC ISO, Mazak EIA, Haas NGC (with M88/M89 spindle-interlock
//! tracking and G53/G28 safe home), Syntec 21MA, native Siemens SINUMERIK 828D/840D sl
//! (`G71`, `;` comments, `SUPA G00 Z0. D0`, `T.. M6` + `D1`, `CYCLE832`, `MCALL CYCLE81/83/84`),
//! Brother Speedio CNC-C00/D00 (`M06 T..`, `M298`/`M299`, `G77` I-pitch rigid tap with no F/M29),
//! and Okuma OSP-P300M/P500 (`$*.MIN%`, `G15 H`, `G56 H`/`G53`, `G30 P1`, `G131`/`G130`, `G71 Z`+`G284`, `M02`).

use std::collections::{BTreeMap, HashMap};

use crate::gcode_sanitize::{
    format_comment_line as sanitize_format_comment_line,
    format_inline_comment as sanitize_format_inline_comment, sanitize_comment_body,
    sanitize_lines_in_place, truncate_comment_body, wrap_comment_lines_with_indent,
    wrap_comment_lines_with_options,
};
use crate::machines::{ControllerDialect, RigidTapStyle, SafeHomeStyle};
use crate::motion::{
    tooling_map_from_pockets, Mill3PostOptions, MotionPlan, Move, SoftJawSpec, SourceMap, ToolSlot,
    ToolingMap, TraceEntry,
};

fn fmt_num(v: f64) -> String {
    let raw = format!("{v:.3}");
    let trimmed = raw.trim_end_matches('0');
    if trimmed.is_empty() || trimmed == "0." || trimmed == "-0." {
        "0.".into()
    } else {
        trimmed.to_string()
    }
}

fn comment_dialect(is_siemens: bool) -> ControllerDialect {
    if is_siemens {
        ControllerDialect::Siemens840d
    } else {
        ControllerDialect::MitsubishiM80
    }
}

fn comment(text: &str) -> String {
    let clean = sanitize_comment_body(text, ControllerDialect::MitsubishiM80);
    if clean.is_empty() {
        "CLEARNC".into()
    } else {
        truncate_comment_body(&clean, 70)
    }
}

fn sanitize_siemens_prog_name(text: &str) -> String {
    let mut out = String::new();
    let mut last_us = false;
    for ch in text.to_ascii_uppercase().chars() {
        if ch.is_ascii_alphanumeric() {
            out.push(ch);
            last_us = false;
        } else if !last_us && !out.is_empty() {
            out.push('_');
            last_us = true;
        }
        if out.len() >= 24 {
            break;
        }
    }
    let trimmed = out.trim_matches('_');
    if trimmed.is_empty() { "CLEARNC".into() } else { trimmed.to_string() }
}

fn fmt_ref_comment_line(is_siemens: bool, text: &str) -> String {
    sanitize_format_comment_line(text, comment_dialect(is_siemens))
}

fn fmt_ref_inline_comment(is_siemens: bool, code: &str, text: &str) -> String {
    sanitize_format_inline_comment(code, text, comment_dialect(is_siemens))
}

fn emit_datum_note_lines(lines: &mut Vec<String>, is_siemens: bool, note: &str) {
    let dialect = comment_dialect(is_siemens);
    if note.starts_with("ROUGH VISUAL")
        || note.starts_with("2-EDGE CORNER")
        || note.starts_with("EDGE DATUM")
        || note.starts_with("MULTI-VISE")
    {
        lines.extend(wrap_comment_lines_with_indent(note, dialect, "  "));
    } else {
        let wrapped = wrap_comment_lines_with_indent(note, dialect, "  ");
        if wrapped.is_empty() {
            lines.push(fmt_comment_line(is_siemens, note));
        } else {
            lines.extend(wrapped);
        }
    }
}

fn fmt_comment_line(is_siemens: bool, text: &str) -> String {
    sanitize_format_comment_line(text, comment_dialect(is_siemens))
}

fn fmt_inline_comment(is_siemens: bool, code: &str, text: &str) -> String {
    sanitize_format_inline_comment(code, text, comment_dialect(is_siemens))
}

/// Format an operator checklist item into 1..N word-wrapped controller comment lines,
/// each strictly `<= ControllerGcodeLimits::for_dialect(dialect).max_comment_line_len`.
fn fmt_wrapped_checklist_lines(is_siemens: bool, text: &str, max_len: usize) -> Vec<String> {
    wrap_comment_lines_with_options(text, comment_dialect(is_siemens), "  ", Some(max_len))
}

pub(crate) fn emit_mill_tool_referencing_summary(
    lines: &mut Vec<String>,
    setup: &crate::motion::SetupMotion,
    slot_map: &HashMap<String, ToolSlot>,
    is_siemens: bool,
) {
    let has_ref = setup
        .moves
        .iter()
        .any(|m| m.kind == "tool_change" && m.meta["ref_summary"].as_bool() == Some(true));
    if !has_ref {
        return;
    }
    let mut seen: Vec<String> = Vec::new();
    for mv in &setup.moves {
        if mv.kind != "tool_change" || mv.meta["already_done"].as_bool() == Some(true) {
            continue;
        }
        let Some(tn) = mv.tool_name.as_deref() else {
            continue;
        };
        if seen.iter().any(|s| s == tn) {
            continue;
        }
        seen.push(tn.to_string());
        let slot = slot_map.get(tn).copied().unwrap_or_else(|| ToolSlot::simple(1));
        let pk = slot.tool_number;
        let h_num = slot.h_offset();
        let d_num = slot.d_offset();
        let reg = if is_siemens {
            format!("T{pk} D1")
        } else {
            format!("T{pk:02} H{h_num:02} D{d_num:02}")
        };
        let mut parts: Vec<String> = Vec::new();
        let lref = mv.meta["length_ref"].as_str().unwrap_or("tip");
        if lref == "ball_center" {
            parts.push("LENGTH REF: BALL CENTER +R".into());
            parts.push("TOUCH OFF AT BALL CENTER +R".into());
        } else {
            parts.push("LENGTH REF: TIP".into());
        }
        if let Some(gl) = mv.meta["gauge_len_mm"].as_f64() {
            if gl > 0.0 {
                parts.push(format!("GAUGE LEN: {gl:.1}MM"));
            }
        }
        if let Some(dref) = mv.meta["depth_ref"].as_str() {
            let lbl = if dref == "full_dia" { "FULL DIA DEPTH" } else { "TIP DEPTH" };
            parts.push(format!("DEPTH REF: {lbl}"));
        }
        let cm = mv.meta["comp_mode"].as_str().unwrap_or("cam");
        let crc = mv.meta["crc"].as_str().unwrap_or("G41");
        let dia = mv.meta["dia_mm"].as_f64().unwrap_or(0.0);
        let ttype = mv.meta["tool_type"].as_str().unwrap_or("");
        if matches!(
            ttype,
            "flat_end_mill"
                | "ball_end_mill"
                | "bull_nose_end_mill"
                | "chamfer_mill"
                | "engraver"
                | "t_slot_cutter"
                | "keyseat_cutter"
                | "face_mill"
                | "thread_mill"
        ) || cm != "cam"
        {
            let comp_lbl = match cm {
                "wear" => {
                    if is_siemens {
                        format!("WEAR {crc}: START D WEAR=0.000")
                    } else {
                        format!("WEAR {crc} D{d_num:02}: START D=0.000")
                    }
                }
                "controller" => {
                    let r = dia * 0.5;
                    if is_siemens {
                        format!("CTRL {crc}: SET R={r:.2}")
                    } else {
                        format!("CTRL {crc} D{d_num:02}: SET R={r:.2}")
                    }
                }
                _ => "CAM G40".into(),
            };
            parts.push(comp_lbl);
        }
        // Pack `/`-delimited referencing clauses cleanly onto lines <= controller limit
        // without truncating critical operator warnings (e.g. SET R=..., TOUCH OFF AT BALL CENTER).
        let dialect = comment_dialect(is_siemens);
        let max_inner = crate::gcode_sanitize::ControllerGcodeLimits::for_dialect(dialect)
            .max_comment_line_len
            .saturating_sub(2);
        let prefix = format!("REF {reg} {}: ", tn.to_ascii_uppercase());
        let mut cur = prefix;
        let mut first_part = true;
        for part in &parts {
            let clean_part = sanitize_comment_body(part, dialect);
            if clean_part.is_empty() {
                continue;
            }
            let sep = if first_part { "" } else { " / " };
            if cur.len() + sep.len() + clean_part.len() <= max_inner {
                cur.push_str(sep);
                cur.push_str(&clean_part);
                first_part = false;
            } else {
                if !first_part {
                    lines.push(fmt_ref_comment_line(is_siemens, &cur));
                    cur = format!("  {clean_part}");
                } else {
                    lines.extend(wrap_comment_lines_with_indent(
                        &format!("{cur}{clean_part}"),
                        dialect,
                        "  ",
                    ));
                    cur.clear();
                }
                first_part = false;
            }
        }
        if !cur.trim().is_empty() {
            lines.extend(wrap_comment_lines_with_indent(&cur, dialect, "  "));
        }
    }
}

fn emit_safe_home(lines: &mut Vec<String>, style: SafeHomeStyle, cancel_siemens_d0: bool) {
    match style {
        SafeHomeStyle::G91G28Z0 => {
            lines.push("G91 G28 Z0.".into());
            lines.push("G90".into());
        }
        SafeHomeStyle::HaasG53Z0 => {
            lines.push("G53 G00 Z0.".into());
        }
        SafeHomeStyle::SiemensSupaZ0 => {
            if cancel_siemens_d0 {
                lines.push("SUPA G00 Z0. D0".into());
            } else {
                lines.push("SUPA G00 Z0.".into());
            }
        }
        SafeHomeStyle::OkumaG30P1 => {
            lines.push("G30 P1".into());
        }
        SafeHomeStyle::HeidenhainM91 => {
            lines.push("L Z+0 R0 FMAX M91".into());
        }
    }
}

/// Build a canonical ISO canned drill/peck cycle signature for grouping consecutive holes
/// (e.g. `apply bolt_circle`) into a single modal `G98`/`G99 G81/G82/G83 ... G80` block.
fn build_iso_drill_cycle_sig(
    mv: &Move,
    is_okuma: bool,
    dialect: ControllerDialect,
) -> Option<String> {
    let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(2.0);
    let retract_z = mv.meta["retract_z_mm"].as_f64().unwrap_or(r_plane);
    let use_g99 = mv.meta["return_plane"].as_str() == Some("G99");
    let ret_code = if use_g99 { "G99" } else { "G98" };
    let z_bot = mv.z?;
    let f = mv.feed.unwrap_or(300.0);
    match mv.kind.as_str() {
        "cycle_drill" => {
            let dwell = mv.meta["dwell_seconds"].as_f64().filter(|&d| d > 0.0);
            let p = dwell
                .map(|d| format_cycle_dwell_p(dialect, d))
                .unwrap_or_default();
            Some(format!(
                "{}:{ret_code}:G81:Z{}:R{}:RET{}:P{p}:F{}",
                if is_okuma { "OK" } else { "ISO" },
                fmt_num(z_bot),
                fmt_num(r_plane),
                fmt_num(retract_z),
                fmt_num(f)
            ))
        }
        "cycle_peck" => {
            let peck = mv.meta["peck_mm"].as_f64().unwrap_or(3.0).max(0.5);
            let peck_gcode = crate::cycle_opt::peck_mode_from_move(mv).iso_gcode();
            Some(format!(
                "{}:{ret_code}:{peck_gcode}:Z{}:R{}:RET{}:Q{}:F{}",
                if is_okuma { "OK" } else { "ISO" },
                fmt_num(z_bot),
                fmt_num(r_plane),
                fmt_num(retract_z),
                fmt_num(peck),
                fmt_num(f)
            ))
        }
        _ => None,
    }
}

fn format_cycle_dwell_p(dialect: ControllerDialect, seconds: f64) -> String {
    match dialect {
        ControllerDialect::HaasNgc | ControllerDialect::OkumaOsp => {
            format!("P{}", fmt_num(seconds))
        }
        _ => {
            let ms = (seconds * 1000.0).round() as i64;
            format!("P{ms}")
        }
    }
}

/// Build a native Siemens SINUMERIK `MCALL CYCLE81/83/84(...)` line + optional required feedrate + R-plane.
fn build_siemens_mcall(mv: &Move, active_rpm: i64) -> Option<(String, Option<f64>, f64)> {
    siemens_drill_cycle(mv, mv.z.unwrap_or(-10.0), active_rpm)
        .map(|(call, feed, r_plane)| (format!("MCALL {call}"), feed, r_plane))
}

/// Native Siemens SINUMERIK `CYCLE81/83/84(...)` call for a hole cycle move bottoming at `z_bot`,
/// with its optional required feedrate and R-plane. The 5-axis post calls it in the tilted plane.
pub(crate) fn siemens_drill_cycle(
    mv: &Move,
    z_bot: f64,
    active_rpm: i64,
) -> Option<(String, Option<f64>, f64)> {
    let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(2.0);
    let rtp = if mv.meta["next_hop_obstructed"].as_bool() == Some(true) {
        mv.meta["retract_z_mm"]
            .as_f64()
            .unwrap_or(r_plane)
            .max(r_plane)
    } else {
        r_plane
    };
    let z_top = mv.meta["depth_mm"]
        .as_f64()
        .map(|d| z_bot + d)
        .unwrap_or(0.0);
    let sdis = (r_plane - z_top).max(0.5);

    match mv.kind.as_str() {
        "cycle_drill" => {
            let f = mv.feed.unwrap_or(300.0);
            let cmd = format!(
                "CYCLE81({}, {}, {}, {}, )",
                fmt_num(rtp),
                fmt_num(z_top),
                fmt_num(sdis),
                fmt_num(z_bot),
            );
            Some((cmd, Some(f), rtp))
        }
        "cycle_peck" => {
            let f = mv.feed.unwrap_or(300.0);
            let peck = mv.meta["peck_mm"].as_f64().unwrap_or(3.0).max(0.5);
            let vari = crate::cycle_opt::peck_mode_from_move(mv).siemens_cycle83_vari();
            let cmd = format!(
                "CYCLE83({}, {}, {}, {}, , , {}, 0., 0., 0., 1., {vari})",
                fmt_num(rtp),
                fmt_num(z_top),
                fmt_num(sdis),
                fmt_num(z_bot),
                fmt_num(peck),
            );
            Some((cmd, Some(f), rtp))
        }
        "cycle_tap" => {
            let rpm = mv.spindle_rpm.map(|r| r.round() as i64).unwrap_or(active_rpm);
            let pitch = mv.meta["pitch_mm"]
                .as_f64()
                .unwrap_or_else(|| mv.feed.unwrap_or(rpm as f64) / (rpm.max(1) as f64));
            let cmd = format!(
                "CYCLE84({}, {}, {}, {}, , 0., 3, , {}, 0., {rpm}., {rpm}.)",
                fmt_num(rtp),
                fmt_num(z_top),
                fmt_num(sdis),
                fmt_num(z_bot),
                fmt_num(pitch),
            );
            Some((cmd, None, rtp))
        }
        _ => None,
    }
}

/// ISO modal state tracker per setup for shop-floor-grade G-code output.
#[derive(Default)]
struct Mill3ModalState {
    g_mode: Option<u8>,
    x: Option<String>,
    y: Option<String>,
    z: Option<String>,
    f: Option<String>,
}

impl Mill3ModalState {
    fn reset(&mut self) {
        *self = Self::default();
    }
}

fn okuma_wcs_from_iso(wo: &str) -> String {
    crate::datum_frame::okuma_wcs_from_iso(wo)
}

fn fmt_prove_z_check_comment(is_siemens: bool, z_target_mm: f64) -> String {
    let msg = format!(
        "PROVE CHECK: Z-APPROACH TO Z{:+.3} - VERIFY DTG, 25PCT RAPID",
        z_target_mm
    );
    if is_siemens {
        format!("; {msg}")
    } else {
        format!("({msg})")
    }
}

fn fmt_prove_banner_line(is_siemens: bool) -> String {
    const BANNER: &str =
        "FIRST-ARTICLE PROVING MODE: M01 ACTIVE, CHECK DTG BEFORE Z APPROACH";
    if is_siemens {
        format!("; {BANNER}")
    } else {
        format!("({BANNER})")
    }
}

#[allow(clippy::too_many_arguments)]
fn emit_safe_restart_header(
    lines: &mut Vec<String>,
    n_block: &mut u32,
    step_index: usize,
    step_title: &str,
    stage_boundary: bool,
    tool_name: &str,
    slot: ToolSlot,
    tool_already_loaded: bool,
    current_work_offset: &str,
    g52_shift: Option<[f64; 3]>,
    cancels_g52: bool,
    include_g49_cancel: bool,
    is_siemens: bool,
    is_okuma: bool,
    is_brother: bool,
    safe_home_style: SafeHomeStyle,
) {
    let n = *n_block;
    *n_block += 100;

    let stage_tag = if stage_boundary {
        "STAGE BOUNDARY - "
    } else {
        ""
    };
    let step_lbl_raw = if step_index > 0 {
        format!("STEP {step_index} {}", comment(step_title))
    } else if !step_title.trim().is_empty() {
        comment(step_title)
    } else {
        "RESUME".to_string()
    };
    let step_lbl: String = if step_lbl_raw.len() > 48 {
        step_lbl_raw[..48].trim_end().to_string()
    } else {
        step_lbl_raw
    };
    let tool_lbl = if is_siemens {
        format!("T{} {}", slot.tool_number, comment(tool_name))
    } else {
        format!("T{:02} {}", slot.tool_number, comment(tool_name))
    };
    let loaded_lbl = if tool_already_loaded {
        " - IN SPINDLE"
    } else {
        ""
    };
    lines.push(fmt_ref_comment_line(
        is_siemens,
        &format!("SAFE RESTART N{n} - {stage_tag}{step_lbl} - TOOL {tool_lbl}{loaded_lbl}"),
    ));

    if is_siemens {
        lines.push(format!("N{n} G17 G40 G90 G71 G94 G64"));
        lines.push(current_work_offset.to_string());
        lines.push("M05".into());
        emit_safe_home(lines, safe_home_style, true);
    } else if is_okuma {
        lines.push(format!("N{n} G17 G40 G80 G90 G94"));
        lines.push(okuma_wcs_from_iso(current_work_offset));
        lines.push("G53".into());
        lines.push("M05".into());
        emit_safe_home(lines, safe_home_style, true);
    } else if is_brother {
        if include_g49_cancel {
            lines.push(format!("N{n} G00 G17 G21 G40 G49 G80 G90 G94"));
        } else {
            lines.push(format!("N{n} G00 G17 G21 G40 G80 G90 G94"));
        }
        if cancels_g52 && g52_shift.is_none() {
            lines.push("G52 X0. Y0. Z0.".into());
        }
        lines.push(current_work_offset.to_string());
        if let Some([sx, sy, sz]) = g52_shift {
            lines.push(format!(
                "G52 X{} Y{} Z{}",
                fmt_num(sx),
                fmt_num(sy),
                fmt_num(sz)
            ));
        }
        lines.push("M05".into());
        emit_safe_home(lines, safe_home_style, true);
    } else {
        if include_g49_cancel {
            lines.push(format!("N{n} G17 G21 G40 G49 G80 G90 G94"));
        } else {
            lines.push(format!("N{n} G17 G21 G40 G80 G90 G94"));
        }
        if cancels_g52 && g52_shift.is_none() {
            lines.push("G52 X0. Y0. Z0.".into());
        }
        lines.push(current_work_offset.to_string());
        if let Some([sx, sy, sz]) = g52_shift {
            lines.push(format!(
                "G52 X{} Y{} Z{}",
                fmt_num(sx),
                fmt_num(sy),
                fmt_num(sz)
            ));
        }
        lines.push("M05".into());
        emit_safe_home(lines, safe_home_style, true);
    }
}

fn step_starts_with_tool_change(moves: &[Move], start_idx: usize) -> bool {
    let Some(first) = moves.get(start_idx) else {
        return false;
    };
    for m in &moves[start_idx..] {
        if m.meta["already_done"].as_bool() == Some(true) {
            continue;
        }
        if m.step_index != first.step_index || m.step_title != first.step_title {
            break;
        }
        if m.kind == "tool_change" {
            return true;
        }
        if matches!(
            m.kind.as_str(),
            "linear"
                | "arc_cw"
                | "arc_ccw"
                | "cycle_drill"
                | "cycle_peck"
                | "cycle_tap"
                | "probe"
                | "pause"
                | "inprocess_probe"
        ) {
            return false;
        }
    }
    false
}

fn step_has_cutting_moves(moves: &[Move], start_idx: usize) -> bool {
    let Some(first) = moves.get(start_idx) else {
        return false;
    };
    for m in &moves[start_idx..] {
        if m.meta["already_done"].as_bool() == Some(true) {
            continue;
        }
        if m.step_index != first.step_index || m.step_title != first.step_title {
            break;
        }
        if matches!(
            m.kind.as_str(),
            "linear" | "arc_cw" | "arc_ccw" | "cycle_drill" | "cycle_peck" | "cycle_tap"
        ) {
            return true;
        }
    }
    false
}

fn step_restart_lookahead(
    moves: &[Move],
    start_idx: usize,
    modal: &Mill3ModalState,
) -> (bool, bool, bool) {
    let Some(first) = moves.get(start_idx) else {
        return (false, false, false);
    };
    let mut has_emitted_z_rapid = false;
    let mut has_spindle = false;
    let mut has_coolant = false;
    for m in &moves[start_idx..] {
        if m.step_index != first.step_index || m.step_title != first.step_title {
            break;
        }
        match m.kind.as_str() {
            "tool_change" | "pause" | "probe" | "inprocess_probe" => break,
            "linear" | "arc_cw" | "arc_ccw" | "cycle_drill" | "cycle_peck" | "cycle_tap" => break,
            "spindle" => {
                if m.spindle_dir.as_deref() != Some("stop") && m.spindle_rpm.is_some() {
                    has_spindle = true;
                }
            }
            "coolant" => {
                if m.coolant.as_deref() != Some("off") {
                    has_coolant = true;
                }
            }
            "rapid" => {
                if let Some(z) = m.z {
                    let fz = fmt_num(z);
                    let x_chg = m.x.map(fmt_num).is_some_and(|s| modal.x.as_deref() != Some(s.as_str()));
                    let y_chg = m.y.map(fmt_num).is_some_and(|s| modal.y.as_deref() != Some(s.as_str()));
                    let z_chg = modal.z.as_deref() != Some(fz.as_str());
                    if x_chg || y_chg || z_chg {
                        has_emitted_z_rapid = true;
                    }
                }
            }
            _ => {}
        }
    }
    (has_emitted_z_rapid, has_spindle, has_coolant)
}

/// Legacy signature (backwards-compatible with ClearNC v1): maps tool name -> pocket (`H` and `D` default to `T`).
pub fn post_mill3(
    plan: &MotionPlan,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    program_number: u32,
) -> Result<(BTreeMap<String, String>, SourceMap), String> {
    let tmap = tooling_map.map(tooling_map_from_pockets);
    let opts = Mill3PostOptions {
        flip_arcs_on_neg_z: false,
        ..Default::default()
    };
    post_mill3_with_options(plan, controller, tmap.as_ref(), program_number, &opts)
}

/// Production v2 3-axis milling post-processor with decoupled `T`/`H`/`D`, `G52` shifts,
/// `G04` dwell, `-Z` arc flip, next-tool pre-staging, datum comments, and soft-jaw sub-programs,
/// routed through the 4-layer machine registry across all supported controller dialects.
pub fn post_mill3_with_options(
    plan: &MotionPlan,
    controller: &str,
    tooling_map: Option<&ToolingMap>,
    program_number: u32,
    opts: &Mill3PostOptions,
) -> Result<(BTreeMap<String, String>, SourceMap), String> {
    let machine = crate::machines::resolve_machine_for_flavor(controller, "mill_3axis")?;
    let is_siemens = machine.dialect == ControllerDialect::Siemens840d;
    let is_haas = machine.dialect == ControllerDialect::HaasNgc;
    let is_brother = machine.dialect == ControllerDialect::BrotherSpeedio;
    let is_okuma = machine.dialect == ControllerDialect::OkumaOsp;
    let emit_g52 = machine.options.emit_g52_reset;
    let machine_prestage = machine.options.prestage_next_tool;
    let prestage_next = machine_prestage || opts.prestage_next_tool;
    let tsc_on = machine.options.tsc_on_mcode.as_deref();
    let tsc_off = machine.options.tsc_off_mcode.as_deref();
    let air_on = machine.options.air_on_mcode.as_deref();
    let air_off = machine.options.air_off_mcode.as_deref();
    let rigid_tap_style = machine.options.rigid_tap_style;
    let emit_siemens_native = is_siemens && machine.options.emit_siemens_native_cycles;
    let emit_safe_restart = opts.safe_restart_blocks || opts.prove_mode;
    let emit_optional_stop = opts.optional_stop_on_tool_change || opts.prove_mode;
    let emit_tape_percent = machine.dialect.resolve_include_tape_percent(opts.include_tape_percent);
    let safe_home_style = if is_siemens {
        SafeHomeStyle::SiemensSupaZ0
    } else if is_okuma {
        SafeHomeStyle::OkumaG30P1
    } else {
        machine.options.safe_home_style
    };

    let slot_map: HashMap<String, ToolSlot> = plan.resolve_tool_slot_map(tooling_map);

    let mut setup_nc = BTreeMap::new();
    let mut entries = Vec::new();

    for setup in &plan.setups {
        let work_offset = opts
            .work_offsets
            .get(&setup.index)
            .cloned()
            .unwrap_or_else(|| setup.work_offset.clone());
        let g52_shift = opts
            .g52_shifts
            .get(&setup.index)
            .copied()
            .or(setup.g52_shift);
        let cancels_g52 = emit_g52 || (!is_siemens && !is_okuma && g52_shift.is_some());
        let flip_arcs = opts.flip_arcs_on_neg_z && setup.orientation.trim() == "-Z";

        let mut datum_notes: Vec<&str> = setup.datum_comments.iter().map(String::as_str).collect();
        if let Some(extra) = opts.datum_comments.get(&setup.index) {
            datum_notes.extend(extra.iter().map(String::as_str));
        }

        let mut lines: Vec<String> = Vec::new();
        if is_siemens {
            lines.push(format!(
                "%_N_{}_S{}_MPF",
                sanitize_siemens_prog_name(&plan.program_name),
                setup.index
            ));
            lines.push(format!(
                "; GENERATED BY CLEARNC V1 - CONTROLLER: {}",
                machine.header_label()
            ));
            lines.push(format!(
                "; SETUP {}: {} AXIS {}",
                setup.index,
                comment(&setup.title),
                setup.orientation
            ));
            if opts.prove_mode {
                lines.push(fmt_prove_banner_line(true));
            }
            for note in &datum_notes {
                emit_datum_note_lines(&mut lines, true, note);
            }
            emit_mill_tool_referencing_summary(&mut lines, setup, &slot_map, true);
            for hook in &machine.hooks.program_header_lines {
                lines.push(hook.clone());
            }
            lines.push("G17 G40 G90 G71 G94 G64".into());
            lines.push(work_offset.clone());
            if let Some([sx, sy, sz]) = g52_shift {
                lines.push(format!(
                    "TRANS X{} Y{} Z{} ; LOCAL WORK SHIFT",
                    fmt_num(sx),
                    fmt_num(sy),
                    fmt_num(sz)
                ));
            }
            lines.push("CYCLE832() ; ENSURE HSC SMOOTHING OFF".into());
        } else if is_okuma {
            lines.push(format!(
                "${}_S{}.MIN%",
                sanitize_siemens_prog_name(&plan.program_name),
                setup.index
            ));
            lines.push(format!(
                "O{:04} ({} S{})",
                program_number + (setup.index as u32) - 1,
                comment(&plan.program_name),
                setup.index
            ));
            lines.push(format!(
                "(GENERATED BY CLEARNC V1 - CONTROLLER: {})",
                machine.header_label()
            ));
            lines.push(format!(
                "(SETUP {}: {} AXIS {})",
                setup.index,
                comment(&setup.title),
                setup.orientation
            ));
            if opts.prove_mode {
                lines.push(fmt_prove_banner_line(false));
            }
            for note in &datum_notes {
                emit_datum_note_lines(&mut lines, false, note);
            }
            if setup.work_offsets.len() >= crate::datum_frame::MIN_MULTI_VISE_STATIONS {
                let okuma_list: Vec<String> = setup
                    .work_offsets
                    .iter()
                    .map(|wo| okuma_wcs_from_iso(wo))
                    .collect();
                lines.extend(fmt_wrapped_checklist_lines(
                    false,
                    &format!("OKUMA MULTI-VISE WCS: {}", okuma_list.join(", ")),
                    68,
                ));
            }
            emit_mill_tool_referencing_summary(&mut lines, setup, &slot_map, false);
            for hook in &machine.hooks.program_header_lines {
                lines.push(hook.clone());
            }
            lines.push("G17 G40 G80 G90 G94".into());
            lines.push(format!(
                "{} (OKUMA WORK COORDINATE SYSTEM)",
                okuma_wcs_from_iso(&work_offset)
            ));
            lines.push("G130 (ENSURE SUPER-NURBS OFF)".into());
            lines.push("G53 (CANCEL TOOL LENGTH OFFSET)".into());
        } else if is_brother {
            if emit_tape_percent {
                lines.push("%".into());
            }
            lines.push(format!(
                "O{:04} ({} S{})",
                program_number + (setup.index as u32) - 1,
                comment(&plan.program_name),
                setup.index
            ));
            lines.push(format!(
                "(GENERATED BY CLEARNC V1 - CONTROLLER: {})",
                machine.header_label()
            ));
            lines.push(format!(
                "(SETUP {}: {} AXIS {})",
                setup.index,
                comment(&setup.title),
                setup.orientation
            ));
            if opts.prove_mode {
                lines.push(fmt_prove_banner_line(false));
            }
            for note in &datum_notes {
                emit_datum_note_lines(&mut lines, false, note);
            }
            emit_mill_tool_referencing_summary(&mut lines, setup, &slot_map, false);
            for hook in &machine.hooks.program_header_lines {
                lines.push(hook.clone());
            }
            lines.push("G00 G17 G21 G40 G49 G80 G90 G94".into());
            lines.push("M298 L0 (ENSURE BROTHER HIGH-ACCURACY MODE OFF)".into());
            if cancels_g52 {
                lines.push("G52 X0. Y0. Z0.".into());
            }
            lines.push(work_offset.clone());
            if let Some([sx, sy, sz]) = g52_shift {
                lines.push(format!("G52 X{} Y{} Z{}", fmt_num(sx), fmt_num(sy), fmt_num(sz)));
            }
        } else {
            if emit_tape_percent {
                lines.push("%".into());
            }
            lines.push(format!(
                "O{:04} ({} S{})",
                program_number + (setup.index as u32) - 1,
                comment(&plan.program_name),
                setup.index
            ));
            lines.push(format!("(GENERATED BY CLEARNC V1 - CONTROLLER: {})", machine.header_label()));
            lines.push(format!(
                "(SETUP {}: {} AXIS {})",
                setup.index,
                comment(&setup.title),
                setup.orientation
            ));
            if opts.prove_mode {
                lines.push(fmt_prove_banner_line(false));
            }
            for note in &datum_notes {
                emit_datum_note_lines(&mut lines, false, note);
            }
            emit_mill_tool_referencing_summary(&mut lines, setup, &slot_map, false);
            if opts.emit_soft_jaw_subprograms {
                if let Some(ref sj) = setup.soft_jaw {
                    let sj_prog_num = program_number + 100 + (setup.index as u32) - 1;
                    lines.push(format!(
                        "(SOFT JAW SUB-PROGRAM: O{:04} CONTOUR {})",
                        sj_prog_num,
                        comment(&sj.contour_name)
                    ));
                    let sj_nc = emit_soft_jaw_subprogram(
                        sj,
                        sj_prog_num,
                        setup.index,
                        &work_offset,
                        controller,
                        machine.dialect,
                        &slot_map,
                        emit_tape_percent,
                    );
                    setup_nc.insert(format!("setup_{}_soft_jaws", setup.index), sj_nc);
                }
            }
            for hook in &machine.hooks.program_header_lines {
                lines.push(hook.clone());
            }
            lines.push("G21 G17 G40 G49 G80 G90 G94".into());
            if cancels_g52 {
                lines.push("G52 X0. Y0. Z0.".into());
            }
            lines.push(work_offset.clone());
            if let Some([sx, sy, sz]) = g52_shift {
                lines.push(format!(
                    "G52 X{} Y{} Z{}",
                    fmt_num(sx),
                    fmt_num(sy),
                    fmt_num(sz)
                ));
            }
        }

        let mut cur_step: Option<(usize, String, usize, usize, Vec<String>)> = None;
        let mut active_rpm: i64 = 800;
        let mut modal = Mill3ModalState::default();
        let mut active_smoothing: Option<crate::cycle_opt::SmoothingCommands> = None;
        let mut active_mcall: Option<String> = None;
        let mut mcall_consumed_next_cycle = false;
        let mut active_iso_cycle: Option<(String, f64)> = None;
        let mut iso_cycle_consumed_next = false;
        let mut z_at_home = machine.hooks.program_header_lines.iter().any(|h| {
            let up = h.to_ascii_uppercase();
            (up.contains("G28") && up.contains('Z'))
                || (up.contains("G53") && up.contains('Z'))
                || (up.contains("SUPA") && up.contains('Z'))
                || up.contains("G30 P1")
        });
        let mut has_active_tool = false;
        let mut active_slot = ToolSlot::simple(1);
        let mut active_tool_name = String::new();
        let mut current_work_offset = work_offset.clone();
        let mut next_restart_n: u32 = 100;
        let mut pending_stage_boundary_restart = false;
        let mut pending_g43_reapply_h: Option<usize> = None;
        let mut need_prove_z_check = false;
        let mut last_coolant_mode: Option<&'static str> = None;
        let mut tsc_active = false;
        let mut flood_active = false;
        let mut air_active = false;
        let mut mist_active = false;
        let mut tsc_pre_emitted = false;
        let mut spindle_running = false;
        let mut spindle_needs_restart = false;
        let mut pending_g43_h: Option<usize> = None;
        let mut pending_coolant_after_g43: Option<&'static str> = None;
        let mut skip_next_xy_rapid = false;
        let mut emitted_skipped_steps: Vec<(usize, String)> = Vec::new();

        for (mv_idx, mv) in setup.moves.iter().enumerate() {
            if mv.meta["already_done"].as_bool() == Some(true) {
                let sk_key = (mv.step_index, mv.step_title.clone());
                if !emitted_skipped_steps.contains(&sk_key) {
                    emitted_skipped_steps.push(sk_key);
                    let skip_msg = format!(
                        "SKIPPED - ALREADY DONE: STEP {} - {}",
                        mv.step_index,
                        comment(&mv.step_title)
                    );
                    lines.push(fmt_ref_comment_line(is_siemens, &skip_msg));
                }
                continue;
            }
            let mut entered_new_cutting_step = false;
            if mv.op_kind != "setup_end" && mv.kind != "work_offset_switch" {
                let same = cur_step
                    .as_ref()
                    .is_some_and(|(idx, ttl, _, _, _)| *idx == mv.step_index && ttl == &mv.step_title);
                if !same {
                    if active_mcall.is_some() {
                        lines.push("MCALL".into());
                        active_mcall = None;
                        modal.reset();
                    }
                    if active_iso_cycle.is_some() {
                        lines.push("G80".into());
                        active_iso_cycle = None;
                        modal.reset();
                    }
                    if let Some((si, st, src_ln, start_ln, tools)) = cur_step.take() {
                        entries.push(TraceEntry {
                            setup_index: setup.index,
                            setup_title: setup.title.clone(),
                            step_index: si,
                            step_title: st,
                            source_line: src_ln,
                            gcode_start_line: start_ln,
                            gcode_end_line: lines.len(),
                            tools,
                        });
                    }
                    if mv.step_index == 0
                        || mv.meta["setup_pre_cut_pause"].as_bool() == Some(true)
                    {
                        let header = if mv.step_title.trim().is_empty() {
                            format!("SETUP {} PRE-CUT CHECKLIST", setup.index)
                        } else {
                            let ctitle = comment(&mv.step_title);
                            let prefix = format!("SETUP {}", setup.index);
                            if ctitle.starts_with(&prefix) {
                                ctitle
                            } else {
                                format!("SETUP {} - {}", setup.index, ctitle)
                            }
                        };
                        lines.push(fmt_comment_line(is_siemens, &header));
                    } else {
                        lines.push(if is_siemens {
                            format!("; STEP {}: {}", mv.step_index, comment(&mv.step_title))
                        } else {
                            format!("(STEP {}: {})", mv.step_index, comment(&mv.step_title))
                        });
                        if step_has_cutting_moves(&setup.moves, mv_idx) {
                            entered_new_cutting_step = true;
                            if opts.prove_mode {
                                need_prove_z_check = true;
                            }
                        }
                    }
                    cur_step = Some((
                        mv.step_index,
                        mv.step_title.clone(),
                        mv.source_line,
                        lines.len(),
                        Vec::new(),
                    ));
                }
            }
            if let (Some(tn), Some((_, _, _, _, ref mut tools))) = (&mv.tool_name, &mut cur_step) {
                if !tools.contains(tn) {
                    tools.push(tn.clone());
                }
            }

            if skip_next_xy_rapid {
                skip_next_xy_rapid = false;
                continue;
            }

            // Self-contained N-block safe-restart header at same-tool major step boundaries
            // and same-tool workholding stage boundaries (post-clamp_swap). When the step starts
            // with a tool_change, the tool_change branch emits the unified N-block instead.
            let trigger_same_tool_restart = emit_safe_restart
                && has_active_tool
                && active_mcall.is_none()
                && active_iso_cycle.is_none()
                && (entered_new_cutting_step
                    || (pending_stage_boundary_restart
                        && !matches!(
                            mv.kind.as_str(),
                            "pause"
                                | "optional_stop"
                                | "check_tool"
                                | "work_offset_switch"
                                | "g69_cancel"
                                | "g68_restore"
                                | "tool_change"
                        )))
                && !step_starts_with_tool_change(&setup.moves, mv_idx)
                && step_has_cutting_moves(&setup.moves, mv_idx);

            if trigger_same_tool_restart {
                if let Some(prev_sm) = active_smoothing.take() {
                    lines.push(prev_sm.off_cmd);
                }
                let was_flood = flood_active;
                let was_tsc = tsc_active;
                let was_air = air_active;
                let was_mist = mist_active;
                let mut emitted_m09 = false;
                if tsc_active {
                    if let Some(off_m) = tsc_off {
                        if off_m != "M09" {
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                off_m,
                                "THROUGH-SPINDLE COOLANT OFF",
                            ));
                        } else {
                            lines.push("M09".into());
                            emitted_m09 = true;
                        }
                    } else {
                        lines.push("M09".into());
                        emitted_m09 = true;
                    }
                    tsc_active = false;
                }
                if air_active {
                    if let Some(off_m) = air_off {
                        if off_m != "M09" {
                            lines.push(fmt_inline_comment(is_siemens, off_m, "AIR BLAST OFF"));
                        } else if !emitted_m09 {
                            lines.push("M09".into());
                            emitted_m09 = true;
                        }
                    } else if !emitted_m09 {
                        lines.push("M09".into());
                        emitted_m09 = true;
                    }
                    air_active = false;
                }
                if flood_active || mist_active {
                    if !emitted_m09 {
                        lines.push("M09".into());
                    }
                    flood_active = false;
                    mist_active = false;
                }
                let (has_z_rapid, has_spindle, has_coolant) =
                    step_restart_lookahead(&setup.moves, mv_idx, &modal);
                let include_g49 = has_z_rapid && !is_siemens && !is_okuma;
                let stage_tag = pending_stage_boundary_restart;
                pending_stage_boundary_restart = false;
                let tn = if active_tool_name.is_empty() {
                    mv.tool_name.as_deref().unwrap_or("TOOL")
                } else {
                    active_tool_name.as_str()
                };
                emit_safe_restart_header(
                    &mut lines,
                    &mut next_restart_n,
                    mv.step_index,
                    &mv.step_title,
                    stage_tag,
                    tn,
                    active_slot,
                    true,
                    &current_work_offset,
                    g52_shift,
                    cancels_g52,
                    include_g49,
                    is_siemens,
                    is_okuma,
                    is_brother,
                    safe_home_style,
                );
                z_at_home = true;
                spindle_running = false;
                spindle_needs_restart = false;

                if is_siemens {
                    lines.push("D1".into());
                } else if is_okuma {
                    lines.push(format!("G56 H{:02}", active_slot.h_offset()));
                } else if include_g49 {
                    pending_g43_reapply_h = Some(active_slot.h_offset());
                }

                if !has_spindle {
                    if is_haas && tsc_on == Some("M88") && was_tsc && !has_coolant {
                        lines.push("M88 (THROUGH-SPINDLE COOLANT ON)".into());
                        tsc_active = true;
                    }
                    lines.push(format!("S{active_rpm} M03"));
                    spindle_running = true;
                }
                if !has_coolant {
                    if was_tsc && !tsc_active {
                        if let Some(on_m) = tsc_on {
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                on_m,
                                "THROUGH-SPINDLE COOLANT ON",
                            ));
                            tsc_active = true;
                        }
                    } else if was_air || last_coolant_mode == Some("air") {
                        if pending_g43_reapply_h.is_some() {
                            pending_coolant_after_g43 = Some("air");
                        } else {
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                air_on.unwrap_or("M07"),
                                "AIR BLAST ON",
                            ));
                            air_active = true;
                        }
                    } else if was_mist || last_coolant_mode == Some("mist") {
                        if pending_g43_reapply_h.is_some() {
                            pending_coolant_after_g43 = Some("mist");
                        } else {
                            lines.push(fmt_inline_comment(is_siemens, "M07", "MIST COOLANT ON"));
                            mist_active = true;
                        }
                    } else if was_flood || last_coolant_mode == Some("flood") {
                        if pending_g43_reapply_h.is_some() {
                            pending_coolant_after_g43 = Some("flood");
                        } else {
                            lines.push("M08".into());
                            flood_active = true;
                        }
                    }
                }
                modal.g_mode = None;
                modal.f = None;
                if opts.prove_mode {
                    need_prove_z_check = true;
                }
            }

            // Consume paired Siemens MCALL hole cycle triggered by its preceding XY rapid
            if mcall_consumed_next_cycle
                && matches!(mv.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap")
            {
                mcall_consumed_next_cycle = false;
                let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(2.0);
                let rtp = if mv.meta["next_hop_obstructed"].as_bool() == Some(true) {
                    mv.meta["retract_z_mm"].as_f64().unwrap_or(r_plane).max(r_plane)
                } else {
                    r_plane
                };
                modal.z = Some(fmt_num(rtp));
                z_at_home = false;
                continue;
            }
            mcall_consumed_next_cycle = false;

            // Consume paired ISO modal G81/G82/G83 hole cycle triggered by its preceding XY rapid
            if iso_cycle_consumed_next
                && matches!(mv.kind.as_str(), "cycle_drill" | "cycle_peck")
            {
                iso_cycle_consumed_next = false;
                z_at_home = false;
                continue;
            }
            iso_cycle_consumed_next = false;

            // ISO modal canned drilling/peck cycle continuation (X.. Y.. inside active G98 G81/G82/G83)
            if !emit_siemens_native
                && active_iso_cycle.is_some()
                && mv.kind == "rapid"
                && mv.z.is_none()
                && (mv.x.is_some() || mv.y.is_some())
            {
                if let Some(next_mv) = setup.moves.get(mv_idx + 1) {
                    if next_mv.step_index == mv.step_index
                        && next_mv.step_title == mv.step_title
                        && matches!(next_mv.kind.as_str(), "cycle_drill" | "cycle_peck")
                    {
                        if let Some((ref cur_sig, ret_z)) = active_iso_cycle {
                            let next_sig = build_iso_drill_cycle_sig(next_mv, is_okuma, machine.dialect);
                            if next_sig.as_deref() == Some(cur_sig.as_str()) {
                                let mut w: Vec<String> = Vec::new();
                                if let Some(x) = mv.x {
                                    let sx = fmt_num(x);
                                    w.push(format!("X{sx}"));
                                    modal.x = Some(sx);
                                }
                                if let Some(y) = mv.y {
                                    let sy = fmt_num(y);
                                    w.push(format!("Y{sy}"));
                                    modal.y = Some(sy);
                                }
                                if !w.is_empty() {
                                    lines.push(w.join(" "));
                                }
                                modal.z = Some(fmt_num(ret_z));
                                iso_cycle_consumed_next = true;
                                z_at_home = false;
                                continue;
                            }
                        }
                    }
                }
            }

            // Close any active ISO canned cycle before non-matching moves
            if active_iso_cycle.is_some() {
                lines.push("G80".into());
                active_iso_cycle = None;
                modal.reset();
            }

            if let Some(auto_note) = mv.meta["auto_params_summary"].as_str() {
                let body = auto_note.strip_prefix("AUTO: ").unwrap_or(auto_note).replace('%', "PCT");
                lines.push(if is_siemens {
                    format!("; AUTO: {}", comment(&body))
                } else {
                    format!("(AUTO: {})", comment(&body))
                });
            }

            // Siemens native MCALL hole grouping: arm MCALL CYCLE81/83/84 before the hole XY rapid
            if emit_siemens_native
                && mv.kind == "rapid"
                && mv.z.is_none()
                && (mv.x.is_some() || mv.y.is_some())
            {
                if let Some(next_mv) = setup.moves.get(mv_idx + 1) {
                    if next_mv.step_index == mv.step_index
                        && next_mv.step_title == mv.step_title
                        && matches!(next_mv.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap")
                    {
                        if let Some((cycle_sig, req_feed, r_plane)) =
                            build_siemens_mcall(next_mv, active_rpm)
                        {
                            let freshly_armed = active_mcall.as_deref() != Some(cycle_sig.as_str());
                            if freshly_armed {
                                if active_mcall.is_some() {
                                    lines.push("MCALL".into());
                                    modal.reset();
                                }
                                if let Some(prev_sm) = active_smoothing.take() {
                                    lines.push(prev_sm.off_cmd);
                                }
                                if opts.prove_mode && need_prove_z_check {
                                    lines.push(fmt_prove_z_check_comment(is_siemens, r_plane));
                                    need_prove_z_check = false;
                                }
                                if let Some(f) = req_feed {
                                    let fs = fmt_num(f);
                                    lines.push(format!("F{fs}"));
                                    modal.f = Some(fs);
                                }
                                lines.push(cycle_sig.clone());
                                active_mcall = Some(cycle_sig);
                            }
                            let fx = mv.x.map(fmt_num);
                            let fy = mv.y.map(fmt_num);
                            let mut w: Vec<String> = Vec::new();
                            if freshly_armed || modal.g_mode != Some(0) {
                                w.push("G00".into());
                                modal.g_mode = Some(0);
                            }
                            if let Some(ref s) = fx {
                                w.push(format!("X{s}"));
                                modal.x = Some(s.clone());
                            }
                            if let Some(ref s) = fy {
                                w.push(format!("Y{s}"));
                                modal.y = Some(s.clone());
                            }
                            lines.push(w.join(" "));
                            modal.z = Some(fmt_num(r_plane));
                            mcall_consumed_next_cycle = true;
                            continue;
                        }
                    }
                }
            }

            // Close any active Siemens MCALL before non-hole moves
            if active_mcall.is_some() {
                lines.push("MCALL".into());
                active_mcall = None;
                modal.reset();
            }

            match mv.kind.as_str() {
                "work_offset_switch" => {
                    if let Some(prev_sm) = active_smoothing.take() {
                        lines.push(prev_sm.off_cmd);
                    }
                    let target_wo = mv
                        .work_offset
                        .as_deref()
                        .or_else(|| mv.meta["work_offset"].as_str())
                        .unwrap_or(&work_offset);
                    current_work_offset = target_wo.to_string();
                    let st_idx = mv.meta["station_index"].as_u64();
                    let st_cnt = mv.meta["station_count"].as_u64();
                    let station_note = match (st_idx, st_cnt) {
                        (Some(idx), Some(cnt)) => Some(format!("STATION {idx}/{cnt}")),
                        _ => None,
                    };
                    let wcs_code = if is_okuma {
                        okuma_wcs_from_iso(target_wo)
                    } else {
                        target_wo.to_string()
                    };
                    if let Some(note) = station_note {
                        lines.push(fmt_inline_comment(is_siemens, &wcs_code, &note));
                    } else {
                        lines.push(wcs_code);
                    }
                    modal.reset();
                }
                "tool_change" => {
                    if let Some(prev_sm) = active_smoothing.take() {
                        lines.push(prev_sm.off_cmd);
                    }
                    let mut emitted_m09 = false;
                    if tsc_active {
                        if let Some(off_m) = tsc_off {
                            if off_m != "M09" {
                                lines.push(fmt_inline_comment(
                                    is_siemens,
                                    off_m,
                                    "THROUGH-SPINDLE COOLANT OFF",
                                ));
                            } else {
                                lines.push("M09".into());
                                emitted_m09 = true;
                            }
                        } else {
                            lines.push("M09".into());
                            emitted_m09 = true;
                        }
                        tsc_active = false;
                        if is_haas {
                            spindle_running = false;
                        }
                    }
                    if air_active {
                        if let Some(off_m) = air_off {
                            if off_m != "M09" {
                                lines.push(fmt_inline_comment(is_siemens, off_m, "AIR BLAST OFF"));
                            } else if !emitted_m09 {
                                lines.push("M09".into());
                                emitted_m09 = true;
                            }
                        } else if !emitted_m09 {
                            lines.push("M09".into());
                            emitted_m09 = true;
                        }
                        air_active = false;
                    }
                    if flood_active || mist_active {
                        if !emitted_m09 {
                            lines.push("M09".into());
                        }
                        flood_active = false;
                        mist_active = false;
                    }
                    if spindle_running {
                        lines.push("M05".into());
                        spindle_running = false;
                    }
                    spindle_needs_restart = false;
                    let tn = mv.tool_name.as_deref().unwrap_or("TOOL");
                    let slot = slot_map.get(tn).copied().unwrap_or_else(|| ToolSlot::simple(1));
                    active_slot = slot;
                    let pk = slot.tool_number;
                    let h_num = slot.h_offset();
                    let d_num = slot.d_offset();
                    for hook in &machine.hooks.tool_change_prefix_lines {
                        lines.push(hook.clone());
                    }
                    if is_okuma && has_active_tool {
                        lines.push("G53".into());
                    }
                    if !z_at_home || is_siemens {
                        emit_safe_home(&mut lines, safe_home_style, true);
                        z_at_home = true;
                    }
                    if has_active_tool
                        && emit_optional_stop
                        && !setup
                            .moves
                            .get(mv_idx.saturating_sub(1))
                            .is_some_and(|pm| {
                                if opts.prove_mode {
                                    matches!(
                                        pm.kind.as_str(),
                                        "optional_stop" | "pause" | "clamp_swap"
                                    )
                                } else {
                                    matches!(
                                        pm.kind.as_str(),
                                        "optional_stop" | "pause" | "clamp_swap" | "check_tool"
                                    )
                                }
                            })
                    {
                        lines.push(fmt_ref_inline_comment(
                            is_siemens,
                            "M01",
                            &format!("OPTIONAL STOP BEFORE {}", tn.to_ascii_uppercase()),
                        ));
                    }
                    if emit_safe_restart {
                        let stage_tag = pending_stage_boundary_restart;
                        pending_stage_boundary_restart = false;
                        emit_safe_restart_header(
                            &mut lines,
                            &mut next_restart_n,
                            mv.step_index,
                            &mv.step_title,
                            stage_tag,
                            tn,
                            slot,
                            false,
                            &current_work_offset,
                            g52_shift,
                            cancels_g52,
                            true,
                            is_siemens,
                            is_okuma,
                            is_brother,
                            safe_home_style,
                        );
                        z_at_home = true;
                        spindle_running = false;
                    }
                    pending_g43_h = None;
                    pending_g43_reapply_h = None;
                    pending_coolant_after_g43 = None;
                    active_tool_name = tn.to_string();
                    if opts.prove_mode {
                        need_prove_z_check = true;
                    }
                    if is_siemens {
                        lines.push(format!("T{pk} M6 ; {}", comment(tn)));
                        lines.push("D1".into());
                    } else if is_okuma {
                        lines.push(format!("T{pk:02} M06 ({})", comment(tn)));
                        lines.push(format!("G56 H{h_num:02}"));
                    } else if is_brother {
                        lines.push(format!("M06 T{pk:02} ({})", comment(tn)));
                        pending_g43_h = Some(h_num);
                    } else {
                        if opts.emit_diameter_offset_comment && d_num != pk {
                            lines.push(format!("T{pk:02} M06 ({} D{d_num:02})", comment(tn)));
                        } else {
                            lines.push(format!("T{pk:02} M06 ({})", comment(tn)));
                        }
                        pending_g43_h = Some(h_num);
                    }
                    has_active_tool = true;
                    if prestage_next {
                        if let Some(next_pk) = setup.moves[mv_idx + 1..]
                            .iter()
                            .find(|m| {
                                m.kind == "tool_change"
                                    && m.meta["already_done"].as_bool() != Some(true)
                            })
                            .and_then(|m| m.tool_name.as_deref())
                            .and_then(|n| slot_map.get(n).map(|s| s.tool_number))
                            .filter(|&npk| npk != pk)
                        {
                            if is_siemens {
                                lines.push(format!(
                                    "T{next_pk} ; PRE-STAGE NEXT {} TOOL",
                                    machine.kinematics.taper
                                ));
                            } else if machine_prestage {
                                lines.push(format!(
                                    "T{next_pk:02} (PRE-STAGE NEXT {} TOOL)",
                                    machine.kinematics.taper
                                ));
                            } else {
                                lines.push(format!("T{next_pk:02}"));
                            }
                        }
                    }
                    modal.reset();
                }
                "spindle" => {
                    if mv.spindle_dir.as_deref() == Some("stop") {
                        if spindle_running {
                            lines.push("M05".into());
                            spindle_running = false;
                        }
                        spindle_needs_restart = false;
                    } else if let Some(rpm) = mv.spindle_rpm {
                        active_rpm = rpm.round() as i64;
                        // Haas NGC TSC spindle interlock: M88 stops the spindle, so emit M88 BEFORE S.. M03
                        if is_haas && tsc_on == Some("M88") && !tsc_active {
                            let next_is_tsc = setup.moves.get(mv_idx + 1).is_some_and(|nm| {
                                nm.kind == "coolant"
                                    && matches!(
                                        nm.coolant.as_deref(),
                                        Some("through_spindle") | Some("tsc")
                                    )
                            });
                            if next_is_tsc {
                                lines.push("M88 (THROUGH-SPINDLE COOLANT ON)".into());
                                tsc_active = true;
                                tsc_pre_emitted = true;
                            }
                        }
                        lines.push(format!("S{active_rpm} M03"));
                        spindle_running = true;
                        spindle_needs_restart = false;
                    }
                }
                "coolant" => {
                    let c = mv.coolant.as_deref().unwrap_or("flood");
                    match c {
                        "off" => {
                            pending_coolant_after_g43 = None;
                            let mut emitted_m09 = false;
                            if tsc_active {
                                tsc_active = false;
                                if let Some(off_m) = tsc_off {
                                    if off_m != "M09" {
                                        lines.push(fmt_inline_comment(
                                            is_siemens,
                                            off_m,
                                            "THROUGH-SPINDLE COOLANT OFF",
                                        ));
                                        if is_haas && spindle_running {
                                            spindle_running = false;
                                            spindle_needs_restart = true;
                                        }
                                    } else {
                                        lines.push("M09".into());
                                        emitted_m09 = true;
                                    }
                                } else {
                                    lines.push("M09".into());
                                    emitted_m09 = true;
                                }
                            }
                            if air_active {
                                air_active = false;
                                if let Some(off_m) = air_off {
                                    if off_m != "M09" {
                                        lines.push(fmt_inline_comment(
                                            is_siemens,
                                            off_m,
                                            "AIR BLAST OFF",
                                        ));
                                    } else if !emitted_m09 {
                                        lines.push("M09".into());
                                        emitted_m09 = true;
                                    }
                                } else if !emitted_m09 {
                                    lines.push("M09".into());
                                    emitted_m09 = true;
                                }
                            }
                            if flood_active || mist_active {
                                if !emitted_m09 {
                                    lines.push("M09".into());
                                }
                                flood_active = false;
                                mist_active = false;
                            }
                        }
                        "through_spindle" | "tsc" if tsc_on.is_some() => {
                            last_coolant_mode = Some("tsc");
                            if air_active {
                                air_active = false;
                                if let Some(off_m) = air_off {
                                    if off_m != "M09" {
                                        lines.push(fmt_inline_comment(
                                            is_siemens,
                                            off_m,
                                            "AIR BLAST OFF",
                                        ));
                                    } else {
                                        lines.push("M09".into());
                                    }
                                } else {
                                    lines.push("M09".into());
                                }
                            }
                            if mist_active {
                                lines.push("M09".into());
                                mist_active = false;
                            }
                            if tsc_pre_emitted {
                                tsc_pre_emitted = false;
                            } else {
                                lines.push(fmt_inline_comment(
                                    is_siemens,
                                    tsc_on.unwrap(),
                                    "THROUGH-SPINDLE COOLANT ON",
                                ));
                                tsc_active = true;
                                if is_haas && tsc_on == Some("M88") && spindle_running {
                                    spindle_running = false;
                                    spindle_needs_restart = true;
                                }
                            }
                        }
                        "air" => {
                            last_coolant_mode = Some("air");
                            if tsc_active {
                                tsc_active = false;
                                if let Some(off_m) = tsc_off {
                                    if off_m != "M09" {
                                        lines.push(fmt_inline_comment(
                                            is_siemens,
                                            off_m,
                                            "THROUGH-SPINDLE COOLANT OFF",
                                        ));
                                        if is_haas && spindle_running {
                                            spindle_running = false;
                                            spindle_needs_restart = true;
                                        }
                                    } else {
                                        lines.push("M09".into());
                                    }
                                } else {
                                    lines.push("M09".into());
                                }
                            }
                            if flood_active || mist_active {
                                lines.push("M09".into());
                                flood_active = false;
                                mist_active = false;
                            }
                            if pending_g43_h.is_some() || pending_g43_reapply_h.is_some() {
                                pending_coolant_after_g43 = Some("air");
                            } else {
                                lines.push(fmt_inline_comment(
                                    is_siemens,
                                    air_on.unwrap_or("M07"),
                                    "AIR BLAST ON",
                                ));
                                air_active = true;
                            }
                        }
                        "mist" => {
                            last_coolant_mode = Some("mist");
                            if tsc_active {
                                tsc_active = false;
                                if let Some(off_m) = tsc_off {
                                    if off_m != "M09" {
                                        lines.push(fmt_inline_comment(
                                            is_siemens,
                                            off_m,
                                            "THROUGH-SPINDLE COOLANT OFF",
                                        ));
                                        if is_haas && spindle_running {
                                            spindle_running = false;
                                            spindle_needs_restart = true;
                                        }
                                    } else {
                                        lines.push("M09".into());
                                    }
                                } else {
                                    lines.push("M09".into());
                                }
                            }
                            if air_active {
                                air_active = false;
                                if let Some(off_m) = air_off {
                                    if off_m != "M09" {
                                        lines.push(fmt_inline_comment(
                                            is_siemens,
                                            off_m,
                                            "AIR BLAST OFF",
                                        ));
                                    } else {
                                        lines.push("M09".into());
                                    }
                                } else {
                                    lines.push("M09".into());
                                }
                            }
                            if flood_active {
                                lines.push("M09".into());
                                flood_active = false;
                            }
                            if pending_g43_h.is_some() || pending_g43_reapply_h.is_some() {
                                pending_coolant_after_g43 = Some("mist");
                            } else {
                                lines.push(fmt_inline_comment(
                                    is_siemens,
                                    "M07",
                                    "MIST COOLANT ON",
                                ));
                                mist_active = true;
                            }
                        }
                        _ => {
                            last_coolant_mode = Some("flood");
                            if air_active {
                                air_active = false;
                                if let Some(off_m) = air_off {
                                    if off_m != "M09" {
                                        lines.push(fmt_inline_comment(
                                            is_siemens,
                                            off_m,
                                            "AIR BLAST OFF",
                                        ));
                                    }
                                }
                            }
                            mist_active = false;
                            if pending_g43_h.is_some() || pending_g43_reapply_h.is_some() {
                                pending_coolant_after_g43 = Some("flood");
                            } else {
                                lines.push("M08".into());
                                flood_active = true;
                            }
                        }
                    }
                }
                "dwell" => {
                    let secs = mv.meta["seconds"].as_f64().unwrap_or(0.5).max(0.0);
                    lines.push(format_dwell(machine.dialect, secs));
                }
                "pause" => {
                    if let Some(prev_sm) = active_smoothing.take() {
                        lines.push(prev_sm.off_cmd);
                    }
                    let mut emitted_m09 = false;
                    if tsc_active {
                        if let Some(off_m) = tsc_off {
                            if off_m != "M09" {
                                lines.push(fmt_inline_comment(
                                    is_siemens,
                                    off_m,
                                    "THROUGH-SPINDLE COOLANT OFF",
                                ));
                            } else {
                                lines.push("M09".into());
                                emitted_m09 = true;
                            }
                        } else {
                            lines.push("M09".into());
                            emitted_m09 = true;
                        }
                        tsc_active = false;
                        if is_haas {
                            spindle_running = false;
                        }
                    }
                    if air_active {
                        if let Some(off_m) = air_off {
                            if off_m != "M09" {
                                lines.push(fmt_inline_comment(is_siemens, off_m, "AIR BLAST OFF"));
                            } else if !emitted_m09 {
                                lines.push("M09".into());
                                emitted_m09 = true;
                            }
                        } else if !emitted_m09 {
                            lines.push("M09".into());
                            emitted_m09 = true;
                        }
                        air_active = false;
                    }
                    if flood_active || mist_active {
                        if !emitted_m09 {
                            lines.push("M09".into());
                        }
                        flood_active = false;
                        mist_active = false;
                    }
                    if spindle_running {
                        lines.push("M05".into());
                        spindle_running = false;
                    }
                    spindle_needs_restart = false;
                    if mv.meta["seed_kind"].as_str() == Some("operator_seed") && mv.meta["mode"].as_str() == Some("probe") {
                        let feat = mv.meta["seed_feature"].as_str().unwrap_or("FIRST FEATURE");
                        lines.push(fmt_comment_line(
                            is_siemens,
                            &format!("OPERATOR SEED BOOTSTRAP OVER {}", comment(feat)),
                        ));
                        if !z_at_home {
                            emit_safe_home(&mut lines, safe_home_style, false);
                        }
                        lines.push(fmt_inline_comment(
                            is_siemens,
                            "#3006=1",
                            &format!("JOG PROBE ROUGHLY OVER {} +-2MM THEN CYCLE START", comment(feat)),
                        ));
                        lines.push(fmt_inline_comment(is_siemens, "#121=#5021", "SEED MACHINE X"));
                        lines.push(fmt_inline_comment(is_siemens, "#122=#5022", "SEED MACHINE Y"));
                    } else if mv.meta["mode"].as_str() == Some("guided_macro") {
                        let wo = mv.meta["work_offset"].as_str().unwrap_or(&setup.work_offset);
                        let wo_num = mv.meta["work_offset_num"]
                            .as_u64()
                            .unwrap_or_else(|| {
                                wo.trim()
                                    .trim_start_matches('G')
                                    .trim_start_matches('g')
                                    .parse()
                                    .unwrap_or(55)
                            });
                        let p_num = mv.meta["p_num"]
                            .as_u64()
                            .unwrap_or_else(|| wo_num.saturating_sub(53).clamp(1, 6));
                        let from_d = mv.meta["from_datum"].as_str().unwrap_or("DATUM");
                        let datum_b = mv.meta["datum_b"].as_str().unwrap_or("FEATURE_B");
                        let z_off = mv.meta["z_offset_mm"].as_f64().unwrap_or(0.0);
                        let g68_act = mv.meta["g68_active"].as_bool().unwrap_or(false);
                        let two_feat = mv.meta["two_feature_mode"].as_bool().unwrap_or(false);
                        let origin_mode = mv.meta["origin_mode"].as_str().unwrap_or("midpoint");
                        let nom_span = mv.meta["nominal_span_mm"].as_f64().unwrap_or(96.0);
                        let xy_kind = mv.meta["xy_kind"].as_str().unwrap_or("");
                        let y_datum = mv.meta["y_datum"].as_str().unwrap_or("FIXED_JAW");
                        let end_side = mv.meta["end_side"].as_str().unwrap_or("left");
                        let rect_w = mv.meta["rect_w"].as_f64().unwrap_or(100.0);
                        let x_off = mv.meta["x_offset_mm"].as_f64().unwrap_or(0.0);
                        let y_off = mv.meta["y_offset_mm"].as_f64().unwrap_or(0.0);
                        let span_mm = mv.meta["edge_span"].as_f64().unwrap_or(100.0);
                        let min_span = (span_mm * 0.5).max(20.0);

                        lines.push(fmt_comment_line(
                            is_siemens,
                            &format!("GUIDED MACRO B DATUM CAPTURE -> {} / G10 L2 P{}", comment(wo), p_num),
                        ));
                        if !z_at_home {
                            emit_safe_home(&mut lines, safe_home_style, false);
                        }
                        if xy_kind == "two_slots" {
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                "#3006=1",
                                &format!("TOUCH OUTER X WALL OF {} THEN CYCLE START", comment(from_d)),
                            ));
                            lines.push(fmt_inline_comment(is_siemens, "#111=#5021", "SLOT A OUTER X"));
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                "#3006=1",
                                &format!("TOUCH OUTER X WALL OF {} THEN CYCLE START", comment(datum_b)),
                            ));
                            lines.push(fmt_inline_comment(is_siemens, "#113=#5021", "SLOT B OUTER X"));
                            lines.push(fmt_inline_comment(is_siemens, "#101=[#111+#113]/2.", "TWO-SLOT X MIDPOINT"));
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                "#3006=1",
                                &format!("TOUCH +Y END OF {} THEN CYCLE START", comment(from_d)),
                            ));
                            lines.push(fmt_inline_comment(is_siemens, "#112=#5022", "SLOT A +Y END"));
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                "#3006=1",
                                &format!("TOUCH -Y END OF {} THEN CYCLE START", comment(from_d)),
                            ));
                            lines.push(fmt_inline_comment(is_siemens, "#114=#5022", "SLOT A -Y END"));
                            lines.push(fmt_inline_comment(is_siemens, "#102=[#112+#114]/2.", "SLOT Y MIDPOINT"));
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                "#3006=1",
                                "TOUCH Z DATUM SURFACE OR PARALLELS THEN CYCLE START",
                            ));
                            if z_off.abs() > 1e-4 {
                                lines.push(fmt_inline_comment(
                                    is_siemens,
                                    &format!("#103=#5023+{}", fmt_num(z_off)),
                                    "CAPTURE MACHINE Z + PART HEIGHT",
                                ));
                            } else {
                                lines.push(fmt_inline_comment(is_siemens, "#103=#5023", "CAPTURE MACHINE Z"));
                            }
                            lines.push(format!("G10 L2 P{} X#101 Y#102 Z#103", p_num));
                            lines.push(wo.to_string());
                        } else if xy_kind == "x_web" {
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                "#3006=1",
                                "TOUCH FULL-DEPTH LEFT END WALL (-X) THEN CYCLE START",
                            ));
                            lines.push(fmt_inline_comment(is_siemens, "#111=#5021", "LEFT END WALL X"));
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                "#3006=1",
                                "TOUCH FULL-DEPTH RIGHT END WALL (+X) THEN CYCLE START",
                            ));
                            lines.push(fmt_inline_comment(is_siemens, "#113=#5021", "RIGHT END WALL X"));
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                &format!("IF [ABS[ABS[#113-#111]-{}] GT 10.5] THEN #3000=3", fmt_num(rect_w)),
                                "X-WEB SPAN CHECK",
                            ));
                            lines.push(fmt_inline_comment(is_siemens, "#101=[#111+#113]/2.", "X-WEB MIDPOINT"));
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                "#3006=1",
                                &format!("TOUCH FIXED JAW / {} Y FACE THEN CYCLE START", comment(y_datum)),
                            ));
                            if y_off.abs() > 1e-4 {
                                lines.push(fmt_inline_comment(
                                    is_siemens,
                                    &format!("#102=#5022-{}", fmt_num(y_off)),
                                    "FIXED JAW Y MINUS HALF WIDTH",
                                ));
                            } else {
                                lines.push(fmt_inline_comment(is_siemens, "#102=#5022", "FIXED JAW Y"));
                            }
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                "#3006=1",
                                "TOUCH Z DATUM SURFACE OR PARALLELS THEN CYCLE START",
                            ));
                            if z_off.abs() > 1e-4 {
                                lines.push(fmt_inline_comment(
                                    is_siemens,
                                    &format!("#103=#5023+{}", fmt_num(z_off)),
                                    "CAPTURE MACHINE Z + PART HEIGHT",
                                ));
                            } else {
                                lines.push(fmt_inline_comment(is_siemens, "#103=#5023", "CAPTURE MACHINE Z"));
                            }
                            lines.push(format!("G10 L2 P{} X#101 Y#102 Z#103", p_num));
                            lines.push(wo.to_string());
                        } else if matches!(xy_kind, "end_wall" | "fixed_jaw_and_end_wall" | "left_wall" | "right_wall") {
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                "#3006=1",
                                &format!("TOUCH FULL-DEPTH {} END WALL THEN CYCLE START", comment(end_side)),
                            ));
                            if x_off.abs() > 1e-4 {
                                lines.push(fmt_inline_comment(
                                    is_siemens,
                                    &format!("#101=#5021-{}", fmt_num(x_off)),
                                    "END WALL X SHIFT TO ORIGIN",
                                ));
                            } else {
                                lines.push(fmt_inline_comment(is_siemens, "#101=#5021", "END WALL X"));
                            }
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                "#3006=1",
                                &format!("TOUCH FIXED JAW / {} Y FACE THEN CYCLE START", comment(y_datum)),
                            ));
                            if y_off.abs() > 1e-4 {
                                lines.push(fmt_inline_comment(
                                    is_siemens,
                                    &format!("#102=#5022-{}", fmt_num(y_off)),
                                    "FIXED JAW Y SHIFT TO ORIGIN",
                                ));
                            } else {
                                lines.push(fmt_inline_comment(is_siemens, "#102=#5022", "FIXED JAW Y"));
                            }
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                "#3006=1",
                                "TOUCH Z DATUM SURFACE OR PARALLELS THEN CYCLE START",
                            ));
                            if z_off.abs() > 1e-4 {
                                lines.push(fmt_inline_comment(
                                    is_siemens,
                                    &format!("#103=#5023+{}", fmt_num(z_off)),
                                    "CAPTURE MACHINE Z + PART HEIGHT",
                                ));
                            } else {
                                lines.push(fmt_inline_comment(is_siemens, "#103=#5023", "CAPTURE MACHINE Z"));
                            }
                            lines.push(format!("G10 L2 P{} X#101 Y#102 Z#103", p_num));
                            lines.push(wo.to_string());
                        } else if two_feat {
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                "#3006=1",
                                &format!("JOG TO {} CENTER THEN PRESS CYCLE START", comment(from_d)),
                            ));
                            lines.push(fmt_inline_comment(is_siemens, "#111=#5021", "FEATURE A MACHINE X"));
                            lines.push(fmt_inline_comment(is_siemens, "#112=#5022", "FEATURE A MACHINE Y"));
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                "#3006=1",
                                &format!("JOG TO {} CENTER THEN PRESS CYCLE START", comment(datum_b)),
                            ));
                            lines.push(fmt_inline_comment(is_siemens, "#113=#5021", "FEATURE B MACHINE X"));
                            lines.push(fmt_inline_comment(is_siemens, "#114=#5022", "FEATURE B MACHINE Y"));
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                "#3006=1",
                                "TOUCH Z DATUM SURFACE THEN PRESS CYCLE START",
                            ));
                            if z_off.abs() > 1e-4 {
                                lines.push(fmt_inline_comment(
                                    is_siemens,
                                    &format!("#103=#5023+{}", fmt_num(z_off)),
                                    "CAPTURE MACHINE Z + OFFSET",
                                ));
                            } else {
                                lines.push(fmt_inline_comment(is_siemens, "#103=#5023", "CAPTURE MACHINE Z"));
                            }
                            lines.push("#115=SQRT[[#113-#111]*[#113-#111]+[#114-#112]*[#114-#112]]".into());
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                &format!("IF [ABS[#115-{}] GT 0.3] THEN #3000=3", fmt_num(nom_span)),
                                "TWO-FEATURE SPAN MISMATCH",
                            ));
                            if origin_mode == "hole_a" || origin_mode == "boss_a" {
                                lines.push(fmt_inline_comment(is_siemens, "#101=#111", "ORIGIN AT FEATURE A X"));
                                lines.push(fmt_inline_comment(is_siemens, "#102=#112", "ORIGIN AT FEATURE A Y"));
                            } else {
                                lines.push(fmt_inline_comment(is_siemens, "#101=[#111+#113]/2.", "MIDPOINT ORIGIN X"));
                                lines.push(fmt_inline_comment(is_siemens, "#102=[#112+#114]/2.", "MIDPOINT ORIGIN Y"));
                            }
                            lines.push("#189=ATAN[#114-#112]/[#113-#111]".into());
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                "IF [ABS[#189] GT 5.0] THEN #3000=2",
                                "PART TWIST EXCEEDS 5 DEG",
                            ));
                            lines.push(format!("G10 L2 P{} X#101 Y#102 Z#103", p_num));
                            lines.push(wo.to_string());
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                "G68 X0. Y0. R#189",
                                "ENABLE TWO-FEATURE COORD ROTATION",
                            ));
                        } else {
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                "#3006=1",
                                &format!("JOG TO {} XY CENTER THEN PRESS CYCLE START", comment(from_d)),
                            ));
                            lines.push(fmt_inline_comment(is_siemens, "#101=#5021", "CAPTURE MACHINE X"));
                            lines.push(fmt_inline_comment(is_siemens, "#102=#5022", "CAPTURE MACHINE Y"));
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                "#3006=1",
                                "TOUCH Z DATUM SURFACE THEN PRESS CYCLE START",
                            ));
                            if z_off.abs() > 1e-4 {
                                lines.push(fmt_inline_comment(
                                    is_siemens,
                                    &format!("#103=#5023+{}", fmt_num(z_off)),
                                    "CAPTURE MACHINE Z + OFFSET",
                                ));
                            } else {
                                lines.push(fmt_inline_comment(is_siemens, "#103=#5023", "CAPTURE MACHINE Z"));
                            }
                            if g68_act {
                                lines.push(fmt_inline_comment(
                                    is_siemens,
                                    "#3006=1",
                                    "JOG TO EDGE PT 1 LEFT END THEN CYCLE START",
                                ));
                                lines.push(fmt_inline_comment(is_siemens, "#111=#5021", "EDGE PT 1 X"));
                                lines.push(fmt_inline_comment(is_siemens, "#112=#5022", "EDGE PT 1 Y"));
                                lines.push(fmt_inline_comment(
                                    is_siemens,
                                    "#3006=1",
                                    "JOG TO EDGE PT 2 RIGHT END THEN CYCLE START",
                                ));
                                lines.push(fmt_inline_comment(is_siemens, "#113=#5021", "EDGE PT 2 X"));
                                lines.push(fmt_inline_comment(is_siemens, "#114=#5022", "EDGE PT 2 Y"));
                                lines.push("#115=SQRT[[#113-#111]*[#113-#111]+[#114-#112]*[#114-#112]]".into());
                                lines.push(fmt_inline_comment(
                                    is_siemens,
                                    &format!("IF [#115 LT {}] THEN #3000=1", fmt_num(min_span)),
                                    "EDGE SPAN TOO SHORT",
                                ));
                                lines.push("#189=ATAN[#114-#112]/[#113-#111]".into());
                                lines.push(fmt_inline_comment(
                                    is_siemens,
                                    "IF [ABS[#189] GT 5.0] THEN #3000=2",
                                    "PART TWIST EXCEEDS 5 DEG",
                                ));
                            } else {
                                lines.push(fmt_inline_comment(
                                    is_siemens,
                                    "IF [ABS[#101]+ABS[#102]+ABS[#103] LT 0.001] THEN #3000=1",
                                    "DATUM NOT CAPTURED",
                                ));
                            }
                            lines.push(format!("G10 L2 P{} X#101 Y#102 Z#103", p_num));
                            lines.push(wo.to_string());
                            if g68_act {
                                lines.push(fmt_inline_comment(
                                    is_siemens,
                                    "G68 X0. Y0. R#189",
                                    "ENABLE GUIDED COORD ROTATION",
                                ));
                            }
                        }
                    } else {
                        if let Some(items) = mv.meta.get("checklist").and_then(|v| v.as_array()) {
                            for item in items {
                                if let Some(txt) = item.as_str() {
                                    lines.extend(fmt_wrapped_checklist_lines(is_siemens, txt, 68));
                                }
                            }
                        }
                        let reason = mv.meta["reason"].as_str().unwrap_or("OPERATOR ACTION");
                        if !z_at_home || (is_siemens && has_active_tool) {
                            emit_safe_home(&mut lines, safe_home_style, is_siemens);
                        }
                        lines.push(fmt_inline_comment(is_siemens, "M00", reason));
                        if is_siemens && has_active_tool {
                            lines.push("D1".into());
                        }
                    }
                    // Operator may jog Z down during manual M00 / #3006=1 pause (e.g. edge finder
                    // or indicator touch-off), so Z is no longer guaranteed at machine home.
                    z_at_home = false;
                    modal.reset();
                    let is_clamp_swap_pause = mv.op_kind == "clamp_swap"
                        || mv.meta["checkpoint"]["kind"].as_str() == Some("clamp_swap");
                    if is_clamp_swap_pause && emit_safe_restart {
                        pending_stage_boundary_restart = true;
                    }
                    if opts.prove_mode {
                        need_prove_z_check = true;
                    }
                }
                "probe" => {
                    if let Some(prev_sm) = active_smoothing.take() {
                        lines.push(prev_sm.off_cmd);
                    }
                    let cycle = mv.meta["probe_cycle"].as_str().unwrap_or("visual");
                    let wo_num = mv.meta["work_offset_num"].as_u64().unwrap_or(55);
                    let p_num = mv.meta["p_num"]
                        .as_u64()
                        .unwrap_or_else(|| wo_num.saturating_sub(53).clamp(1, 6));
                    match cycle {
                        "on" => {
                            if let Some(h) = pending_g43_h.take() {
                                let z_safe = mv.z.unwrap_or(25.0);
                                let fz = fmt_num(z_safe);
                                lines.push(format!("G00 G43 H{h:02} Z{fz}"));
                                modal.g_mode = Some(0);
                                modal.z = Some(fz);
                            }
                            let has_rich_spec = mv.meta["stylus_len_mm"].as_f64().is_some()
                                || mv.meta["measure_feed_mm_min"].as_f64().is_some()
                                || mv.meta["overtravel_mm"].as_f64().is_some()
                                || mv.meta["repeatability_mm"].as_f64().is_some()
                                || mv.meta["probe_protocol"]
                                    .as_str()
                                    .is_some_and(|p| p != "auto");
                            if has_rich_spec {
                                let mut parts = Vec::new();
                                if let Some(sd) = mv.meta["stylus_dia_mm"].as_f64() {
                                    parts.push(format!("D{}", fmt_num(sd)));
                                }
                                if let Some(sl) = mv.meta["stylus_len_mm"].as_f64() {
                                    parts.push(format!("L{}", fmt_num(sl)));
                                }
                                if let Some(proto) = mv.meta["probe_protocol"].as_str() {
                                    if proto != "auto" {
                                        parts.push(proto.to_ascii_uppercase());
                                    }
                                }
                                if let Some(af) = mv.meta["approach_feed_mm_min"].as_f64() {
                                    parts.push(format!("APP F{}", fmt_num(af)));
                                }
                                if let Some(mf) = mv.meta["measure_feed_mm_min"].as_f64() {
                                    parts.push(format!("MEAS F{}", fmt_num(mf)));
                                }
                                if let Some(ot) = mv.meta["overtravel_mm"].as_f64() {
                                    parts.push(format!("OT {}", fmt_num(ot)));
                                }
                                if !parts.is_empty() {
                                    lines.push(fmt_comment_line(
                                        is_siemens,
                                        &format!("PROBE {}", parts.join(" ")),
                                    ));
                                }
                            }
                            lines.push(fmt_inline_comment(is_siemens, "G65 P9832", "RENISHAW PROBE ON"));
                        }
                        "protected" | "protected_xy" => {
                            let mut w = vec!["G65".to_string(), "P9810".to_string()];
                            if let Some(x) = mv.x { w.push(format!("X{}", fmt_num(x))); }
                            if let Some(y) = mv.y { w.push(format!("Y{}", fmt_num(y))); }
                            if let Some(z) = mv.z { w.push(format!("Z{}", fmt_num(z))); }
                            let f = mv.feed.unwrap_or(3000.0);
                            w.push(format!("F{}", fmt_num(f)));
                            lines.push(w.join(" "));
                        }
                        "coarse_outer" => {
                            let w = mv.meta["w_mm"].as_f64().unwrap_or(120.0);
                            let h = mv.meta["h_mm"].as_f64().unwrap_or(80.0);
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                &format!("G65 P9812 X{} Q10. S{}", fmt_num(w), wo_num),
                                "COARSE OUTER WEB X",
                            ));
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                &format!("G65 P9812 Y{} Q10. S{}", fmt_num(h), wo_num),
                                "COARSE OUTER WEB Y",
                            ));
                        }
                        "bore" | "boss" => {
                            let dia = mv.meta["dia_mm"].as_f64().unwrap_or(32.0);
                            let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.05);
                            let q_ot = mv.meta["overtravel_mm"]
                                .as_f64()
                                .map(|v| format!(" Q{}", fmt_num(v)))
                                .unwrap_or_default();
                            lines.push(format!(
                                "G65 P9814 D{} H{} S{}{}",
                                fmt_num(dia),
                                fmt_num(tol),
                                wo_num,
                                q_ot
                            ));
                        }
                        "two_hole_a" => {
                            let dia = mv.meta["dia_mm"].as_f64().unwrap_or(16.0);
                            let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.05);
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                &format!("G65 P9814 D{} H{}", fmt_num(dia), fmt_num(tol)),
                                "PROBE FEATURE A",
                            ));
                            lines.push(fmt_inline_comment(is_siemens, "#131=#135", "STORE FEATURE A X"));
                            lines.push(fmt_inline_comment(is_siemens, "#132=#136", "STORE FEATURE A Y"));
                        }
                        "two_hole_b" => {
                            let dia = mv.meta["dia_mm"].as_f64().unwrap_or(16.0);
                            let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.05);
                            let nom_span = mv.meta["nominal_span_mm"].as_f64().unwrap_or(96.0);
                            let origin_mode = mv.meta["origin_mode"].as_str().unwrap_or("midpoint");
                            let wo = mv.meta["work_offset"].as_str().unwrap_or(&setup.work_offset);
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                &format!("G65 P9814 D{} H{}", fmt_num(dia), fmt_num(tol)),
                                "PROBE FEATURE B",
                            ));
                            lines.push(fmt_inline_comment(is_siemens, "#133=#135", "STORE FEATURE B X"));
                            lines.push(fmt_inline_comment(is_siemens, "#134=#136", "STORE FEATURE B Y"));
                            lines.push("#137=SQRT[[#133-#131]*[#133-#131]+[#134-#132]*[#134-#132]]".into());
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                &format!("IF [ABS[#137-{}] GT 0.25] THEN #3000=3", fmt_num(nom_span)),
                                "TWO-HOLE SPAN MISMATCH",
                            ));
                            if origin_mode == "hole_a" || origin_mode == "boss_a" {
                                lines.push(fmt_inline_comment(is_siemens, "#101=#131", "ORIGIN FEATURE A X"));
                                lines.push(fmt_inline_comment(is_siemens, "#102=#132", "ORIGIN FEATURE A Y"));
                            } else {
                                lines.push(fmt_inline_comment(is_siemens, "#101=[#131+#133]/2.", "MIDPOINT X"));
                                lines.push(fmt_inline_comment(is_siemens, "#102=[#132+#134]/2.", "MIDPOINT Y"));
                            }
                            lines.push("#189=ATAN[#134-#132]/[#133-#131]".into());
                            lines.push(format!("G10 L2 P{} X#101 Y#102", p_num));
                            lines.push(wo.to_string());
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                "G68 X0. Y0. R#189",
                                "ENABLE TWO-HOLE COORD ROTATION",
                            ));
                        }
                        "rect_web" | "rect_pocket" => {
                            let w = mv.meta["w_mm"].as_f64().unwrap_or(60.0);
                            let h = mv.meta["h_mm"].as_f64().unwrap_or(40.0);
                            let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.05);
                            let tag = if cycle == "rect_web" { "WEB" } else { "POCKET" };
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                &format!("G65 P9812 X{} H{} S{}", fmt_num(w), fmt_num(tol), wo_num),
                                &format!("{tag} X"),
                            ));
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                &format!("G65 P9812 Y{} H{} S{}", fmt_num(h), fmt_num(tol), wo_num),
                                &format!("{tag} Y"),
                            ));
                        }
                        "slot_center" => {
                            let w = mv.meta["w_mm"].as_f64().unwrap_or(12.0);
                            let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.05);
                            let axis = mv.meta["slot_axis"].as_str().unwrap_or("x");
                            let word = if axis.eq_ignore_ascii_case("y") { "X" } else { "Y" };
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                &format!("G65 P9812 {}{} H{} S{}", word, fmt_num(w), fmt_num(tol), wo_num),
                                "SLOT CENTER",
                            ));
                        }
                        "arc_three_point" => {
                            let dia = mv.meta["dia_mm"].as_f64().unwrap_or(40.0);
                            let a_deg = mv.meta["start_deg"].as_f64().unwrap_or(-60.0);
                            let sweep = mv.meta["sweep_deg"].as_f64().unwrap_or(120.0);
                            let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.05);
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                &format!(
                                    "G65 P9823 D{} A{} B{} C{} H{} S{}",
                                    fmt_num(dia),
                                    fmt_num(a_deg),
                                    fmt_num(a_deg + sweep * 0.5),
                                    fmt_num(a_deg + sweep),
                                    fmt_num(tol),
                                    wo_num
                                ),
                                "3-PT ARC",
                            ));
                        }
                        "edge_angle" | "slot_angle" => {
                            let x_half = mv.meta["span_half_mm"].as_f64().unwrap_or(80.0);
                            let y_edge = mv.meta["edge_y_mm"].as_f64().or(mv.y).unwrap_or(80.0);
                            let z_edge = mv.meta["z_edge_mm"].as_f64().or(mv.z).unwrap_or(-4.0);
                            let lbl = if cycle == "slot_angle" { "SLOT ANGLE PROBE" } else { "2-PT ANGLE PROBE" };
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                &format!(
                                    "G65 P9843 X{} Y{} Z{}",
                                    fmt_num(x_half),
                                    fmt_num(y_edge),
                                    fmt_num(z_edge)
                                ),
                                lbl,
                            ));
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                "G68 X0. Y0. R#189",
                                "ENABLE COORD ROTATION",
                            ));
                        }
                        "two_slots_a" => {
                            let sw = mv.meta["slot_w_mm"].as_f64().unwrap_or(10.0);
                            let sl = mv.meta["slot_len_mm"].as_f64().unwrap_or(40.0);
                            let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.05);
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                &format!("G65 P9812 X{} H{}", fmt_num(sw), fmt_num(tol)),
                                "SLOT A X CENTER",
                            ));
                            lines.push(fmt_inline_comment(is_siemens, "#131=#135", "STORE SLOT A X"));
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                &format!("G65 P9812 Y{} H{}", fmt_num(sl), fmt_num(tol)),
                                "SLOT A Y CENTER",
                            ));
                            lines.push(fmt_inline_comment(is_siemens, "#132=#136", "STORE SLOT A Y"));
                        }
                        "two_slots_b" => {
                            let sw = mv.meta["slot_w_mm"].as_f64().unwrap_or(10.0);
                            let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.05);
                            let wo = mv.meta["work_offset"].as_str().unwrap_or(&setup.work_offset);
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                &format!("G65 P9812 X{} H{}", fmt_num(sw), fmt_num(tol)),
                                "SLOT B X CENTER",
                            ));
                            lines.push(fmt_inline_comment(is_siemens, "#133=#135", "STORE SLOT B X"));
                            lines.push(fmt_inline_comment(is_siemens, "#101=[#131+#133]/2.", "TWO-SLOT MIDPOINT X"));
                            lines.push(fmt_inline_comment(is_siemens, "#102=#132", "SLOT MIDPOINT Y"));
                            lines.push(format!("G10 L2 P{} X#101 Y#102", p_num));
                            lines.push(wo.to_string());
                        }
                        "x_web" => {
                            let w = mv.meta["w_mm"].as_f64().unwrap_or(100.0);
                            let ye = mv.meta["y_edge_mm"].as_f64().unwrap_or(50.0);
                            let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.05);
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                &format!("G65 P9812 X{} H{} S{}", fmt_num(w), fmt_num(tol), wo_num),
                                "FULL-DEPTH X-END WEB",
                            ));
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                &format!("G65 P9811 Y{} S{}", fmt_num(ye), wo_num),
                                "FIXED JAW Y REFERENCE",
                            ));
                        }
                        "end_wall" => {
                            let xe = mv.meta["x_edge_mm"].as_f64().unwrap_or(-50.0);
                            let ye = mv.meta["y_edge_mm"].as_f64().unwrap_or(50.0);
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                &format!("G65 P9811 X{} S{}", fmt_num(xe), wo_num),
                                "FULL-DEPTH END WALL X",
                            ));
                            lines.push(fmt_inline_comment(
                                is_siemens,
                                &format!("G65 P9811 Y{} S{}", fmt_num(ye), wo_num),
                                "FIXED JAW Y REFERENCE",
                            ));
                        }
                        "surface_z" | "shelf_z" | "parallels_z" => {
                            let z_surf = mv.meta["z_surface_mm"]
                                .as_f64()
                                .or(mv.z)
                                .unwrap_or(0.0);
                            let tol = mv.meta["tol_mm"].as_f64();
                            let q_ot = mv.meta["overtravel_mm"]
                                .as_f64()
                                .map(|v| format!(" Q{}", fmt_num(v)))
                                .unwrap_or_default();
                            if cycle == "shelf_z" {
                                lines.push(fmt_inline_comment(
                                    is_siemens,
                                    &format!(
                                        "G65 P9811 Z{} H{} S{}{}",
                                        fmt_num(z_surf),
                                        fmt_num(tol.unwrap_or(0.2)),
                                        wo_num,
                                        q_ot
                                    ),
                                    "SHELF Z",
                                ));
                            } else if cycle == "parallels_z" {
                                lines.push(fmt_inline_comment(
                                    is_siemens,
                                    &format!("G65 P9811 Z{} S{}{}", fmt_num(z_surf), wo_num, q_ot),
                                    "PARALLELS TOP Z REFERENCE",
                                ));
                            } else {
                                lines.push(format!(
                                    "G65 P9811 Z{} S{}{}",
                                    fmt_num(z_surf),
                                    wo_num,
                                    q_ot
                                ));
                            }
                        }
                        "off" => {
                            lines.push(fmt_inline_comment(is_siemens, "G65 P9833", "RENISHAW PROBE OFF"));
                            if let Some(z) = mv.z {
                                lines.push(format!("G00 Z{}", fmt_num(z)));
                            }
                        }
                        _ => {}
                    }
                    z_at_home = false;
                    modal.reset();
                }
                "check_tool" => {
                    if let Some(prev_sm) = active_smoothing.take() {
                        lines.push(prev_sm.off_cmd);
                    }
                    let tn = mv.meta["tool_name"].as_str().or(mv.tool_name.as_deref()).unwrap_or("TOOL");
                    let mode = mv.meta["mode"].as_str().unwrap_or("breakage");
                    let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.1);
                    let slot = slot_map.get(tn).copied().unwrap_or(active_slot);
                    let pk = slot.tool_number;
                    let h_num = slot.h_offset();
                    let note = format!(
                        "TOOL SETTER CHECK: {} MODE={} TOL={:.3}MM",
                        tn.to_ascii_uppercase(),
                        mode.to_ascii_uppercase(),
                        tol
                    );
                    emit_safe_home(&mut lines, safe_home_style, is_siemens);
                    z_at_home = true;
                    if is_siemens {
                        lines.push(fmt_ref_inline_comment(
                            true,
                            &format!("CYCLE982(1,{pk},1,{})", fmt_num(tol)),
                            &note,
                        ));
                        if has_active_tool {
                            lines.push("D1".into());
                        }
                    } else if is_okuma {
                        lines.push(fmt_ref_inline_comment(
                            false,
                            &format!("CALL OO30 PT={pk} PH={h_num}"),
                            &note,
                        ));
                    } else {
                        lines.push(fmt_ref_inline_comment(
                            false,
                            &format!("G65 P9858 T{pk} H{h_num}"),
                            &note,
                        ));
                    }
                    modal.reset();
                }
                "optional_stop" => {
                    if let Some(prev_sm) = active_smoothing.take() {
                        lines.push(prev_sm.off_cmd);
                    }
                    let reason = mv.meta["reason"].as_str().unwrap_or("OPERATOR TOOL CHECK");
                    if !z_at_home || is_siemens {
                        emit_safe_home(&mut lines, safe_home_style, is_siemens);
                        z_at_home = true;
                    }
                    lines.push(fmt_ref_inline_comment(is_siemens, "M01", reason));
                    if is_siemens && has_active_tool {
                        lines.push("D1".into());
                    }
                    modal.reset();
                }
                "inprocess_probe" => {
                    if let Some(prev_sm) = active_smoothing.take() {
                        lines.push(prev_sm.off_cmd);
                    }
                    crate::inprocess_probe::emit_inprocess_probe_gcode(
                        mv,
                        machine.dialect,
                        safe_home_style,
                        &slot_map,
                        active_slot,
                        has_active_tool,
                        &mut pending_g43_h,
                        &mut z_at_home,
                        &mut lines,
                    );
                    modal.reset();
                }
                "inprocess_probe_end" => {
                    crate::inprocess_probe::emit_inprocess_probe_end_gcode(
                        mv,
                        machine.dialect,
                        safe_home_style,
                        has_active_tool,
                        &mut z_at_home,
                        &mut lines,
                    );
                    modal.reset();
                }
                "g69_cancel" => {
                    lines.push(fmt_inline_comment(is_siemens, "G69", "CANCEL COORD ROTATION"));
                    modal.reset();
                }
                "g68_restore" => {
                    lines.push(fmt_inline_comment(
                        is_siemens,
                        "G68 X0. Y0. R#189",
                        "RESTORE COORD ROTATION",
                    ));
                    modal.reset();
                }
                "rapid" => {
                    if mv.z.is_some() {
                        z_at_home = false;
                    }
                    if let Some(h) = pending_g43_h {
                        // Standard crash-safe VMC startup after tool change at Z home:
                        // position XY FIRST while Z is at machine home, then combine G43 H.. with
                        // the Z rapid on the same block (prevents +Z soft-overtravel alarm on
                        // Mitsubishi M80 / ISO mills from standalone G43 H.. at Z home), then M08.
                        if mv.z.is_some() && mv.x.is_none() && mv.y.is_none() {
                            if let Some(next_mv) = setup.moves.get(mv_idx + 1) {
                                if next_mv.kind == "rapid"
                                    && next_mv.z.is_none()
                                    && (next_mv.x.is_some() || next_mv.y.is_some())
                                    && next_mv.step_index == mv.step_index
                                    && next_mv.step_title == mv.step_title
                                {
                                    let nfx = next_mv.x.map(fmt_num);
                                    let nfy = next_mv.y.map(fmt_num);
                                    let mut xy_w: Vec<String> = vec!["G00".to_string()];
                                    if let Some(ref s) = nfx {
                                        xy_w.push(format!("X{s}"));
                                        modal.x = Some(s.clone());
                                    }
                                    if let Some(ref s) = nfy {
                                        xy_w.push(format!("Y{s}"));
                                        modal.y = Some(s.clone());
                                    }
                                    modal.g_mode = Some(0);
                                    lines.push(xy_w.join(" "));

                                    let fz = fmt_num(mv.z.unwrap());
                                    lines.push(format!("G00 G43 H{h:02} Z{fz}"));
                                    modal.z = Some(fz);
                                    pending_g43_h = None;
                                    if let Some(pending_c) = pending_coolant_after_g43.take() {
                                        match pending_c {
                                            "air" => {
                                                lines.push(fmt_inline_comment(
                                                    is_siemens,
                                                    air_on.unwrap_or("M07"),
                                                    "AIR BLAST ON",
                                                ));
                                                air_active = true;
                                            }
                                            "mist" => {
                                                lines.push(fmt_inline_comment(
                                                    is_siemens,
                                                    "M07",
                                                    "MIST COOLANT ON",
                                                ));
                                                mist_active = true;
                                            }
                                            _ => {
                                                lines.push("M08".into());
                                                flood_active = true;
                                            }
                                        }
                                    }
                                    skip_next_xy_rapid = true;
                                    continue;
                                }
                            }
                            let fz = fmt_num(mv.z.unwrap());
                            lines.push(format!("G00 G43 H{h:02} Z{fz}"));
                            modal.g_mode = Some(0);
                            modal.z = Some(fz);
                            pending_g43_h = None;
                            if let Some(pending_c) = pending_coolant_after_g43.take() {
                                match pending_c {
                                    "air" => {
                                        lines.push(fmt_inline_comment(
                                            is_siemens,
                                            air_on.unwrap_or("M07"),
                                            "AIR BLAST ON",
                                        ));
                                        air_active = true;
                                    }
                                    "mist" => {
                                        lines.push(fmt_inline_comment(
                                            is_siemens,
                                            "M07",
                                            "MIST COOLANT ON",
                                        ));
                                        mist_active = true;
                                    }
                                    _ => {
                                        lines.push("M08".into());
                                        flood_active = true;
                                    }
                                }
                            }
                            continue;
                        } else if mv.z.is_some() {
                            let fx = mv.x.map(fmt_num);
                            let fy = mv.y.map(fmt_num);
                            let fz = fmt_num(mv.z.unwrap());
                            let mut w = vec!["G00".to_string(), "G43".to_string(), format!("H{h:02}")];
                            if let Some(ref s) = fx {
                                w.push(format!("X{s}"));
                                modal.x = Some(s.clone());
                            }
                            if let Some(ref s) = fy {
                                w.push(format!("Y{s}"));
                                modal.y = Some(s.clone());
                            }
                            w.push(format!("Z{fz}"));
                            modal.g_mode = Some(0);
                            modal.z = Some(fz);
                            lines.push(w.join(" "));
                            pending_g43_h = None;
                            if let Some(pending_c) = pending_coolant_after_g43.take() {
                                match pending_c {
                                    "air" => {
                                        lines.push(fmt_inline_comment(
                                            is_siemens,
                                            air_on.unwrap_or("M07"),
                                            "AIR BLAST ON",
                                        ));
                                        air_active = true;
                                    }
                                    "mist" => {
                                        lines.push(fmt_inline_comment(
                                            is_siemens,
                                            "M07",
                                            "MIST COOLANT ON",
                                        ));
                                        mist_active = true;
                                    }
                                    _ => {
                                        lines.push("M08".into());
                                        flood_active = true;
                                    }
                                }
                            }
                            continue;
                        }
                    }
                    if let Some(h) = pending_g43_reapply_h {
                        if let Some(z_val) = mv.z {
                            let fx = mv.x.map(fmt_num);
                            let fy = mv.y.map(fmt_num);
                            let fz = fmt_num(z_val);
                            let mut axis_words: Vec<String> = Vec::new();
                            if let Some(ref s) = fx {
                                if modal.x.as_deref() != Some(s.as_str()) {
                                    axis_words.push(format!("X{s}"));
                                }
                            }
                            if let Some(ref s) = fy {
                                if modal.y.as_deref() != Some(s.as_str()) {
                                    axis_words.push(format!("Y{s}"));
                                }
                            }
                            let z_changed = modal.z.as_deref() != Some(fz.as_str());
                            if z_changed || !axis_words.is_empty() {
                                if opts.prove_mode && need_prove_z_check {
                                    let prev_z = modal.z.as_deref().and_then(|s| s.parse::<f64>().ok());
                                    if prev_z.is_some_and(|pz| z_val < pz - 1e-4) {
                                        lines.push(fmt_prove_z_check_comment(is_siemens, z_val));
                                        need_prove_z_check = false;
                                    }
                                }
                                let mut w = vec!["G00".to_string(), "G43".to_string(), format!("H{h:02}")];
                                w.extend(axis_words);
                                w.push(format!("Z{fz}"));
                                modal.g_mode = Some(0);
                                if let Some(s) = fx { modal.x = Some(s); }
                                if let Some(s) = fy { modal.y = Some(s); }
                                modal.z = Some(fz);
                                lines.push(w.join(" "));
                                pending_g43_reapply_h = None;
                                if let Some(pending_c) = pending_coolant_after_g43.take() {
                                    match pending_c {
                                        "air" => {
                                            lines.push(fmt_inline_comment(
                                                is_siemens,
                                                air_on.unwrap_or("M07"),
                                                "AIR BLAST ON",
                                            ));
                                            air_active = true;
                                        }
                                        "mist" => {
                                            lines.push(fmt_inline_comment(
                                                is_siemens,
                                                "M07",
                                                "MIST COOLANT ON",
                                            ));
                                            mist_active = true;
                                        }
                                        _ => {
                                            lines.push("M08".into());
                                            flood_active = true;
                                        }
                                    }
                                }
                                continue;
                            }
                        }
                    }
                    let fx = mv.x.map(fmt_num);
                    let fy = mv.y.map(fmt_num);
                    let fz = mv.z.map(fmt_num);
                    let mut axis_words: Vec<String> = Vec::new();
                    if let Some(ref s) = fx {
                        if modal.x.as_deref() != Some(s.as_str()) {
                            axis_words.push(format!("X{s}"));
                        }
                    }
                    if let Some(ref s) = fy {
                        if modal.y.as_deref() != Some(s.as_str()) {
                            axis_words.push(format!("Y{s}"));
                        }
                    }
                    if let Some(ref s) = fz {
                        if modal.z.as_deref() != Some(s.as_str()) {
                            axis_words.push(format!("Z{s}"));
                        }
                    }
                    if !axis_words.is_empty() {
                        if opts.prove_mode && need_prove_z_check {
                            if let Some(z_val) = mv.z {
                                let prev_z = modal.z.as_deref().and_then(|s| s.parse::<f64>().ok());
                                if prev_z.is_some_and(|pz| z_val < pz - 1e-4) {
                                    lines.push(fmt_prove_z_check_comment(is_siemens, z_val));
                                    need_prove_z_check = false;
                                }
                            }
                        }
                        let mut w: Vec<String> = Vec::new();
                        if modal.g_mode != Some(0) {
                            w.push("G00".to_string());
                            modal.g_mode = Some(0);
                        }
                        w.extend(axis_words);
                        if let Some(s) = fx { modal.x = Some(s); }
                        if let Some(s) = fy { modal.y = Some(s); }
                        if let Some(s) = fz { modal.z = Some(s); }
                        lines.push(w.join(" "));
                    }
                }
                "linear" => {
                    z_at_home = false;
                    if is_haas && spindle_needs_restart && !spindle_running {
                        lines.push(format!("S{active_rpm} M03"));
                        spindle_running = true;
                        spindle_needs_restart = false;
                    }
                    let desired_sm = crate::cycle_opt::desired_smoothing_for_move(mv, &machine);
                    match (&active_smoothing, desired_sm) {
                        (Some(_), None) => {
                            if let Some(prev_sm) = active_smoothing.take() {
                                lines.push(prev_sm.off_cmd);
                            }
                        }
                        (None, Some(cmd)) => {
                            lines.push(cmd.on_cmd.clone());
                            active_smoothing = Some(cmd);
                        }
                        (Some(cur), Some(cmd)) if cur.on_cmd != cmd.on_cmd => {
                            lines.push(cmd.on_cmd.clone());
                            active_smoothing = Some(cmd);
                        }
                        _ => {}
                    }
                    let crc_cmd = mv.meta["crc"].as_str();
                    let force_crc_xy = crc_cmd.is_some();
                    let fx = mv.x.map(fmt_num);
                    let fy = mv.y.map(fmt_num);
                    let fz = mv.z.map(fmt_num);
                    let mut axis_words: Vec<String> = Vec::new();
                    if let Some(ref s) = fx {
                        if force_crc_xy || modal.x.as_deref() != Some(s.as_str()) {
                            axis_words.push(format!("X{s}"));
                        }
                    }
                    if let Some(ref s) = fy {
                        if force_crc_xy || modal.y.as_deref() != Some(s.as_str()) {
                            axis_words.push(format!("Y{s}"));
                        }
                    }
                    if let Some(ref s) = fz {
                        if modal.z.as_deref() != Some(s.as_str()) {
                            axis_words.push(format!("Z{s}"));
                        }
                    }
                    if !axis_words.is_empty() || crc_cmd.is_some() {
                        if opts.prove_mode && need_prove_z_check {
                            if let Some(z_val) = mv.z {
                                lines.push(fmt_prove_z_check_comment(is_siemens, z_val));
                                need_prove_z_check = false;
                            }
                        }
                        let mut w: Vec<String> = Vec::new();
                        if crc_cmd.is_some() || modal.g_mode != Some(1) {
                            w.push("G01".to_string());
                            modal.g_mode = Some(1);
                        }
                        if let Some(crc) = crc_cmd {
                            w.push(crc.to_string());
                            if matches!(crc, "G41" | "G42") && !is_siemens {
                                let d_num = mv
                                    .tool_name
                                    .as_deref()
                                    .and_then(|tn| slot_map.get(tn).copied())
                                    .unwrap_or(active_slot)
                                    .d_offset();
                                w.push(format!("D{d_num:02}"));
                            }
                        }
                        w.extend(axis_words);
                        if let Some(f) = mv.feed {
                            let fs = fmt_num(f);
                            if crc_cmd.is_some() || modal.f.as_deref() != Some(fs.as_str()) {
                                w.push(format!("F{fs}"));
                                modal.f = Some(fs);
                            }
                        }
                        if let Some(s) = fx { modal.x = Some(s); }
                        if let Some(s) = fy { modal.y = Some(s); }
                        if let Some(s) = fz { modal.z = Some(s); }
                        lines.push(w.join(" "));
                    }
                }
                "arc_cw" | "arc_ccw" => {
                    z_at_home = false;
                    if is_haas && spindle_needs_restart && !spindle_running {
                        lines.push(format!("S{active_rpm} M03"));
                        spindle_running = true;
                        spindle_needs_restart = false;
                    }
                    let desired_sm = crate::cycle_opt::desired_smoothing_for_move(mv, &machine);
                    match (&active_smoothing, desired_sm) {
                        (Some(_), None) => {
                            if let Some(prev_sm) = active_smoothing.take() {
                                lines.push(prev_sm.off_cmd);
                            }
                        }
                        (None, Some(cmd)) => {
                            lines.push(cmd.on_cmd.clone());
                            active_smoothing = Some(cmd);
                        }
                        (Some(cur), Some(cmd)) if cur.on_cmd != cmd.on_cmd => {
                            lines.push(cmd.on_cmd.clone());
                            active_smoothing = Some(cmd);
                        }
                        _ => {}
                    }
                    let is_cw = (mv.kind == "arc_cw") ^ flip_arcs;
                    let code_num = if is_cw { 2u8 } else { 3u8 };
                    let code = if code_num == 2 { "G02" } else { "G03" };
                    let mut w = vec![code.to_string()];
                    let fx = mv.x.map(fmt_num);
                    let fy = mv.y.map(fmt_num);
                    let fz = mv.z.map(fmt_num);
                    let x_changed = fx.as_ref().is_some_and(|s| modal.x.as_deref() != Some(s.as_str()));
                    let y_changed = fy.as_ref().is_some_and(|s| modal.y.as_deref() != Some(s.as_str()));
                    let z_changed = fz.as_ref().is_some_and(|s| modal.z.as_deref() != Some(s.as_str()));
                    // On full 360-deg planar circles (or explicit helical thread turns), emit X/Y explicitly
                    let force_xy = !x_changed
                        && !y_changed
                        && (!z_changed || mv.meta["force_xy"].as_bool() == Some(true));
                    if let Some(s) = fx {
                        if x_changed || force_xy {
                            w.push(format!("X{s}"));
                        }
                        modal.x = Some(s);
                    }
                    if let Some(s) = fy {
                        if y_changed || force_xy {
                            w.push(format!("Y{s}"));
                        }
                        modal.y = Some(s);
                    }
                    if let Some(s) = fz {
                        if z_changed {
                            w.push(format!("Z{s}"));
                        }
                        modal.z = Some(s);
                    }
                    if let Some(i) = mv.i { w.push(format!("I{}", fmt_num(i))); }
                    if let Some(j) = mv.j { w.push(format!("J{}", fmt_num(j))); }
                    if let Some(r) = mv.r { w.push(format!("R{}", fmt_num(r))); }
                    if let Some(f) = mv.feed {
                        let fs = fmt_num(f);
                        if modal.f.as_deref() != Some(fs.as_str()) {
                            w.push(format!("F{fs}"));
                            modal.f = Some(fs);
                        }
                    }
                    modal.g_mode = Some(code_num);
                    lines.push(w.join(" "));
                }
                "cycle_drill" => {
                    if is_haas && spindle_needs_restart && !spindle_running {
                        lines.push(format!("S{active_rpm} M03"));
                        spindle_running = true;
                        spindle_needs_restart = false;
                    }
                    if let Some(prev_sm) = active_smoothing.take() {
                        lines.push(prev_sm.off_cmd);
                    }
                    if opts.prove_mode && need_prove_z_check {
                        let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(2.0);
                        lines.push(fmt_prove_z_check_comment(is_siemens, r_plane));
                        need_prove_z_check = false;
                    }
                    if emit_siemens_native {
                        if let Some((cycle_sig, req_feed, r_plane)) =
                            build_siemens_mcall(mv, active_rpm)
                        {
                            if let Some(f) = req_feed {
                                lines.push(format!("F{}", fmt_num(f)));
                            }
                            lines.push(cycle_sig);
                            let gx = mv.x.map(fmt_num).or_else(|| modal.x.clone()).unwrap_or_else(|| "0.".into());
                            let gy = mv.y.map(fmt_num).or_else(|| modal.y.clone()).unwrap_or_else(|| "0.".into());
                            lines.push(format!("G00 X{gx} Y{gy}"));
                            lines.push("MCALL".into());
                            modal.reset();
                            modal.z = Some(fmt_num(r_plane));
                            continue;
                        }
                    }
                    let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(2.0);
                    let retract_z = mv.meta["retract_z_mm"].as_f64().unwrap_or(r_plane);
                    let use_g99 = mv.meta["return_plane"].as_str() == Some("G99");
                    let cycle_ret_z = if use_g99 { r_plane } else { retract_z };
                    let ret_gcode = if use_g99 { "G99" } else { "G98" };
                    let z_bot = mv.z.unwrap_or(-5.0);
                    let f = mv.feed.unwrap_or(300.0);
                    let dwell = mv.meta["dwell_seconds"].as_f64().filter(|&d| d > 0.0);
                    let gx = mv.x.map(fmt_num).or_else(|| modal.x.clone()).unwrap_or_else(|| "0.".into());
                    let gy = mv.y.map(fmt_num).or_else(|| modal.y.clone()).unwrap_or_else(|| "0.".into());
                    if let Some(sig) = build_iso_drill_cycle_sig(mv, is_okuma, machine.dialect) {
                        if is_okuma {
                            lines.push(format!("G71 Z{}", fmt_num(cycle_ret_z)));
                            let gcode = if dwell.is_some() { "G82" } else { "G81" };
                            let p_str = dwell.map(|d| format!(" {}", format_cycle_dwell_p(machine.dialect, d))).unwrap_or_default();
                            lines.push(format!(
                                "{gcode} X{gx} Y{gy} Z{} R{}{p_str} F{} M53",
                                fmt_num(z_bot),
                                fmt_num(r_plane),
                                fmt_num(f)
                            ));
                        } else {
                            let gcode = if dwell.is_some() { "G82" } else { "G81" };
                            let p_str = dwell.map(|d| format!(" {}", format_cycle_dwell_p(machine.dialect, d))).unwrap_or_default();
                            lines.push(format!(
                                "{ret_gcode} {gcode} X{gx} Y{gy} Z{} R{}{p_str} F{}",
                                fmt_num(z_bot),
                                fmt_num(r_plane),
                                fmt_num(f)
                            ));
                        }
                        active_iso_cycle = Some((sig, cycle_ret_z));
                        modal.x = Some(gx);
                        modal.y = Some(gy);
                        modal.z = Some(fmt_num(cycle_ret_z));
                        modal.f = Some(fmt_num(f));
                        z_at_home = false;
                    } else {
                        lines.push(format!("G00 Z{}", fmt_num(r_plane)));
                        lines.push(format!("G01 Z{} F{}", fmt_num(z_bot), fmt_num(f)));
                        if let Some(dw) = dwell {
                            lines.push(format_dwell(machine.dialect, dw));
                        }
                        lines.push(format!("G00 Z{}", fmt_num(r_plane)));
                        modal.reset();
                        z_at_home = false;
                    }
                }
                "cycle_peck" => {
                    if is_haas && spindle_needs_restart && !spindle_running {
                        lines.push(format!("S{active_rpm} M03"));
                        spindle_running = true;
                        spindle_needs_restart = false;
                    }
                    if let Some(prev_sm) = active_smoothing.take() {
                        lines.push(prev_sm.off_cmd);
                    }
                    if opts.prove_mode && need_prove_z_check {
                        let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(2.0);
                        lines.push(fmt_prove_z_check_comment(is_siemens, r_plane));
                        need_prove_z_check = false;
                    }
                    if emit_siemens_native {
                        if let Some((cycle_sig, req_feed, r_plane)) =
                            build_siemens_mcall(mv, active_rpm)
                        {
                            if let Some(f) = req_feed {
                                lines.push(format!("F{}", fmt_num(f)));
                            }
                            lines.push(cycle_sig);
                            let gx = mv.x.map(fmt_num).or_else(|| modal.x.clone()).unwrap_or_else(|| "0.".into());
                            let gy = mv.y.map(fmt_num).or_else(|| modal.y.clone()).unwrap_or_else(|| "0.".into());
                            lines.push(format!("G00 X{gx} Y{gy}"));
                            lines.push("MCALL".into());
                            modal.reset();
                            modal.z = Some(fmt_num(r_plane));
                            z_at_home = false;
                            continue;
                        }
                    }
                    let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(2.0);
                    let retract_z = mv.meta["retract_z_mm"].as_f64().unwrap_or(r_plane);
                    let use_g99 = mv.meta["return_plane"].as_str() == Some("G99");
                    let cycle_ret_z = if use_g99 { r_plane } else { retract_z };
                    let ret_gcode = if use_g99 { "G99" } else { "G98" };
                    let z_bot = mv.z.unwrap_or(-10.0);
                    let peck = mv.meta["peck_mm"].as_f64().unwrap_or(3.0).max(0.5);
                    let f = mv.feed.unwrap_or(300.0);
                    let gx = mv.x.map(fmt_num).or_else(|| modal.x.clone()).unwrap_or_else(|| "0.".into());
                    let gy = mv.y.map(fmt_num).or_else(|| modal.y.clone()).unwrap_or_else(|| "0.".into());
                    let peck_gcode = crate::cycle_opt::peck_mode_from_move(mv).iso_gcode();
                    if let Some(sig) = build_iso_drill_cycle_sig(mv, is_okuma, machine.dialect) {
                        if is_okuma {
                            lines.push(format!("G71 Z{}", fmt_num(cycle_ret_z)));
                            lines.push(format!(
                                "{peck_gcode} X{gx} Y{gy} Z{} R{} Q{} F{} M53",
                                fmt_num(z_bot),
                                fmt_num(r_plane),
                                fmt_num(peck),
                                fmt_num(f)
                            ));
                        } else {
                            lines.push(format!(
                                "{ret_gcode} {peck_gcode} X{gx} Y{gy} Z{} R{} Q{} F{}",
                                fmt_num(z_bot),
                                fmt_num(r_plane),
                                fmt_num(peck),
                                fmt_num(f)
                            ));
                        }
                        active_iso_cycle = Some((sig, cycle_ret_z));
                        modal.x = Some(gx);
                        modal.y = Some(gy);
                        modal.z = Some(fmt_num(cycle_ret_z));
                        modal.f = Some(fmt_num(f));
                        z_at_home = false;
                    } else {
                        let z_top_cut = mv.meta["z_top_mm"].as_f64().unwrap_or(r_plane);
                        lines.push(format!("G00 Z{}", fmt_num(r_plane)));
                        let mut z_cur = z_top_cut;
                        let mut first_peck = true;
                        while z_cur > z_bot + 1e-6 {
                            let z_next = (z_cur - peck).max(z_bot);
                            if first_peck {
                                lines.push(format!("G01 Z{} F{}", fmt_num(z_next), fmt_num(f)));
                                first_peck = false;
                            } else {
                                lines.push(format!("G00 Z{}", fmt_num((z_cur + 0.5).min(r_plane))));
                                lines.push(format!("G01 Z{}", fmt_num(z_next)));
                            }
                            lines.push(format!("G00 Z{}", fmt_num(r_plane)));
                            z_cur = z_next;
                        }
                        modal.reset();
                        z_at_home = false;
                    }
                }
                "cycle_tap" => {
                    z_at_home = false;
                    if is_haas && spindle_needs_restart && !spindle_running {
                        lines.push(format!("S{active_rpm} M03"));
                        spindle_running = true;
                        spindle_needs_restart = false;
                    }
                    if let Some(prev_sm) = active_smoothing.take() {
                        lines.push(prev_sm.off_cmd);
                    }
                    if opts.prove_mode && need_prove_z_check {
                        let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(2.0);
                        lines.push(fmt_prove_z_check_comment(is_siemens, r_plane));
                        need_prove_z_check = false;
                    }
                    if emit_siemens_native || rigid_tap_style == RigidTapStyle::SiemensCycle84 {
                        if let Some((cycle_sig, _, r_plane)) = build_siemens_mcall(mv, active_rpm) {
                            lines.push(cycle_sig);
                            let gx = mv.x.map(fmt_num).or_else(|| modal.x.clone()).unwrap_or_else(|| "0.".into());
                            let gy = mv.y.map(fmt_num).or_else(|| modal.y.clone()).unwrap_or_else(|| "0.".into());
                            lines.push(format!("G00 X{gx} Y{gy}"));
                            lines.push("MCALL".into());
                            modal.reset();
                            modal.z = Some(fmt_num(r_plane));
                            continue;
                        }
                    }
                    let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(2.0);
                    let peck = mv.meta["peck_mm"].as_f64().unwrap_or(0.0);
                    let rpm = mv.spindle_rpm.map(|r| r.round() as i64).unwrap_or(active_rpm);
                    let pitch = mv.meta["pitch_mm"]
                        .as_f64()
                        .unwrap_or_else(|| mv.feed.unwrap_or(rpm as f64) / (rpm.max(1) as f64));
                    lines.push(format!("G00 Z{}", fmt_num(r_plane)));
                    lines.push("G94".into());
                    let q_word = if peck > 0.0 {
                        format!(" Q{}", fmt_num(peck))
                    } else {
                        String::new()
                    };
                    match rigid_tap_style {
                        RigidTapStyle::FanucM29 => {
                            lines.push(format!("M29 S{rpm}"));
                            lines.push(format!(
                                "G99 G84 Z{} R{}{q_word} F{}",
                                fmt_num(mv.z.unwrap_or(-10.0)),
                                fmt_num(r_plane),
                                fmt_num(mv.feed.unwrap_or((rpm as f64) * pitch))
                            ));
                        }
                        RigidTapStyle::HaasDirectG84 => {
                            lines.push(format!(
                                "G99 G84 Z{} R{}{q_word} F{}",
                                fmt_num(mv.z.unwrap_or(-10.0)),
                                fmt_num(r_plane),
                                fmt_num(mv.feed.unwrap_or((rpm as f64) * pitch))
                            ));
                        }
                        RigidTapStyle::MitsubishiCommaR1 => {
                            lines.push(format!(
                                "G99 G84 Z{} R{}{q_word} F{} ,R1 S{rpm} ,S{rpm}",
                                fmt_num(mv.z.unwrap_or(-10.0)),
                                fmt_num(r_plane),
                                fmt_num(pitch)
                            ));
                        }
                        RigidTapStyle::SiemensCycle84 => {
                            lines.push(format!(
                                "MCALL CYCLE84({}, {}, 2., {}, , 0., 3, , {}, 0., {rpm}., {rpm}.)",
                                fmt_num(r_plane),
                                fmt_num(0.0),
                                fmt_num(mv.z.unwrap_or(-10.0)),
                                fmt_num(pitch)
                            ));
                            lines.push("MCALL".into());
                        }
                        RigidTapStyle::BrotherG77 => {
                            let mut cmd = format!(
                                "G99 G77 Z{} R{} I{}",
                                fmt_num(mv.z.unwrap_or(-10.0)),
                                fmt_num(r_plane),
                                fmt_num(pitch)
                            );
                            if peck > 0.0 {
                                cmd.push_str(&format!(" Q{}", fmt_num(peck)));
                            }
                            cmd.push_str(&format!(" S{rpm}"));
                            lines.push(cmd);
                        }
                        RigidTapStyle::OkumaG284 => {
                            lines.push(format!("G71 Z{}", fmt_num(r_plane)));
                            lines.push(format!(
                                "G284 Z{} R{} F{} M53",
                                fmt_num(mv.z.unwrap_or(-10.0)),
                                fmt_num(r_plane),
                                fmt_num(mv.feed.unwrap_or((rpm as f64) * pitch))
                            ));
                        }
                    }
                    lines.push("G80".into());
                    modal.reset();
                }
                _ => {}
            }
        }

        if active_mcall.is_some() {
            lines.push("MCALL".into());
        }
        if active_iso_cycle.is_some() {
            lines.push("G80".into());
        }

        if let Some((si, st, src_ln, start_ln, tools)) = cur_step.take() {
            entries.push(TraceEntry {
                setup_index: setup.index,
                setup_title: setup.title.clone(),
                step_index: si,
                step_title: st,
                source_line: src_ln,
                gcode_start_line: start_ln,
                gcode_end_line: lines.len(),
                tools,
            });
        }

        if let Some(prev_sm) = active_smoothing.take() {
            lines.push(prev_sm.off_cmd);
        }
        if tsc_active {
            if let Some(off_m) = tsc_off {
                if off_m != "M09" {
                    lines.push(fmt_inline_comment(
                        is_siemens,
                        off_m,
                        "THROUGH-SPINDLE COOLANT OFF",
                    ));
                } else {
                    lines.push("M09".into());
                }
            } else {
                lines.push("M09".into());
            }
        }
        if air_active {
            if let Some(off_m) = air_off {
                if off_m != "M09" {
                    lines.push(fmt_inline_comment(is_siemens, off_m, "AIR BLAST OFF"));
                } else {
                    lines.push("M09".into());
                }
            } else {
                lines.push("M09".into());
            }
        }
        if is_okuma {
            lines.push("G53".into());
        } else if is_brother {
            lines.push("G49".into());
        }
        if !z_at_home || is_siemens {
            emit_safe_home(&mut lines, safe_home_style, true);
        }
        if cancels_g52 {
            lines.push("G52 X0. Y0. Z0.".into());
        }
        if is_siemens && g52_shift.is_some() {
            lines.push("TRANS ; CANCEL LOCAL WORK SHIFT".into());
        }
        for hook in &machine.hooks.program_footer_lines {
            lines.push(hook.clone());
        }
        if is_okuma {
            lines.push("M02".into());
            lines.push("%".into());
        } else {
            lines.push("M30".into());
            if !is_siemens && emit_tape_percent {
                lines.push("%".into());
            }
        }

        sanitize_lines_in_place(&mut lines, machine.dialect);
        setup_nc.insert(format!("setup_{}", setup.index), format!("{}\n", lines.join("\n")));
    }

    Ok((
        setup_nc,
        SourceMap {
            program_name: plan.program_name.clone(),
            controller: controller.into(),
            entries,
        },
    ))
}

fn format_dwell(dialect: ControllerDialect, seconds: f64) -> String {
    match dialect {
        ControllerDialect::MitsubishiM80 | ControllerDialect::Siemens840d => {
            format!("G04 X{}", fmt_num(seconds))
        }
        _ => format!("G04 P{}", (seconds * 1000.0).round() as i64),
    }
}

fn emit_soft_jaw_subprogram(
    sj: &SoftJawSpec,
    prog_num: u32,
    setup_index: usize,
    work_offset: &str,
    controller: &str,
    dialect: ControllerDialect,
    slot_map: &HashMap<String, ToolSlot>,
    emit_tape_percent: bool,
) -> String {
    let tname = sj.tool_name.as_deref().unwrap_or("SOFT_JAW_EM");
    let slot = slot_map
        .get(tname)
        .copied()
        .unwrap_or_else(|| ToolSlot::simple(1));
    let t_num = slot.tool_number;
    let h_num = slot.h_offset();
    let plunge_feed = (sj.feed_mm_min * 0.4).max(100.0);

    let mut lines: Vec<String> = Vec::new();
    if emit_tape_percent {
        lines.push("%".into());
    }
    lines.push(format!(
        "O{prog_num:04} (SOFT JAW POCKET SETUP {setup_index} - {})",
        comment(&sj.contour_name)
    ));
    lines.push(format!(
        "(GENERATED BY CLEARNC V1 - SOFT JAW SUB-PROGRAM - {})",
        controller.to_ascii_uppercase()
    ));
    lines.push("G21 G17 G40 G49 G80 G90 G94".into());
    if dialect == ControllerDialect::MitsubishiM80 {
        lines.push("G52 X0. Y0. Z0.".into());
    }
    lines.push(work_offset.to_string());
    lines.push("G91 G28 Z0.".into());
    lines.push("G90".into());
    lines.push(format!("T{t_num:02} M06 ({})", comment(tname)));
    lines.push(format!("S{} M03", sj.spindle_rpm.round() as i64));

    if !sj.pocket_points.is_empty() {
        let mut z_cur = 0.0;
        let z_bot = -sj.pocket_depth_mm.abs();
        let step_down = sj.step_down_mm.max(0.2);
        let mut first_pass = true;
        while z_cur > z_bot + 1e-6 {
            let z_next = (z_cur - step_down).max(z_bot);
            let p0 = sj.pocket_points[0];
            if first_pass {
                lines.push(format!("G00 X{} Y{}", fmt_num(p0.0), fmt_num(p0.1)));
                lines.push(format!("G00 G43 H{h_num:02} Z{}", fmt_num(sj.retract_z_mm)));
                lines.push("M08".into());
                first_pass = false;
            }
            lines.push(format!("G00 Z{}", fmt_num(z_cur + sj.clearance_z_mm)));
            lines.push(format!("G01 Z{} F{}", fmt_num(z_next), fmt_num(plunge_feed)));
            for &(px, py) in &sj.pocket_points[1..] {
                lines.push(format!(
                    "G01 X{} Y{} Z{} F{}",
                    fmt_num(px),
                    fmt_num(py),
                    fmt_num(z_next),
                    fmt_num(sj.feed_mm_min)
                ));
            }
            lines.push(format!(
                "G01 X{} Y{} Z{} F{}",
                fmt_num(p0.0),
                fmt_num(p0.1),
                fmt_num(z_next),
                fmt_num(sj.feed_mm_min)
            ));
            lines.push(format!("G00 Z{}", fmt_num(sj.retract_z_mm)));
            z_cur = z_next;
        }
    }

    lines.push("M09".into());
    lines.push("G91 G28 Z0.".into());
    lines.push("G90".into());
    lines.push("M05".into());
    if dialect == ControllerDialect::MitsubishiM80 {
        lines.push("G52 X0. Y0. Z0.".into());
    }
    lines.push("M30".into());
    if emit_tape_percent {
        lines.push("%".into());
    }
    sanitize_lines_in_place(&mut lines, dialect);
    format!("{}\n", lines.join("\n"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion::SetupMotion;
    use serde_json::json;

    fn make_setup_plan(setup_index: usize, work_offset: &str, moves: Vec<Move>) -> MotionPlan {
        MotionPlan {
            program_name: "Post_Mill3_Unit".into(),
            flavor: "mill_3axis".into(),
            material: "6061-T6".into(),
            tools_used: vec!["face_50".into(), "em_10".into()],
            tools_declared: vec!["face_50".into(), "em_10".into()],
            tool_declared_slots: HashMap::new(),
            setups: vec![SetupMotion {
                index: setup_index,
                title: format!("Op {setup_index} - Test"),
                orientation: if setup_index == 2 { "-Z".into() } else { "+Z".into() },
                work_offset: work_offset.into(),
                work_offsets: Vec::new(),
                station_order: None,
                g52_shift: None,
                datum_comments: Vec::new(),
                soft_jaw: None,
                flipped: setup_index == 2,
                setup_pause: None,
                engagement_opt: None,
                moves,
            }],
        }
    }

    #[test]
    fn checklist_wrapping_preserves_all_words_and_never_nests_parens() {
        let long_item = "1. Edge-finder inside D_SLOT_L & D_SLOT_R (tip radius cancels): touch outer X walls (verify span 99.05mm + tip dia) -> midpoint = G55 X0; touch both Y ends of D_SLOT_L (verify 80.00mm + tip dia) -> midpoint = G55 Y0";

        let iso_lines = fmt_wrapped_checklist_lines(false, long_item, 68);
        assert!(iso_lines.len() >= 3, "expected multi-line wrap, got: {iso_lines:?}");
        for (idx, line) in iso_lines.iter().enumerate() {
            assert!(
                line.len() <= 70,
                "ISO checklist line {idx} exceeded 70 chars ({}): {line}",
                line.len()
            );
            assert!(
                line.starts_with('(') && line.ends_with(')'),
                "ISO checklist line must be wrapped in single parens: {line}"
            );
            let inner = &line[1..line.len() - 1];
            assert!(
                !inner.contains('(') && !inner.contains(')'),
                "ISO checklist comment must never contain nested parens: {line}"
            );
            if idx > 0 {
                assert!(
                    inner.starts_with("  "),
                    "continuation line {idx} should be indented with two spaces: {line}"
                );
            }
        }
        let joined_iso = iso_lines
            .iter()
            .map(|l| l[1..l.len() - 1].trim())
            .collect::<Vec<_>>()
            .join(" ");
        for token in [
            "D_SLOT_L",
            "D_SLOT_R",
            "99.05MM",
            "MIDPOINT = G55 X0,",
            "80.00MM",
            "MIDPOINT = G55 Y0",
        ] {
            assert!(
                joined_iso.contains(token),
                "wrapped ISO checklist dropped '{token}':\n{joined_iso}"
            );
        }

        let siemens_lines = fmt_wrapped_checklist_lines(true, long_item, 68);
        assert_eq!(siemens_lines.len(), iso_lines.len());
        for (idx, line) in siemens_lines.iter().enumerate() {
            assert!(line.len() <= 70, "Siemens line {idx} exceeded 70 chars: {line}");
            assert!(line.starts_with("; "), "Siemens line must start with '; ': {line}");
            assert!(
                !line.contains('(') && !line.contains(')'),
                "Siemens comment must not contain parens: {line}"
            );
            if idx > 0 {
                assert!(
                    line.starts_with(";   "),
                    "Siemens continuation line should be indented: {line}"
                );
            }
        }

        // Oversized single token still wraps cleanly without dropping characters
        let giant = "A".repeat(100);
        let giant_lines = fmt_wrapped_checklist_lines(false, &giant, 68);
        assert_eq!(giant_lines.len(), 2);
        let recovered: String = giant_lines
            .iter()
            .map(|l| l[1..l.len() - 1].trim())
            .collect();
        assert_eq!(recovered, giant);
    }

    #[test]
    fn checklist_sanitizes_unicode_and_unsafe_symbols() {
        let raw = "2. Sweep Ø10.0mm bore (±0.05mm, ≤0.01mm TIR) at 180° → set G55 X0 | Y0 (XY + θ locked) — confirm";
        let lines = fmt_wrapped_checklist_lines(false, raw, 68);
        assert!(!lines.is_empty());
        let joined = lines
            .iter()
            .map(|l| l[1..l.len() - 1].trim())
            .collect::<Vec<_>>()
            .join(" ");

        assert!(joined.contains("DIA 10.0MM"), "expected Ø -> DIA: {joined}");
        assert!(joined.contains("+-0.05MM"), "expected ± -> +-: {joined}");
        assert!(joined.contains("MAX 0.01MM"), "expected ≤ -> MAX: {joined}");
        assert!(joined.contains("180 DEG"), "expected ° -> DEG: {joined}");
        assert!(joined.contains("TO SET G55 X0 / Y0"), "expected → and | sanitized: {joined}");
        assert!(joined.contains("XY + THETA LOCKED"), "expected θ -> THETA: {joined}");

        for line in &lines {
            assert!(line.is_ascii(), "line must be pure ASCII: {line}");
            let inner = &line[1..line.len() - 1];
            for ch in inner.chars() {
                assert!(
                    ch.is_ascii_uppercase()
                        || ch.is_ascii_digit()
                        || matches!(ch, ' ' | '.' | '_' | '/' | '+' | '-' | ':' | '=' | ','),
                    "unsafe char '{ch}' in checklist line: {line}"
                );
            }
        }
    }

    #[test]
    fn m00_pause_resets_z_at_home_for_following_tool_change_and_handles_start_of_setup() {
        let moves = vec![
            Move {
                kind: "pause".into(),
                step_index: 0,
                step_title: "Setup 2 Pre-Cut Checklist".into(),
                op_kind: "pause".into(),
                meta: json!({
                    "setup_pre_cut_pause": true,
                    "reason": "CONFIRM SETUP 2 CLAMPING AND G55 Z0 BEFORE CUTTING",
                    "checklist": [
                        "1. Flip 180° about X & seat finished rear wall flat against fixed vise jaw",
                        "2. Touch parallels top (under finished face) → set G55 Z0 = parallels + 12.000mm (±0.01mm)",
                        "3. Rough-center G55 X0/Y0 on Ø120mm stock (precision two-slot pickup will pause after carrier tab facing)"
                    ]
                }),
                ..Default::default()
            },
            Move {
                kind: "tool_change".into(),
                tool_name: Some("face_50".into()),
                step_index: 1,
                step_title: "Face Carrier Tab".into(),
                op_kind: "face_mill".into(),
                ..Default::default()
            },
            Move {
                kind: "spindle".into(),
                spindle_rpm: Some(1200.0),
                step_index: 1,
                step_title: "Face Carrier Tab".into(),
                op_kind: "face_mill".into(),
                ..Default::default()
            },
            Move {
                kind: "rapid".into(),
                x: Some(0.0),
                y: Some(0.0),
                z: Some(25.0),
                step_index: 1,
                step_title: "Face Carrier Tab".into(),
                op_kind: "face_mill".into(),
                ..Default::default()
            },
            Move {
                kind: "optional_stop".into(),
                step_index: 1,
                step_title: "Face Carrier Tab".into(),
                op_kind: "optional_stop".into(),
                meta: json!({ "reason": "CHECK INSERT" }),
                ..Default::default()
            },
            // Pause immediately after optional_stop (z_at_home is already true!)
            Move {
                kind: "pause".into(),
                step_index: 2,
                step_title: "Locate G55 Datum".into(),
                op_kind: "locate_datum".into(),
                meta: json!({
                    "reason": "CONFIRM G55 DATUM LOCATED BEFORE CUTTING OP 2",
                    "checklist": [
                        "1. Edge-finder inside D_SLOT_L & D_SLOT_R: touch outer X walls (span 99.05mm) -> G55 X0"
                    ]
                }),
                ..Default::default()
            },
            Move {
                kind: "tool_change".into(),
                tool_name: Some("em_10".into()),
                step_index: 3,
                step_title: "Finish Profile".into(),
                op_kind: "profile_outside".into(),
                ..Default::default()
            },
        ];

        let plan = make_setup_plan(2, "G55", moves);
        let (nc_map, _smap) = post_mill3(&plan, "mitsubishi_m80", None, 1001).expect("post failed");
        let nc = &nc_map["setup_2"];
        let nc_lines: Vec<&str> = nc.lines().collect();

        // 1. step_index == 0 must NOT emit "(STEP 0: ...)" — must emit clean setup header
        assert!(!nc.contains("(STEP 0:"), "must not emit STEP 0 header:\n{nc}");
        assert!(
            nc.contains("(SETUP 2 PRE-CUT CHECKLIST)"),
            "expected clean Setup 2 pre-cut header:\n{nc}"
        );

        // 2. Before start-of-setup M00: G55 active, NO spurious M09/M05, and exactly ONE G91 G28 Z0.
        let first_m00 = nc_lines
            .iter()
            .position(|l| l.starts_with("M00 "))
            .expect("missing start-of-setup M00");
        let g55_idx = nc_lines
            .iter()
            .position(|l| *l == "G55")
            .expect("missing G55");
        assert!(g55_idx < first_m00, "G55 must precede start-of-setup M00:\n{nc}");
        let before_first_m00 = &nc_lines[g55_idx + 1..first_m00];
        assert!(
            !before_first_m00.iter().any(|l| l.trim() == "M09" || l.trim() == "M05"),
            "must not emit spurious M09/M05 before start-of-setup M00: {before_first_m00:?}"
        );
        assert_eq!(
            before_first_m00.iter().filter(|l| **l == "G91 G28 Z0.").count(),
            1,
            "expected exactly one G91 G28 Z0. before start-of-setup M00: {before_first_m00:?}"
        );

        // 3. After start-of-setup M00: z_at_home was reset to false, so T01 M06 MUST emit G91 G28 Z0.
        let t01_idx = nc_lines
            .iter()
            .position(|l| l.starts_with("T01 M06"))
            .expect("missing T01 M06");
        let between_m00_and_t01 = &nc_lines[first_m00 + 1..t01_idx];
        assert_eq!(
            between_m00_and_t01.iter().filter(|l| **l == "G91 G28 Z0.").count(),
            1,
            "tool change after M00 must emit G91 G28 Z0. (operator may have jogged Z): {between_m00_and_t01:?}"
        );

        // 4. Between M01 (which already homed Z) and second M00: NO duplicate G91 G28 Z0.!
        let m01_idx = nc_lines
            .iter()
            .position(|l| l.starts_with("M01 "))
            .expect("missing M01");
        let second_m00 = nc_lines[m01_idx + 1..]
            .iter()
            .position(|l| l.starts_with("M00 "))
            .map(|o| m01_idx + 1 + o)
            .expect("missing second M00");
        let between_m01_and_m00 = &nc_lines[m01_idx + 1..second_m00];
        assert_eq!(
            between_m01_and_m00.iter().filter(|l| **l == "G91 G28 Z0.").count(),
            0,
            "must NOT emit duplicate G91 G28 Z0. before M00 when z_at_home is already true: {between_m01_and_m00:?}"
        );

        // 5. After second M00: T02 M06 MUST emit G91 G28 Z0. before ATC!
        let t02_idx = nc_lines
            .iter()
            .position(|l| l.starts_with("T02 M06"))
            .expect("missing T02 M06");
        let between_m00_and_t02 = &nc_lines[second_m00 + 1..t02_idx];
        assert_eq!(
            between_m00_and_t02.iter().filter(|l| **l == "G91 G28 Z0.").count(),
            1,
            "T02 M06 after M00 must emit safe G91 G28 Z0.: {between_m00_and_t02:?}"
        );

        // 6. Verify all checklist comments stayed <= 72 chars and preserved trailing text
        assert!(nc.contains("180 DEG"), "missing sanitized 180 DEG:\n{nc}");
        assert!(nc.contains("12.000MM"), "missing 12.000MM:\n{nc}");
        assert!(nc.contains("+-0.01MM"), "missing +-0.01MM:\n{nc}");
        assert!(nc.contains("DIA 120MM"), "missing DIA 120MM:\n{nc}");
        assert!(nc.contains("CARRIER TAB FACING"), "trailing checklist text truncated:\n{nc}");
        assert!(nc.contains("G55 X0"), "missing G55 X0:\n{nc}");
    }
}
