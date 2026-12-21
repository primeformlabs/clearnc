//! Companion One-Time Tool Setup G-code generator (`tool_setup_gcode`).
//!
//! When any used tool needs referencing (via `ToolSetupOptions`, `referenced: false`
//! individually, or block-level `tools { referenced: false ... }`), ClearNC emits a
//! dedicated, crash-safe one-time Tool Touch-Off / Referencing program alongside the
//! clean production G-code. Operators run this setup program once at job setup, then
//! run the production program non-stop for the entire batch.

use std::collections::HashMap;
use std::f64::consts::PI;

use crate::compiler_mill3::PickupMode;
use crate::expander::{EvalVal, ExpandedProgram};
use crate::gcode_sanitize::{
    format_inline_comment, sanitize_comment_body, sanitize_lines_in_place, truncate_comment_body,
    wrap_comment_lines,
};
use crate::machines::{
    self, ControllerDialect, HeadstockSide, MachineProfile, ToolMounting, TurretPosition,
};
use crate::motion::{MotionPlan, ToolSetupOptions, ToolSlot, ToolingMap};
use crate::turning_geom::{
    self, required_spindle_dir, resolve_effective_tool_hand, resolve_lathe_machine_layout,
    resolve_tool_mounting, TurningHand,
};

fn sanitize_comment(s: &str) -> String {
    let clean = sanitize_comment_body(s, ControllerDialect::MitsubishiM80);
    truncate_comment_body(&clean, 70)
}

fn push_comment(lines: &mut Vec<String>, dialect: ControllerDialect, text: &str) {
    let wrapped = wrap_comment_lines(text, dialect);
    if !wrapped.is_empty() {
        lines.extend(wrapped);
    }
}

fn push_m00(lines: &mut Vec<String>, dialect: ControllerDialect, text: &str) {
    lines.push(format_inline_comment("M00", text, dialect));
}

fn build_slot_map(plan: &MotionPlan, tooling_map: Option<&ToolingMap>) -> HashMap<String, ToolSlot> {
    plan.resolve_tool_slot_map(tooling_map)
}

fn setup_program_number(main_program_number: u32) -> u32 {
    // Keep strictly below O9000 to avoid Fanuc/Syntec/Haas protected OEM macro range.
    if main_program_number <= 7999 {
        main_program_number + 1000
    } else if main_program_number < 8999 {
        main_program_number + 1
    } else {
        8901
    }
}

fn siemens_setup_ident(name: &str) -> String {
    let mut out = String::new();
    let mut prev_us = false;
    for ch in name.to_ascii_uppercase().chars() {
        if ch.is_ascii_alphanumeric() {
            out.push(ch);
            prev_us = false;
        } else if !prev_us && !out.is_empty() {
            out.push('_');
            prev_us = true;
        }
        if out.len() >= 18 {
            break;
        }
    }
    let trimmed = out.trim_matches('_');
    let stem = if trimmed.is_empty() { "CLEARNC" } else { trimmed };
    format!("{stem}_TOOL_SETUP")
}

/// Resolve whether a tool is already referenced (skipped in the Tool Setup program)
/// using strict 4-level precedence:
/// 1. `tool_setup.tool_referenced_overrides.get(tname)` if present,
/// 2. Explicit `referenced` field on tool (or `tools` block) in `.cnc` source if declared,
/// 3. If `tool_setup.include_all_tools == true`, treat as `referenced = false` (include),
/// 4. Otherwise default to `referenced = true` (100% backward compatibility).
fn is_tool_referenced(
    prog: &ExpandedProgram,
    tname: &str,
    tool_setup: &ToolSetupOptions,
) -> bool {
    if let Some(&override_val) = tool_setup.tool_referenced_overrides.get(tname) {
        return override_val;
    }
    if let Some(explicit_val) = prog
        .tools
        .get(tname)
        .and_then(|tf| tf.get("referenced"))
        .and_then(EvalVal::as_bool)
    {
        return explicit_val;
    }
    if tool_setup.include_all_tools {
        return false;
    }
    true
}

fn is_turning_tool_type(tt: &str) -> bool {
    matches!(
        tt,
        "od_turn"
            | "id_bore"
            | "od_groove"
            | "id_groove"
            | "face_groove"
            | "od_thread"
            | "id_thread"
            | "part_off"
    )
}

fn is_centerline_lathe_tool(tt: &str) -> bool {
    matches!(
        tt,
        "twist_drill"
            | "center_drill"
            | "spot_drill"
            | "u_drill"
            | "indexable_drill"
            | "reamer"
            | "tap"
            | "rigid_tap"
            | "bar_stop"
    )
}

fn tool_uses_controller_tnrc(prog: &ExpandedProgram, tname: &str) -> bool {
    if let Some(tf) = prog.tools.get(tname) {
        if tf
            .get("comp_mode")
            .and_then(EvalVal::as_str)
            .is_some_and(|s| s.eq_ignore_ascii_case("controller"))
        {
            return true;
        }
    }
    for setup in &prog.setups {
        for step in &setup.steps {
            for op in &step.ops {
                if op.fields.get("tool").and_then(EvalVal::as_str) == Some(tname)
                    && op
                        .fields
                        .get("comp_mode")
                        .and_then(EvalVal::as_str)
                        .is_some_and(|s| s.eq_ignore_ascii_case("controller"))
                {
                    return true;
                }
            }
        }
    }
    false
}

fn is_jaw_stop_z_zero(prog: &ExpandedProgram) -> bool {
    if let Some(first) = prog.setups.first() {
        let z0 = first
            .datum
            .get("z_zero")
            .or_else(|| first.datum.get("z0"))
            .and_then(EvalVal::as_str)
            .unwrap_or("finished_front_face")
            .to_ascii_lowercase();
        return matches!(
            z0.as_str(),
            "jaw_stop" | "chuck_face" | "back_face" | "collet_face"
        );
    }
    false
}

fn infer_lathe_z_ref_label(prog: &ExpandedProgram) -> String {
    if is_jaw_stop_z_zero(prog) {
        return "CHUCK JAW STOP BACK FACE Z0".into();
    }
    "SKIMMED FRONT FACE Z0".into()
}

/// Detect existing hollow/tube/pre-bored inner diameter from `stock` block (`id`, `pre_bore`, `bore`).
fn extract_stock_id_mm(prog: &ExpandedProgram) -> f64 {
    prog.stock
        .get("id")
        .or_else(|| prog.stock.get("pre_bore"))
        .or_else(|| prog.stock.get("bore"))
        .and_then(EvalVal::as_qty)
        .map(|q| q.value)
        .filter(|&v| v > 0.0)
        .unwrap_or(0.0)
}

/// True when any setup uses a tailstock (via workholding or an explicit `tailstock` op/move).
fn program_uses_tailstock(prog: &ExpandedProgram, plan: &MotionPlan) -> bool {
    for setup in &prog.setups {
        if setup
            .workholding
            .get("tailstock_active")
            .and_then(EvalVal::as_bool)
            == Some(true)
        {
            return true;
        }
        if setup.workholding.contains_key("tailstock_center_z") {
            return true;
        }
        for step in &setup.steps {
            if step.ops.iter().any(|op| op.kind == "tailstock") {
                return true;
            }
        }
    }
    plan.setups
        .iter()
        .any(|s| s.moves.iter().any(|mv| mv.kind == "tailstock"))
}

/// Return `(setup_index, work_offset)` pairs for every setup that uses `tname`.
fn setups_using_tool(plan: &MotionPlan, tname: &str) -> Vec<(usize, String)> {
    let mut out = Vec::new();
    for s in &plan.setups {
        if s.moves
            .iter()
            .any(|mv| mv.tool_name.as_deref() == Some(tname))
        {
            out.push((s.index, s.work_offset.clone()));
        }
    }
    out
}

/// Conservative material-aware fixed setup RPM, feed rates (mm/rev), and OD radial skim DOC (mm).
/// Scales RPM safely against `stock_dia` so large bars stay within conservative dry surface-speed
/// caps (`<= 150 m/min` soft, `<= 90 m/min` carbon steel, `<= 65 m/min` stainless/hard) while
/// strictly respecting `<= 1200 RPM`, `job_max_rpm`, and `machine.kinematics.max_spindle_rpm`.
fn compute_setup_skim_params(
    prog: &ExpandedProgram,
    machine: &MachineProfile,
    is_hex_bar: bool,
    stock_dia: f64,
) -> (i64, f64, f64, f64) {
    let mat = prog.material.to_ascii_lowercase();
    let is_soft = [
        "6061", "7075", "2024", "alum", "brass", "c360", "bronze", "copper", "delrin", "pom",
        "acetal", "nylon", "ptfe", "plastic",
    ]
    .iter()
    .any(|k| mat.contains(k));
    let is_hard = [
        "304", "316", "17-4", "stainless", "ss304", "ss316", "ti-", "ti6", "titan", "inconel",
        "monel", "hastelloy", "d2", "h13", "m2", "4340",
    ]
    .iter()
    .any(|k| mat.contains(k));

    let (mut rpm, max_vc, mut od_feed, mut od_rad_doc): (f64, f64, f64, f64) = if is_soft {
        (
            if stock_dia > 80.0 { 800.0 } else { 1000.0 },
            150.0,
            0.12,
            0.50,
        )
    } else if is_hard {
        (600.0, 65.0, 0.10, 0.40)
    } else {
        (800.0, 90.0, 0.12, 0.50)
    };

    if is_hex_bar {
        rpm = rpm.min(600.0);
        od_feed = od_feed.min(0.10);
        od_rad_doc = od_rad_doc.min(0.40);
    }

    // Scale RPM safely against stock diameter to respect conservative dry surface speed cap.
    let vc_cap_rpm = (1000.0 * max_vc) / (PI * stock_dia.max(10.0));
    rpm = rpm.min(vc_cap_rpm);

    let job_max_rpm = prog
        .setups
        .first()
        .and_then(|s| s.safety.get("max_spindle"))
        .and_then(EvalVal::as_qty)
        .map(|q| q.value)
        .unwrap_or(2500.0);
    let hard_ceil = job_max_rpm
        .min(machine.kinematics.max_spindle_rpm as f64)
        .min(1200.0)
        .max(1.0);
    let floor_min = 100.0_f64.min(hard_ceil);
    // Floor to nearest 10 RPM so Vc never creeps above the material cap.
    let stepped = ((rpm.min(hard_ceil) / 10.0).floor() * 10.0).clamp(floor_min, hard_ceil);
    let clamped_rpm = stepped.round() as i64;

    let id_feed = 0.10_f64;
    (clamped_rpm, od_feed, id_feed, od_rad_doc)
}

/// Compute available bar stick-out and setup jaw safety buffer (minimum 15 mm from jaws).
fn compute_setup_jaw_bounds(prog: &ExpandedProgram) -> (f64, f64) {
    let stock_stick_out = prog
        .stock
        .get("stick_out")
        .and_then(EvalVal::as_qty)
        .map(|q| q.value);
    let stock_len = prog
        .stock
        .get("length")
        .and_then(EvalVal::as_qty)
        .map(|q| q.value);
    let jaw_face_z = prog
        .setups
        .first()
        .and_then(|s| s.workholding.get("jaw_face_z"))
        .and_then(EvalVal::as_qty)
        .map(|q| q.value);
    let jaw_clearance_from_front = jaw_face_z.and_then(|jfz| {
        if is_jaw_stop_z_zero(prog) || jfz > 0.0 {
            stock_len.map(|len| (len - jfz).max(0.0))
        } else {
            Some(jfz.abs())
        }
    });
    let avail_z = match (stock_stick_out, jaw_clearance_from_front) {
        (Some(a), Some(b)) => a.min(b),
        (Some(a), None) => a,
        (None, Some(b)) => b,
        (None, None) => 50.0,
    };
    let job_jaw_margin = prog
        .setups
        .first()
        .and_then(|s| s.safety.get("jaw_margin"))
        .and_then(EvalVal::as_qty)
        .map(|q| q.value)
        .unwrap_or(2.0);
    let setup_jaw_margin = job_jaw_margin.max(15.0);
    (avail_z, setup_jaw_margin)
}

/// Safe bounded axial OD skim length (6..=10 mm), or `None` when stick-out leaves insufficient jaw clearance.
fn compute_safe_od_skim_len(avail_z: f64, setup_jaw_margin: f64, face_doc: f64) -> Option<f64> {
    let max_skim = avail_z - face_doc - setup_jaw_margin;
    if max_skim >= 6.0 {
        Some(max_skim.min(10.0))
    } else {
        None
    }
}

/// Safe bounded axial ID skim length (6..=10 mm), bounded by both boring bar reach and jaw clearance.
fn compute_safe_id_skim_len(
    tf: &HashMap<String, EvalVal>,
    avail_z: f64,
    setup_jaw_margin: f64,
) -> Option<f64> {
    let max_reach = tf
        .get("max_reach")
        .and_then(EvalVal::as_qty)
        .map(|q| q.value)
        .unwrap_or(30.0);
    let reach_bound = (max_reach - 5.0).max(0.0);
    let jaw_bound = (avail_z - setup_jaw_margin).max(0.0);
    let max_id = reach_bound.min(jaw_bound);
    if max_id >= 6.0 {
        Some(max_id.min(10.0))
    } else {
        None
    }
}

/// Smart shop-floor sequencing priority for lathe setup across all dialects:
/// 0: primary right-hand OD turn (establishes skimmed face Z0 + reference OD)
/// 1: other OD turn (left-hand / neutral)
/// 2: centerline tools (pilot drills, U-drills, indexable drills before boring bars)
/// 3: ID boring bars
/// 4: fragile / thin-edge static tools (threading, grooving, face grooving, part-off)
/// 5: touch probes / other
fn lathe_setup_tool_priority(
    tf: &HashMap<String, EvalVal>,
    turret: TurretPosition,
    default_mounting: ToolMounting,
) -> u8 {
    let tt = tf.get("type").and_then(EvalVal::as_str).unwrap_or("od_turn");
    match tt {
        "od_turn" => {
            if resolve_effective_tool_hand(tf, turret, default_mounting) == TurningHand::Right {
                0
            } else {
                1
            }
        }
        "center_drill" | "spot_drill" | "twist_drill" | "u_drill" | "indexable_drill"
        | "reamer" | "tap" | "rigid_tap" | "bar_stop" => 2,
        "id_bore" => 3,
        "od_groove" | "face_groove" | "part_off" | "od_thread" | "id_groove" | "id_thread" => 4,
        _ => 5,
    }
}

fn tool_spindle_mcode(
    tf: &HashMap<String, EvalVal>,
    headstock: HeadstockSide,
    turret: TurretPosition,
    default_mounting: ToolMounting,
) -> &'static str {
    let hand = tf
        .get("hand")
        .and_then(EvalVal::as_str)
        .and_then(|h| TurningHand::parse(h).ok())
        .unwrap_or(TurningHand::Right);
    let mounting = resolve_tool_mounting(tf, default_mounting);
    if required_spindle_dir(headstock, turret, hand, mounting) == "ccw" {
        "M04"
    } else {
        "M03"
    }
}

fn infer_mill_z_ref_label(prog: &ExpandedProgram) -> String {
    if let Some(first) = prog.setups.first() {
        let z0 = first
            .datum
            .get("z_zero")
            .or_else(|| first.datum.get("z0"))
            .and_then(EvalVal::as_str)
            .unwrap_or("finished_top")
            .to_ascii_lowercase();
        return match z0.as_str() {
            "parallels" | "parallels_top" => "PARALLELS TOP OR REFERENCE GAUGE BLOCK Z0".into(),
            "subplate_top" => "SUBPLATE TOP OR REFERENCE GAUGE BLOCK Z0".into(),
            "stock_top" => "RAW STOCK TOP FACE OR TOOL PRESETTER BLOCK".into(),
            _ => "STOCK TOP / Z0 REFERENCE SURFACE OR GAUGE BLOCK".into(),
        };
    }
    "STOCK TOP OR REFERENCE GAUGE BLOCK".into()
}

/// Safe machine-home retract coordinates clamped within the machine's physical X/Z travel limits.
fn safe_home_xz(machine: &MachineProfile) -> (i64, i64) {
    let sx = if machine.kinematics.x_travel_mm > 0.0 {
        300.0_f64.min(machine.kinematics.x_travel_mm).round() as i64
    } else {
        300
    };
    let sz = if machine.kinematics.z_travel_mm > 0.0 {
        300.0_f64.min(machine.kinematics.z_travel_mm).round() as i64
    } else {
        300
    };
    (sx.max(100), sz.max(100))
}

fn emit_safe_home(
    lines: &mut Vec<String>,
    dialect: ControllerDialect,
    machine: &MachineProfile,
    is_lathe: bool,
    is_millturn: bool,
) {
    lines.push("M05".into());
    lines.push("M09".into());
    if is_millturn {
        match dialect {
            ControllerDialect::MazakEia => {
                // Mazak Integrex: NEVER emit G28 W0. (W is the sub-spindle axis!).
                lines.push("G91 G28 X0. Z0.".into());
                lines.push("G90".into());
            }
            ControllerDialect::OkumaOsp => {
                lines.push("G53".into());
                lines.push("G30 P1".into());
            }
            ControllerDialect::Siemens840d => {
                let (sx, sz) = safe_home_xz(machine);
                lines.push(format!("SUPA G00 X{sx}. Z{sz}. D0"));
            }
            ControllerDialect::HaasNgc => {
                lines.push("G53 G00 X0.".into());
                lines.push("G53 G00 Z0.".into());
            }
            _ => {
                lines.push("G91 G28 X0. Z0.".into());
                lines.push("G90".into());
            }
        }
        return;
    }
    if is_lathe {
        match dialect {
            ControllerDialect::Siemens840d => {
                let (sx, sz) = safe_home_xz(machine);
                lines.push(format!("SUPA G00 X{sx}. Z{sz}. D0"));
            }
            ControllerDialect::OkumaOsp => {
                let (sx, sz) = safe_home_xz(machine);
                lines.push(format!("G00 X{sx}. Z{sz}."));
            }
            ControllerDialect::HaasNgc => {
                lines.push("G53 G00 X0.".into());
                lines.push("G53 G00 Z0.".into());
            }
            _ => {
                lines.push("G28 U0.".into());
                lines.push("G28 W0.".into());
            }
        }
    } else {
        match dialect {
            ControllerDialect::Siemens840d => {
                lines.push("SUPA G00 Z0. D0".into());
            }
            ControllerDialect::OkumaOsp => {
                lines.push("G30 P1".into());
            }
            _ => {
                lines.push("G91 G28 Z0.".into());
                lines.push("G90".into());
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn emit_tool_select(
    lines: &mut Vec<String>,
    dialect: ControllerDialect,
    is_lathe: bool,
    is_millturn: bool,
    is_turning_tool: bool,
    cancel_offset: bool,
    tname: &str,
    slot: ToolSlot,
) {
    let st = slot.tool_number;
    let off = slot.h_offset();
    let label = sanitize_comment(tname);
    if is_millturn {
        match dialect {
            ControllerDialect::MazakEia => {
                // Mazak Integrex B-axis milling spindle ATC uses T{st:02} M06.
                lines.push(format!("T{st:02} M06 ({label})"));
            }
            ControllerDialect::OkumaOsp => {
                if is_turning_tool {
                    lines.push(format!(
                        "T00{st:02}00 ({label} - OFFSET 00 CANCELLED FOR SAFE SETUP)"
                    ));
                } else {
                    lines.push("G53 (CANCEL TOOL LENGTH OFFSET)".into());
                    lines.push(format!("T{st:02} M06 ({label})"));
                }
            }
            ControllerDialect::Siemens840d => {
                lines.push(format!(
                    "T{st} D0 M6 ; {label} - OFFSET D0 CANCELLED FOR SAFE SETUP"
                ));
            }
            _ => {
                lines.push(format!("T{st:02} M06 ({label})"));
            }
        }
        return;
    }
    if is_lathe {
        match dialect {
            ControllerDialect::Siemens840d => {
                if cancel_offset {
                    lines.push(format!(
                        "T{st} D0 ; {label} - OFFSET D0 CANCELLED FOR SAFE SETUP"
                    ));
                } else {
                    lines.push(format!("T{st} D1 ; {label}"));
                }
            }
            ControllerDialect::OkumaOsp => {
                if cancel_offset {
                    lines.push(format!(
                        "T00{st:02}00 ({label} - OFFSET 00 CANCELLED FOR SAFE SETUP)"
                    ));
                } else {
                    lines.push(format!("T{off:02}{st:02}{off:02} ({label})"));
                }
            }
            _ => {
                if cancel_offset {
                    lines.push(format!(
                        "T{st:02}00 ({label} - OFFSET 00 CANCELLED FOR SAFE SETUP)"
                    ));
                } else {
                    lines.push(format!("T{st:02}{off:02} ({label})"));
                }
            }
        }
    } else {
        match dialect {
            ControllerDialect::Siemens840d => {
                lines.push(format!("T{st} D1 M6 ; {label}"));
            }
            ControllerDialect::BrotherSpeedio => {
                lines.push(format!("G100 T{st} ({label})"));
            }
            _ => {
                lines.push(format!("T{st} M06 ({label})"));
            }
        }
    }
}

fn emit_feed_per_min(lines: &mut Vec<String>, dialect: ControllerDialect) {
    match dialect {
        ControllerDialect::Siemens840d | ControllerDialect::OkumaOsp => lines.push("G94".into()),
        _ => lines.push("G98".into()),
    }
}

fn emit_feed_per_rev(lines: &mut Vec<String>, dialect: ControllerDialect) {
    match dialect {
        ControllerDialect::Siemens840d | ControllerDialect::OkumaOsp => lines.push("G95".into()),
        _ => lines.push("G99".into()),
    }
}

fn emit_spindle_start(
    lines: &mut Vec<String>,
    dialect: ControllerDialect,
    setup_rpm: i64,
    m_dir: &str,
    comment: Option<&str>,
) {
    match dialect {
        ControllerDialect::Siemens840d => {
            let siemens_m = if m_dir == "M04" { "M4" } else { "M3" };
            lines.push(format!("LIMS={setup_rpm}"));
            if let Some(c) = comment {
                lines.push(format!(
                    "G97 S{setup_rpm} {siemens_m} ; {}",
                    sanitize_comment(c)
                ));
            } else {
                lines.push(format!("G97 S{setup_rpm} {siemens_m}"));
            }
        }
        _ => {
            lines.push(format!("G50 S{setup_rpm}"));
            if let Some(c) = comment {
                lines.push(format!(
                    "G97 S{setup_rpm} {m_dir} ({})",
                    sanitize_comment(c)
                ));
            } else {
                lines.push(format!("G97 S{setup_rpm} {m_dir}"));
            }
        }
    }
}

/// Emit a strictly incremental linear feed move in the dialect's native syntax:
/// - Syntec / Fanuc / Haas: `G01 U.. W.. F.. (...)`
/// - Siemens SINUMERIK: `G01 X=IC(..) Z=IC(..) F.. ; ...`
/// - Okuma OSP-L: `G91` + `G01 X.. Z.. F.. (...)` + immediate `G90` (modal `G90` ALWAYS restored).
fn emit_inc_linear(
    lines: &mut Vec<String>,
    dialect: ControllerDialect,
    du: Option<f64>,
    dw: Option<f64>,
    feed: f64,
    feed_prec: usize,
    comment: &str,
) {
    let f_str = if feed_prec == 0 {
        format!("F{feed:.0}.")
    } else {
        format!("F{feed:.*}", feed_prec)
    };
    let clean = sanitize_comment(comment);
    match dialect {
        ControllerDialect::Siemens840d => {
            let mut axes = String::new();
            if let Some(u) = du {
                axes.push_str(&format!(" X=IC({u:.3})"));
            }
            if let Some(w) = dw {
                axes.push_str(&format!(" Z=IC({w:.3})"));
            }
            lines.push(format!("G01{axes} {f_str} ; {clean}"));
        }
        ControllerDialect::OkumaOsp => {
            let mut axes = String::new();
            if let Some(u) = du {
                axes.push_str(&format!(" X{u:.3}"));
            }
            if let Some(w) = dw {
                axes.push_str(&format!(" Z{w:.3}"));
            }
            lines.push("G91".into());
            lines.push(format!("G01{axes} {f_str} ({clean})"));
            lines.push("G90".into());
        }
        _ => {
            let mut axes = String::new();
            if let Some(u) = du {
                axes.push_str(&format!(" U{u:.3}"));
            }
            if let Some(w) = dw {
                axes.push_str(&format!(" W{w:.3}"));
            }
            lines.push(format!("G01{axes} {f_str} ({clean})"));
        }
    }
}

fn target_offset_label(dialect: ControllerDialect, st: usize, h_off: usize) -> String {
    match dialect {
        ControllerDialect::Siemens840d => format!("T{st} D1"),
        _ => format!("OFFSET {h_off:02}"),
    }
}

/// Emit dialect- and tool-type-aware automatic tool-setter / probe cycle.
#[allow(clippy::too_many_arguments)]
fn emit_probe_tool_setter(
    lines: &mut Vec<String>,
    dialect: ControllerDialect,
    is_lathe_like: bool,
    is_lathe_tool: bool,
    tt: &str,
    tname: &str,
    st: usize,
    h_off: usize,
    tf: &HashMap<String, EvalVal>,
) {
    let label = sanitize_comment(tname);
    match dialect {
        ControllerDialect::Siemens840d => {
            if is_lathe_like && is_lathe_tool {
                let (mvar, kind_note) = if is_centerline_lathe_tool(tt) {
                    (2, "CENTERLINE DRILL Z-LENGTH")
                } else if matches!(tt, "od_groove" | "id_groove" | "face_groove" | "part_off") {
                    (101, "GROOVE / BLADE EDGE X+Z")
                } else {
                    (1, "TURNING TOOL X+Z")
                };
                push_comment(
                    lines,
                    dialect,
                    "SINUMERIK CYCLE982 TOOL PROBE - VERIFY _PRNUM=1 CALIBRATION AND NOMINAL TOOL GEOMETRY BEFORE RUN",
                );
                // CYCLE982(_MVAR, _KNUM=1, _PRNUM=1, _VMS=0, _NMSP=1, _FA=10, _TSA=2, _STA1=0, _CORA=0, _TZL=0)
                lines.push(format!(
                    "CYCLE982({mvar},1,1,0,1,10,2,0,0,0) ; AUTO TOOL-SETTER {kind_note} MEASURE {label}"
                ));
            } else {
                let (mvar, kind_note) = if matches!(
                    tt,
                    "flat_end_mill" | "face_mill" | "bull_nose_end_mill" | "t_slot_cutter" | "keyseat_cutter"
                ) {
                    (2, "LENGTH+RADIUS")
                } else {
                    (1, "LENGTH")
                };
                let dia = tf
                    .get("dia")
                    .and_then(EvalVal::as_qty)
                    .map(|q| q.value)
                    .unwrap_or(10.0);
                push_comment(
                    lines,
                    dialect,
                    &format!(
                        "SINUMERIK CYCLE971 MILL TOOL PROBE - VERIFY _PRNUM=1 CALIBRATION AND NOMINAL DIA {dia:.2}MM PRE-ENTRY"
                    ),
                );
                // CYCLE971(_MVAR, _TNAME=1, _DNO=1, _PRNUM=1, _FA=10, _TSA=2, _NMSP=1, _VMS=0)
                lines.push(format!(
                    "CYCLE971({mvar},1,1,1,10,2,1,0) ; AUTO TOOL-SETTER {kind_note} MEASURE {label}"
                ));
            }
        }
        ControllerDialect::HaasNgc => {
            if is_lathe_like && is_lathe_tool {
                push_comment(
                    lines,
                    dialect,
                    "HAAS NGC LATHE ATP PRESETTER ARM - VERIFY ARM CLEARANCE & CALIBRATION BEFORE RUN",
                );
                lines.push("M104 (EXTEND HAAS LATHE TOOL PRESETTER ARM)".into());
                push_comment(
                    lines,
                    dialect,
                    &format!(
                        "TOUCH-OFF T{st:02} {label} INTO OFFSET {h_off:02} VIA HAAS NGC ATP PROBE CYCLE [BUILDER-SPECIFIC OEM MACRO]"
                    ),
                );
                lines.push("M105 (RETRACT HAAS LATHE TOOL PRESETTER ARM)".into());
            } else {
                push_comment(
                    lines,
                    dialect,
                    "HAAS NGC / RENISHAW MILL TOOL-SETTER - VERIFY OEM MACRO P9858 CALIBRATION ON MACHINE",
                );
                lines.push(format!(
                    "G65 P9858 T{st} H{h_off} (AUTO MILL TOOL-SETTER MEASURE {label})"
                ));
            }
        }
        ControllerDialect::OkumaOsp => {
            if is_lathe_like && is_lathe_tool {
                push_comment(
                    lines,
                    dialect,
                    "OKUMA OSP-L TOUCH SETTER ARM - VERIFY BUILDER TOUCH-SETTER CALIBRATION & MACRO OO30",
                );
                lines.push(format!(
                    "CALL OO30 PMOD=1 (AUTO LATHE TOUCH-SETTER MEASURE {label})"
                ));
            } else {
                push_comment(
                    lines,
                    dialect,
                    "OKUMA OSP MILL TOOL-SETTER - VERIFY MACHINE PROBE MACRO OO30 CALIBRATION",
                );
                lines.push(format!(
                    "CALL OO30 PMOD=2 (AUTO MILL TOOL-SETTER LENGTH MEASURE {label})"
                ));
            }
        }
        _ => {
            if is_lathe_like && is_lathe_tool {
                push_comment(
                    lines,
                    dialect,
                    "LATHE TOOL-SETTER ARM CYCLE - OEM MACRO NUMBER IS BUILDER-DEPENDENT [VERIFY RENISHAW/OEM P9011 BEFORE RUN]",
                );
                lines.push(format!(
                    "G65 P9011 T{st:02} H{h_off:02} (AUTO LATHE TOOL-SETTER MEASURE {label})"
                ));
            } else {
                push_comment(
                    lines,
                    dialect,
                    "MILLING RENISHAW TOOL-SETTER CYCLE - VERIFY OEM MACRO P9858 CALIBRATION ON MACHINE",
                );
                lines.push(format!(
                    "G65 P9858 T{st} H{h_off} (AUTO MILL TOOL-SETTER LENGTH MEASURE {label})"
                ));
            }
        }
    }
}

/// Generate a companion one-time Tool Setup G-code program if one or more used tools
/// require referencing under `tool_setup` options and `.cnc` `referenced` declarations.
/// Returns `None` when all used tools are already referenced.
pub fn generate_tool_setup_gcode(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    controller: &str,
    tooling_map: Option<&ToolingMap>,
    main_program_number: u32,
    pickup_mode: PickupMode,
    tool_setup: &ToolSetupOptions,
) -> Option<String> {
    let mut unreferenced: Vec<&String> = plan
        .tools_used
        .iter()
        .filter(|tname| !is_tool_referenced(prog, tname, tool_setup))
        .collect();

    if unreferenced.is_empty() {
        return None;
    }

    let machine: MachineProfile = machines::resolve_machine_with_custom(controller)
        .or_else(|| {
            let fallback = match prog.flavor.as_str() {
                "lathe" => "syntec_22ta",
                "mill_5axis" => "fanuc_31ib5",
                "mill_turn" => "mazak_integrex_i200st",
                _ => "mitsubishi_m80",
            };
            machines::resolve_machine(fallback)
        })
        .expect("fallback machine must exist");

    let dialect = machine.dialect;
    let is_lathe = prog.flavor == "lathe";
    let is_millturn = prog.flavor == "mill_turn";
    let is_lathe_like = is_lathe || is_millturn;
    let (headstock, turret, default_mounting) =
        resolve_lathe_machine_layout(&prog.machine, Some(&machine));
    let effective_pickup_mode = match pickup_mode {
        PickupMode::Auto => {
            let all_manual = !prog.setups.is_empty()
                && prog.setups.iter().all(|s| {
                    s.safety
                        .get("datum_pickup")
                        .and_then(EvalVal::as_str)
                        .is_some_and(|v| v.eq_ignore_ascii_case("manual"))
                });
            if all_manual {
                PickupMode::Manual
            } else if crate::compiler_mill3::first_touch_probe_tool(prog).is_some() {
                PickupMode::Probe
            } else {
                PickupMode::GuidedMacro
            }
        }
        other => other,
    };
    let is_lathe_auto_skim = is_lathe
        && matches!(
            dialect,
            ControllerDialect::SyntecTurn
                | ControllerDialect::FanucIso
                | ControllerDialect::HaasNgc
                | ControllerDialect::Siemens840d
                | ControllerDialect::OkumaOsp
        )
        && effective_pickup_mode != PickupMode::Probe
        && headstock == HeadstockSide::Left;

    if is_lathe_auto_skim {
        unreferenced.sort_by_key(|tname| {
            lathe_setup_tool_priority(&prog.tools[*tname], turret, default_mounting)
        });
    }

    let slot_map = build_slot_map(plan, tooling_map);
    let setup_num = setup_program_number(main_program_number);
    let mode_label = match effective_pickup_mode {
        PickupMode::Probe => "AUTO TOOL-SETTER PRESET",
        PickupMode::Manual | PickupMode::GuidedMacro | PickupMode::Auto if is_lathe_auto_skim => {
            "SEMI-AUTO SKIM-CUT SETUP CYCLE - NATIVE MEASURE"
        }
        PickupMode::Manual | PickupMode::GuidedMacro | PickupMode::Auto => {
            "MANUAL SKIM-CUT & TOUCH-OFF - NO PROBE"
        }
    };

    let emit_tape_percent = dialect.resolve_include_tape_percent(tool_setup.include_tape_percent);
    let mut lines: Vec<String> = Vec::new();

    // 1. Dialect-native program header
    match dialect {
        ControllerDialect::Siemens840d => {
            lines.push(format!("%_N_{}_MPF", siemens_setup_ident(&prog.name)));
            push_comment(
                &mut lines,
                dialect,
                &format!(
                    "CLEARNC ONE-TIME TOOL SETUP PROGRAM - CONTROLLER: {}",
                    machine.header_label()
                ),
            );
            push_comment(&mut lines, dialect, &format!("MODE: {mode_label}"));
            push_comment(
                &mut lines,
                dialect,
                "RUN ONCE AT JOB SETUP BEFORE RUNNING MAIN PRODUCTION PROGRAM",
            );
            if is_lathe_like {
                lines.push("G18 G40 G90 G71 G95 DIAMON".into());
            } else {
                lines.push("G17 G40 G80 G90 G71 G94".into());
            }
        }
        ControllerDialect::OkumaOsp => {
            lines.push("OTOOL".into());
            push_comment(
                &mut lines,
                dialect,
                &format!(
                    "CLEARNC ONE-TIME TOOL SETUP PROGRAM - CONTROLLER: {}",
                    machine.header_label()
                ),
            );
            push_comment(&mut lines, dialect, &format!("MODE: {mode_label}"));
            push_comment(
                &mut lines,
                dialect,
                "RUN ONCE AT JOB SETUP BEFORE RUNNING MAIN PRODUCTION PROGRAM",
            );
            if is_lathe_like {
                lines.push("G18 G40 G90 G95".into());
            } else {
                lines.push("G17 G40 G80 G90 G71 G94".into());
            }
        }
        ControllerDialect::HaasNgc => {
            if emit_tape_percent {
                lines.push("%".into());
            }
            lines.push(format!(
                "O{setup_num:05} ({} TOOL SETUP)",
                sanitize_comment(&prog.name)
            ));
            push_comment(
                &mut lines,
                dialect,
                &format!(
                    "CLEARNC ONE-TIME TOOL SETUP PROGRAM - CONTROLLER: {}",
                    machine.header_label()
                ),
            );
            push_comment(&mut lines, dialect, &format!("MODE: {mode_label}"));
            push_comment(
                &mut lines,
                dialect,
                "RUN ONCE AT JOB SETUP BEFORE RUNNING MAIN PRODUCTION PROGRAM",
            );
            if is_lathe_like {
                lines.push("G21 G18 G40 G80 G99".into());
            } else {
                lines.push("G21 G17 G40 G49 G80 G90".into());
            }
        }
        _ => {
            if emit_tape_percent {
                lines.push("%".into());
            }
            lines.push(format!(
                "O{setup_num:04} ({} TOOL SETUP)",
                sanitize_comment(&prog.name)
            ));
            push_comment(
                &mut lines,
                dialect,
                &format!(
                    "CLEARNC ONE-TIME TOOL SETUP PROGRAM - CONTROLLER: {}",
                    machine.header_label()
                ),
            );
            push_comment(&mut lines, dialect, &format!("MODE: {mode_label}"));
            push_comment(
                &mut lines,
                dialect,
                "RUN ONCE AT JOB SETUP BEFORE RUNNING MAIN PRODUCTION PROGRAM",
            );
            if is_lathe_like {
                lines.push("G21 G40 G99 G18".into());
            } else {
                lines.push("G21 G17 G40 G49 G80 G90".into());
            }
        }
    }

    // 2. Stock & Datum Summary Context
    let primary_wo = plan
        .setups
        .first()
        .map(|s| s.work_offset.as_str())
        .unwrap_or("G54");
    push_comment(
        &mut lines,
        dialect,
        &format!(
            "UNREFERENCED TOOLS TO TEACH: {} OF {} USED TOOLS | WORK OFFSET: {}",
            unreferenced.len(),
            plan.tools_used.len(),
            primary_wo
        ),
    );
    let stock_id_mm = extract_stock_id_mm(prog);
    let turning_stock = if is_lathe_like {
        let ts = turning_geom::resolve_turning_stock(&prog.stock, 50.0);
        if ts.is_hex_bar {
            if stock_id_mm > 0.0 {
                push_comment(
                    &mut lines,
                    dialect,
                    &format!(
                        "STOCK: HEX BAR AF {:.2}MM / AC ENVELOPE DIA {:.2}MM / ID {:.2}MM",
                        ts.across_flats_mm, ts.envelope_dia_mm, stock_id_mm
                    ),
                );
            } else {
                push_comment(
                    &mut lines,
                    dialect,
                    &format!(
                        "STOCK: HEX BAR AF {:.2}MM / AC ENVELOPE DIA {:.2}MM",
                        ts.across_flats_mm, ts.envelope_dia_mm
                    ),
                );
            }
        } else if stock_id_mm > 0.0 {
            push_comment(
                &mut lines,
                dialect,
                &format!(
                    "STOCK: TUBE / PRE-BORED BAR OD {:.2}MM / ID {:.2}MM",
                    ts.envelope_dia_mm, stock_id_mm
                ),
            );
        } else {
            push_comment(
                &mut lines,
                dialect,
                &format!("STOCK: ROUND BAR DIA {:.2}MM", ts.envelope_dia_mm),
            );
        }
        Some(ts)
    } else {
        None
    };

    let lathe_z_ref = infer_lathe_z_ref_label(prog);
    let jaw_stop_z0 = is_jaw_stop_z_zero(prog);
    let mill_z_ref = infer_mill_z_ref_label(prog);
    let (avail_z, setup_jaw_margin) = compute_setup_jaw_bounds(prog);
    let mut face_datum_skimmed = false;
    push_comment(
        &mut lines,
        dialect,
        "SAFETY: NO RAPID APPROACH TO WORKPIECE - ALL INDEXING OCCURS AT MACHINE HOME",
    );
    if is_lathe_auto_skim {
        match dialect {
            ControllerDialect::Siemens840d => {
                push_comment(
                    &mut lines,
                    dialect,
                    "CONVENTION: DIRECT SINUMERIK TOOL GEOMETRY OFFSETS [KEEP G54 Z = 0.000]",
                );
                push_comment(
                    &mut lines,
                    dialect,
                    "OFFSET SAFETY: T.. D0 CANCELS ACTIVE OFFSET - HIGHLIGHT TARGET TOOL D1 ROW IN SINUMERIK OFFSET TABLE BEFORE PRESSING MEASURE",
                );
                push_comment(
                    &mut lines,
                    dialect,
                    "PREREQUISITE: VERIFY SINUMERIK MANUAL ABSOLUTE = ON / MPG-INTERRUPT REPOSITIONING BEFORE MID-PROGRAM JOG",
                );
                push_comment(
                    &mut lines,
                    dialect,
                    "AUTO-SKIM SAFETY: RELATIVE INCREMENTAL X=IC/Z=IC ONLY - FIXED RPM G97 - DRY CUT M09",
                );
            }
            ControllerDialect::OkumaOsp => {
                push_comment(
                    &mut lines,
                    dialect,
                    "CONVENTION: DIRECT OKUMA TOOL OFFSET TABLE [ZERO SET Z = 0.000]",
                );
                push_comment(
                    &mut lines,
                    dialect,
                    "OFFSET SAFETY: T00XX00 CANCELS ACTIVE OFFSET - HIGHLIGHT TARGET OFFSET ROW IN OKUMA TOOL DATA PAGE BEFORE PRESSING CAL",
                );
                push_comment(
                    &mut lines,
                    dialect,
                    "PREREQUISITE: VERIFY OKUMA MANUAL ABSOLUTE = ON / MID-AUTO MANUAL INTERVENTION BEFORE MPG JOG",
                );
                push_comment(
                    &mut lines,
                    dialect,
                    "AUTO-SKIM SAFETY: RELATIVE INCREMENTAL G91/G90 ONLY - FIXED RPM G97 - DRY CUT M09",
                );
            }
            ControllerDialect::HaasNgc => {
                push_comment(
                    &mut lines,
                    dialect,
                    "CONVENTION: DIRECT TOOL GEOMETRY OFFSETS [KEEP G54 Z = 0.000]",
                );
                push_comment(
                    &mut lines,
                    dialect,
                    "OFFSET SAFETY: TXX00 CANCELS ACTIVE OFFSET - HIGHLIGHT TARGET TOOL GEOMETRY ROW IN HAAS OFFSET PAGE BEFORE PRESSING X/Z FACE MEASURE",
                );
                push_comment(
                    &mut lines,
                    dialect,
                    "PREREQUISITE: VERIFY HAAS MANUAL ABSOLUTE = ON / MPG-INTERRUPT POSITION RETENTION BEFORE MID-PROGRAM JOG",
                );
                push_comment(
                    &mut lines,
                    dialect,
                    "AUTO-SKIM SAFETY: RELATIVE INCREMENTAL U/W ONLY - FIXED RPM G97 - DRY CUT M09",
                );
            }
            ControllerDialect::FanucIso => {
                push_comment(
                    &mut lines,
                    dialect,
                    "CONVENTION: DIRECT TOOL GEOMETRY OFFSETS [KEEP G54 Z = 0.000]",
                );
                push_comment(
                    &mut lines,
                    dialect,
                    "OFFSET SAFETY: TXX00 CANCELS ACTIVE OFFSET - HIGHLIGHT TARGET GEOMETRY OFFSET ROW IN FANUC OFFSET PAGE BEFORE PRESSING MEASURE",
                );
                push_comment(
                    &mut lines,
                    dialect,
                    "PREREQUISITE: VERIFY FANUC MANUAL ABSOLUTE = ON BEFORE MID-PROGRAM MPG JOG",
                );
                push_comment(
                    &mut lines,
                    dialect,
                    "AUTO-SKIM SAFETY: RELATIVE INCREMENTAL U/W ONLY - FIXED RPM G97 - DRY CUT M09",
                );
            }
            _ => {
                push_comment(
                    &mut lines,
                    dialect,
                    "CONVENTION: DIRECT TOOL GEOMETRY OFFSETS [KEEP G54 Z = 0.000]",
                );
                push_comment(
                    &mut lines,
                    dialect,
                    "OFFSET SAFETY: TXX00 CANCELS ACTIVE OFFSET - HIGHLIGHT TARGET OFFSET ROW IN SYNTEC OFFSET PAGE BEFORE PRESSING MEASURE",
                );
                push_comment(
                    &mut lines,
                    dialect,
                    "PREREQUISITE: VERIFY SYNTEC MANUAL ABSOLUTE = ON BEFORE MID-PROGRAM MPG JOG",
                );
                push_comment(
                    &mut lines,
                    dialect,
                    "AUTO-SKIM SAFETY: RELATIVE INCREMENTAL U/W ONLY - FIXED RPM G97 - DRY CUT M09",
                );
            }
        }
    }

    if program_uses_tailstock(prog, plan) {
        push_comment(
            &mut lines,
            dialect,
            "TAILSTOCK SAFETY: CONFIRM TAILSTOCK QUILL IS FULLY RETRACTED CLEAR OF WORKPIECE BEFORE RUNNING TOOL SETUP",
        );
    }

    if plan.setups.len() > 1 {
        let setup_list = plan
            .setups
            .iter()
            .map(|s| format!("SETUP {} [{}]", s.index, s.work_offset))
            .collect::<Vec<_>>()
            .join(", ");
        push_comment(
            &mut lines,
            dialect,
            &format!(
                "MULTI-SETUP PROGRAM: {} SETUPS [{setup_list}] - VERIFY EACH SETUP WORK OFFSET / Z0 DATUM SEPARATELY",
                plan.setups.len()
            ),
        );
    }

    // 3. Per-Tool Referencing Sequence
    for (idx, tname) in unreferenced.iter().enumerate() {
        let tf = &prog.tools[*tname];
        let tt = tf
            .get("type")
            .and_then(EvalVal::as_str)
            .unwrap_or(if is_lathe_like { "od_turn" } else { "flat_end_mill" });
        let slot = slot_map
            .get(*tname)
            .copied()
            .unwrap_or_else(|| ToolSlot::simple(idx + 1));
        let st = slot.tool_number;
        let h_off = slot.h_offset();
        let d_off = slot.d_offset();
        let is_turning_tool = is_turning_tool_type(tt);
        let is_lathe_tool = is_turning_tool || is_centerline_lathe_tool(tt);
        let target_off_lbl = target_offset_label(dialect, st, h_off);

        lines.push(String::new());
        push_comment(
            &mut lines,
            dialect,
            &format!(
                "TOOL {}/{}: {} - TYPE: {}, {}, OFFSET {}",
                idx + 1,
                unreferenced.len(),
                tname,
                tt,
                if is_lathe || (is_millturn && is_turning_tool && dialect != ControllerDialect::MazakEia) {
                    format!("STATION T{st:02}")
                } else {
                    format!("POCKET T{st}")
                },
                if is_lathe_like && is_lathe_tool {
                    format!("{h_off:02}")
                } else {
                    format!("H{h_off:02}/D{d_off:02}")
                }
            ),
        );

        if plan.setups.len() > 1 {
            let tool_setups = setups_using_tool(plan, tname);
            if tool_setups.len() > 1 || tool_setups.iter().any(|(si, _)| *si > 1) {
                let s_desc = tool_setups
                    .iter()
                    .map(|(si, wo)| format!("SETUP {si} [{wo}]"))
                    .collect::<Vec<_>>()
                    .join(", ");
                push_comment(
                    &mut lines,
                    dialect,
                    &format!(
                        "MULTI-SETUP DATUM NOTE: USED IN {s_desc} - CONFIRM WORK OFFSET DATUM FOR EACH SETUP"
                    ),
                );
            }
        }

        emit_safe_home(&mut lines, dialect, &machine, is_lathe, is_millturn);
        emit_tool_select(
            &mut lines,
            dialect,
            is_lathe,
            is_millturn,
            is_turning_tool,
            is_lathe_auto_skim,
            tname,
            slot,
        );

        if effective_pickup_mode == PickupMode::Probe && tt != "touch_probe" && tt != "bar_stop" {
            emit_probe_tool_setter(
                &mut lines,
                dialect,
                is_lathe_like,
                is_lathe_tool,
                tt,
                tname,
                st,
                h_off,
                tf,
            );
            continue;
        }

        // Manual Guided Skim-Cut & Touch-Off (No Probe / No Tool Setter)
        if tt == "touch_probe" {
            push_comment(
                &mut lines,
                dialect,
                "STEP 1: KEEP SPINDLE STOPPED M05 - NEVER SPIN TOUCH PROBE",
            );
            push_comment(
                &mut lines,
                dialect,
                &format!(
                    "STEP 2: VERIFY PROBE STYLUS LENGTH OFFSET H{h_off:02} AND RUNOUT ON RING GAUGE"
                ),
            );
            push_m00(
                &mut lines,
                dialect,
                &format!("VERIFY PROBE {tname} CALIBRATION -> PRESS CYCLE START"),
            );
            continue;
        }

        if is_lathe_like && is_lathe_tool {
            let stock_dia = turning_stock
                .as_ref()
                .map(|s| s.envelope_dia_mm)
                .unwrap_or(50.0);
            let is_hex_bar = turning_stock.as_ref().is_some_and(|s| s.is_hex_bar);
            let nose_rad = tf
                .get("nose_rad")
                .or_else(|| tf.get("tip_rad"))
                .and_then(EvalVal::as_qty)
                .map(|q| q.value)
                .unwrap_or(if tt.contains("thread") { 0.2 } else { 0.4 });
            let hand = tf.get("hand").and_then(EvalVal::as_str).unwrap_or("right");
            let default_tip_dir: i64 = match (tt, hand) {
                ("id_bore" | "id_thread", "left") => 1,
                ("id_bore" | "id_thread", _) => 2,
                ("od_groove" | "part_off" | "face_groove", _) => 8,
                ("id_groove", _) => 6,
                (_, "left") => 4,
                _ => 3,
            };
            let tip_dir = tf
                .get("tip_direction")
                .and_then(EvalVal::as_qty)
                .map(|q| q.value.round() as i64)
                .unwrap_or(default_tip_dir);
            let uses_ctrl_tnrc = tool_uses_controller_tnrc(prog, tname);
            let geom_msg = if uses_ctrl_tnrc {
                format!(
                    "GEOM: CONTROLLER G41/G42 -> SET R={nose_rad:.2}MM AND TIP T={tip_dir} IN {target_off_lbl}"
                )
            } else {
                format!(
                    "GEOM: CAM G40 MODE -> SET R=0.00 IN {target_off_lbl} [INSERT R={nose_rad:.2}MM, TIP T={tip_dir}]"
                )
            };
            let sub_off = tf
                .get("sub_spindle_offset")
                .or_else(|| tf.get("second_offset"))
                .and_then(EvalVal::as_qty)
                .map(|q| q.value.round() as usize);

            let mut handled_with_auto_skim = false;

            if is_lathe_auto_skim && matches!(tt, "od_turn" | "id_bore") {
                let eff_hand = resolve_effective_tool_hand(tf, turret, default_mounting);
                let (setup_rpm, od_feed, id_feed, base_od_rad_doc) =
                    compute_setup_skim_params(prog, &machine, is_hex_bar, stock_dia);
                let m_dir = tool_spindle_mcode(tf, headstock, turret, default_mounting);
                let face_doc = 0.50_f64;

                if tt == "od_turn" {
                    let safe_od_len = compute_safe_od_skim_len(
                        avail_z,
                        setup_jaw_margin,
                        if !jaw_stop_z0 && !face_datum_skimmed {
                            face_doc
                        } else {
                            0.0
                        },
                    );
                    if eff_hand != TurningHand::Right {
                        push_comment(
                            &mut lines,
                            dialect,
                            "AUTO-SKIM SKIPPED: LEFT-HAND OR NEUTRAL OD TOOL - STATIC TOUCH-OFF ONLY",
                        );
                    } else if let Some(skim_len) = safe_od_len {
                        handled_with_auto_skim = true;
                        let do_face_skim = !jaw_stop_z0 && !face_datum_skimmed;
                        let od_rad_doc = if do_face_skim {
                            base_od_rad_doc
                        } else {
                            base_od_rad_doc.min(0.40)
                        };
                        let od_dia_doc = 2.0 * od_rad_doc;

                        if is_hex_bar {
                            push_comment(
                                &mut lines,
                                dialect,
                                &format!(
                                    "HEX BAR: ROTATE CHUCK BY HAND TO HIGH CORNER [AC DIA {stock_dia:.1}MM] BEFORE KISSING OD"
                                ),
                            );
                        }

                        if do_face_skim {
                            face_datum_skimmed = true;
                            let past_center_dia = (2.0 * nose_rad).clamp(1.0, 2.4);
                            let face_span_dia = if stock_id_mm > 0.0 {
                                let target_inner_dia =
                                    (stock_id_mm - 2.0).max(-past_center_dia);
                                (stock_dia - target_inner_dia).max(4.0)
                            } else {
                                stock_dia + past_center_dia
                            };
                            let face_in_u = 4.0 + face_span_dia;
                            let face_retract_u = face_span_dia + 30.0;

                            push_comment(
                                &mut lines,
                                dialect,
                                "STEP 1 - POSITION: SPINDLE OFF - JOG/MPG TIP TO LIGHTLY KISS BAR FRONT FACE AND OD CORNER",
                            );
                            push_comment(
                                &mut lines,
                                dialect,
                                &format!(
                                    "STEP 2 - AUTO FACE SKIM: CONFIRM >={setup_jaw_margin:.0}MM JAW CLEARANCE -> SWITCH TO AUTO -> PRESS CYCLE START"
                                ),
                            );
                            push_m00(
                                &mut lines,
                                dialect,
                                &format!(
                                    "KISS BAR CORNER WITH T{st:02} {tname} -> AUTO -> CYCLE START FOR FACE SKIM"
                                ),
                            );

                            // Sub-step 1A: Controlled incremental face skim (Z locked at skimmed face)
                            push_comment(
                                &mut lines,
                                dialect,
                                &format!(
                                    "AUTO FACE SKIM: {face_doc:.2}MM AXIAL DEPTH AT S{setup_rpm} {m_dir} F{od_feed:.2}"
                                ),
                            );
                            emit_feed_per_min(&mut lines, dialect);
                            emit_inc_linear(
                                &mut lines,
                                dialect,
                                Some(4.0),
                                Some(2.0),
                                200.0,
                                0,
                                "GENTLE BACK-OFF CLEAR OF CORNER",
                            );
                            emit_spindle_start(
                                &mut lines,
                                dialect,
                                setup_rpm,
                                m_dir,
                                Some("FIXED SAFE SETUP RPM"),
                            );
                            emit_feed_per_rev(&mut lines, dialect);
                            emit_inc_linear(
                                &mut lines,
                                dialect,
                                None,
                                Some(-(2.0 + face_doc)),
                                0.25,
                                2,
                                "FEED TO FACE SKIM DEPTH IN FREE AIR",
                            );
                            emit_inc_linear(
                                &mut lines,
                                dialect,
                                Some(-face_in_u),
                                None,
                                od_feed,
                                2,
                                "CONTROLLED FACE SKIM PASS",
                            );
                            emit_inc_linear(
                                &mut lines,
                                dialect,
                                Some(face_retract_u),
                                None,
                                0.50,
                                2,
                                "RETRACT X ONLY +15MM RADIAL - Z LOCKED",
                            );
                            lines.push("M05".into());
                            push_m00(
                                &mut lines,
                                dialect,
                                &format!(
                                    "Z0 FACE SKIM DONE - Z LOCKED - HIGHLIGHT {target_off_lbl} -> PRESS Z0 MEASURE -> CYCLE START FOR OD SKIM"
                                ),
                            );

                            // Sub-step 1B: Controlled incremental OD skim (X locked at cut diameter)
                            push_comment(
                                &mut lines,
                                dialect,
                                &format!(
                                    "AUTO OD SKIM: {skim_len:.1}MM LENGTH, {od_rad_doc:.2}MM RADIAL DOC AT S{setup_rpm} {m_dir} F{od_feed:.2}"
                                ),
                            );
                            emit_feed_per_min(&mut lines, dialect);
                            emit_inc_linear(
                                &mut lines,
                                dialect,
                                None,
                                Some(2.0),
                                200.0,
                                0,
                                "CLEAR SKIMMED FACE BY 2MM",
                            );
                            emit_spindle_start(&mut lines, dialect, setup_rpm, m_dir, None);
                            emit_feed_per_rev(&mut lines, dialect);
                            emit_inc_linear(
                                &mut lines,
                                dialect,
                                Some(-26.0),
                                None,
                                0.50,
                                2,
                                "APPROACH TO 2MM RADIAL CLEAR OF OD",
                            );
                            emit_inc_linear(
                                &mut lines,
                                dialect,
                                Some(-(4.0 + od_dia_doc)),
                                None,
                                0.25,
                                2,
                                "FEED TO OD SKIM DEPTH IN FREE AIR",
                            );
                            emit_inc_linear(
                                &mut lines,
                                dialect,
                                None,
                                Some(-(2.0 + skim_len)),
                                od_feed,
                                2,
                                &format!("CONTROLLED {skim_len:.1}MM OD SKIM PASS"),
                            );
                            emit_inc_linear(
                                &mut lines,
                                dialect,
                                None,
                                Some(skim_len + 30.0),
                                0.50,
                                2,
                                "RETRACT Z ONLY +30MM CLEAR - X LOCKED AT SKIMMED OD",
                            );
                            lines.push("M05".into());
                        } else {
                            // Tool 2+ OD turn OR jaw-stop Z0: preserve existing Z0 face, run OD skim only
                            if jaw_stop_z0 {
                                push_comment(
                                    &mut lines,
                                    dialect,
                                    &format!("STEP 1 - Z0: SPINDLE OFF - HIGHLIGHT {target_off_lbl}"),
                                );
                                push_comment(
                                    &mut lines,
                                    dialect,
                                    &format!("TOUCH TIP TO {lathe_z_ref} TO Z0 MEASURE"),
                                );
                            } else {
                                push_comment(
                                    &mut lines,
                                    dialect,
                                    &format!(
                                        "STEP 1 - Z0: SPINDLE OFF - DO NOT RE-FACE - HIGHLIGHT {target_off_lbl} - TOUCH TIP TO {lathe_z_ref} WITH 0.05MM FEELER -> Z0.05 MEASURE"
                                    ),
                                );
                            }
                            push_comment(
                                &mut lines,
                                dialect,
                                &format!(
                                    "STEP 2 - POSITION: KISS TIP TO OD AT FRONT EDGE - CONFIRM >={setup_jaw_margin:.0}MM JAW CLEARANCE -> AUTO -> PRESS CYCLE START"
                                ),
                            );
                            push_m00(
                                &mut lines,
                                dialect,
                                &format!(
                                    "SET Z0 AND KISS OD WITH T{st:02} {tname} -> AUTO -> CYCLE START FOR OD SKIM"
                                ),
                            );

                            push_comment(
                                &mut lines,
                                dialect,
                                &format!(
                                    "AUTO OD SKIM: {skim_len:.1}MM LENGTH, {od_rad_doc:.2}MM RADIAL DOC AT S{setup_rpm} {m_dir} F{od_feed:.2}"
                                ),
                            );
                            emit_feed_per_min(&mut lines, dialect);
                            emit_inc_linear(
                                &mut lines,
                                dialect,
                                Some(4.0),
                                Some(2.0),
                                200.0,
                                0,
                                "GENTLE BACK-OFF CLEAR OF OD AND FACE",
                            );
                            emit_spindle_start(
                                &mut lines,
                                dialect,
                                setup_rpm,
                                m_dir,
                                Some("FIXED SAFE SETUP RPM"),
                            );
                            emit_feed_per_rev(&mut lines, dialect);
                            emit_inc_linear(
                                &mut lines,
                                dialect,
                                Some(-(4.0 + od_dia_doc)),
                                None,
                                0.25,
                                2,
                                "FEED TO OD SKIM DEPTH IN FREE AIR",
                            );
                            emit_inc_linear(
                                &mut lines,
                                dialect,
                                None,
                                Some(-(2.0 + skim_len)),
                                od_feed,
                                2,
                                &format!("CONTROLLED {skim_len:.1}MM OD SKIM PASS"),
                            );
                            emit_inc_linear(
                                &mut lines,
                                dialect,
                                None,
                                Some(skim_len + 30.0),
                                0.50,
                                2,
                                "RETRACT Z ONLY +30MM CLEAR - X LOCKED AT SKIMMED OD",
                            );
                            lines.push("M05".into());
                        }

                        push_comment(&mut lines, dialect, &geom_msg);
                        if let Some(so) = sub_off {
                            push_comment(
                                &mut lines,
                                dialect,
                                &format!(
                                    "DUAL-SPINDLE: ALSO TOUCH OFF SUB-SPINDLE REGISTER OFFSET {so:02} AGAINST SUB-SPINDLE FACE"
                                ),
                            );
                        }
                        push_m00(
                            &mut lines,
                            dialect,
                            &format!(
                                "OD SKIM DONE - X LOCKED - MICROMETER -> HIGHLIGHT {target_off_lbl} -> X<DIA> MEASURE -> CYCLE START FOR NEXT TOOL"
                            ),
                        );
                        emit_feed_per_min(&mut lines, dialect);
                        emit_inc_linear(
                            &mut lines,
                            dialect,
                            Some(10.0),
                            None,
                            200.0,
                            0,
                            "CLEAR OD BEFORE SAFE HOME",
                        );
                        emit_feed_per_rev(&mut lines, dialect);
                    } else {
                        push_comment(
                            &mut lines,
                            dialect,
                            &format!(
                                "AUTO-SKIM SKIPPED: SHORT STICK-OUT [{avail_z:.1}MM] VS JAW MARGIN [{setup_jaw_margin:.0}MM] - STATIC TOUCH-OFF ONLY"
                            ),
                        );
                    }
                } else if tt == "id_bore" {
                    let min_bore = tf
                        .get("min_bore")
                        .and_then(EvalVal::as_qty)
                        .map(|q| q.value)
                        .unwrap_or(14.0);
                    let safe_id_len = compute_safe_id_skim_len(tf, avail_z, setup_jaw_margin);
                    if eff_hand != TurningHand::Right {
                        push_comment(
                            &mut lines,
                            dialect,
                            "AUTO-SKIM SKIPPED: LEFT-HAND OR NEUTRAL BORING BAR - STATIC TOUCH-OFF ONLY",
                        );
                    } else if let Some(id_len) = safe_id_len {
                        handled_with_auto_skim = true;
                        let id_rad_doc = 0.30_f64;
                        let id_dia_doc = 2.0 * id_rad_doc;
                        let min_pilot_depth = id_len + 6.0;

                        if stock_id_mm >= min_bore {
                            push_comment(
                                &mut lines,
                                dialect,
                                &format!(
                                    "PRE-CONDITION: TUBULAR / PRE-BORED STOCK [ID {stock_id_mm:.1}MM >= MIN DIA {min_bore:.1}MM, VERIFY MIN DEPTH {min_pilot_depth:.1}MM]"
                                ),
                            );
                        } else if stock_id_mm > 0.0 {
                            push_comment(
                                &mut lines,
                                dialect,
                                &format!(
                                    "PRE-CONDITION: PRE-BORED STOCK ID {stock_id_mm:.1}MM < MIN DIA {min_bore:.1}MM - ENLARGE PILOT HOLE [MIN DIA {min_bore:.1}MM, MIN DEPTH {min_pilot_depth:.1}MM] BEFORE ID AUTO-SKIM"
                                ),
                            );
                        } else {
                            push_comment(
                                &mut lines,
                                dialect,
                                "PRE-CONDITION: SOLID BAR - PILOT HOLE MUST ALREADY BE DRILLED",
                            );
                            push_comment(
                                &mut lines,
                                dialect,
                                &format!(
                                    "MIN DIA {min_bore:.1}MM, MIN DEPTH {min_pilot_depth:.1}MM BEFORE ID AUTO-SKIM"
                                ),
                            );
                        }
                        push_comment(
                            &mut lines,
                            dialect,
                            &format!(
                                "STEP 1 - Z0: SPINDLE OFF - HIGHLIGHT {target_off_lbl} - TOUCH TIP TO {lathe_z_ref} WITH 0.05MM FEELER -> Z0.05 MEASURE"
                            ),
                        );
                        push_comment(
                            &mut lines,
                            dialect,
                            "STEP 2 - POSITION: JOG BAR TIP TO FRONT BORE MOUTH EDGE",
                        );
                        push_comment(
                            &mut lines,
                            dialect,
                            "KISS INNER BORE WALL AT Z 0 NOT DEEP INSIDE - AUTO - CYCLE START",
                        );
                        push_m00(
                            &mut lines,
                            dialect,
                            &format!(
                                "SET Z0 AND KISS PILOT BORE WALL AT MOUTH EDGE WITH T{st:02} {tname} -> AUTO -> CYCLE START FOR ID SKIM"
                            ),
                        );

                        push_comment(
                            &mut lines,
                            dialect,
                            &format!(
                                "AUTO ID SKIM: {id_len:.1}MM DEPTH, {id_rad_doc:.2}MM RADIAL DOC AT S{setup_rpm} {m_dir} F{id_feed:.2}"
                            ),
                        );
                        // Split initial relief while spindle is OFF into TWO single-axis moves:
                        // 1) radial relief inward clear of bore wall, 2) axial retract +5mm outside front face.
                        emit_feed_per_min(&mut lines, dialect);
                        emit_inc_linear(
                            &mut lines,
                            dialect,
                            Some(-1.0),
                            None,
                            200.0,
                            0,
                            "RELIEVE 0.5MM RADIAL INWARD CLEAR OF BORE WALL",
                        );
                        emit_inc_linear(
                            &mut lines,
                            dialect,
                            None,
                            Some(5.0),
                            200.0,
                            0,
                            "RETRACT AXIAL +5MM CLEAR OF FRONT BORE FACE",
                        );
                        emit_spindle_start(
                            &mut lines,
                            dialect,
                            setup_rpm,
                            m_dir,
                            Some("FIXED SAFE SETUP RPM"),
                        );
                        emit_feed_per_rev(&mut lines, dialect);
                        emit_inc_linear(
                            &mut lines,
                            dialect,
                            Some(1.0 + id_dia_doc),
                            None,
                            0.25,
                            2,
                            &format!("FEED OUTWARD {id_rad_doc:.2}MM RADIAL DOC IN FREE AIR"),
                        );
                        emit_inc_linear(
                            &mut lines,
                            dialect,
                            None,
                            Some(-(5.0 + id_len)),
                            id_feed,
                            2,
                            &format!("CONTROLLED {id_len:.1}MM ID BORE SKIM PASS"),
                        );
                        emit_inc_linear(
                            &mut lines,
                            dialect,
                            None,
                            Some(id_len + 30.0),
                            0.50,
                            2,
                            "RETRACT Z ONLY +30MM CLEAR - X LOCKED",
                        );
                        lines.push("M05".into());

                        push_comment(&mut lines, dialect, &geom_msg);
                        if let Some(so) = sub_off {
                            push_comment(
                                &mut lines,
                                dialect,
                                &format!(
                                    "DUAL-SPINDLE: ALSO TOUCH OFF SUB-SPINDLE REGISTER OFFSET {so:02} AGAINST SUB-SPINDLE FACE"
                                ),
                            );
                        }
                        push_m00(
                            &mut lines,
                            dialect,
                            &format!(
                                "ID SKIM DONE - X LOCKED - BORE MIC -> HIGHLIGHT {target_off_lbl} -> X<DIA> MEASURE -> CYCLE START FOR NEXT TOOL"
                            ),
                        );
                        emit_feed_per_min(&mut lines, dialect);
                        emit_inc_linear(
                            &mut lines,
                            dialect,
                            Some(-2.0),
                            None,
                            200.0,
                            0,
                            "RELIEVE INWARD CLEAR BEFORE SAFE HOME",
                        );
                        emit_feed_per_rev(&mut lines, dialect);
                    } else {
                        push_comment(
                            &mut lines,
                            dialect,
                            "AUTO-SKIM SKIPPED: SHORT BORE REACH OR JAW CLEARANCE - STATIC TOUCH-OFF ONLY",
                        );
                    }
                }
            }

            if handled_with_auto_skim {
                continue;
            }

            match tt {
                "od_turn" => {
                    push_comment(
                        &mut lines,
                        dialect,
                        "STEP 1: SWITCH TO JOG/MPG AND START SPINDLE ~800 RPM",
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 2 - Z0: SKIM {} -> RETRACT X ONLY - DO NOT MOVE Z -> STOP SPINDLE -> HIGHLIGHT {target_off_lbl} -> Z0 MEASURE",
                            lathe_z_ref.trim_start_matches("SKIMMED ")
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 3 - X: SKIM OD ~10MM ON {stock_dia:.1}MM BAR -> RETRACT Z ONLY - DO NOT MOVE X -> STOP SPINDLE -> MICROMETER -> HIGHLIGHT {target_off_lbl} -> X<DIA> MEASURE"
                        ),
                    );
                    push_comment(&mut lines, dialect, &format!("STEP 4 - {geom_msg}"));
                    push_comment(
                        &mut lines,
                        dialect,
                        "STEP 5: RETRACT TURRET CLEAR IN JOG, RETURN TO AUTO, PRESS CYCLE START",
                    );
                }
                "od_thread" => {
                    let tip_off = tf
                        .get("tip_offset")
                        .and_then(EvalVal::as_qty)
                        .map(|q| q.value)
                        .unwrap_or(3.0);
                    push_comment(
                        &mut lines,
                        dialect,
                        "STEP 1: KEEP SPINDLE OFF - PROTECT 60 DEG TIP - SWITCH TO JOG/MPG",
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 2 - X: HIGHLIGHT {target_off_lbl} - TOUCH TIP TO SKIMMED KNOWN OD WITH 0.05MM FEELER -> X<OD+0.10> MEASURE [DIAL IN WITH THREAD GAUGE + X WEAR]"
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 3 - Z0: TOUCH TIP TO {lathe_z_ref} WITH 0.05MM FEELER -> Z0.05 MEASURE IN {target_off_lbl}"
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 4 - GEOM: CAM G40 -> SET R=0.00, TIP T={tip_dir}, TIP OFFSET={tip_off:.2}MM"
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        "STEP 5: RETRACT TURRET CLEAR IN JOG, RETURN TO AUTO, PRESS CYCLE START",
                    );
                }
                "id_bore" => {
                    let min_bore = tf
                        .get("min_bore")
                        .and_then(EvalVal::as_qty)
                        .map(|q| q.value)
                        .unwrap_or(14.0);
                    push_comment(
                        &mut lines,
                        dialect,
                        "STEP 1: PRE-DRILL PILOT HOLE FIRST -> SWITCH TO JOG/MPG AND START SPINDLE ~800 RPM",
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 2 - X: SKIM INSIDE BORE [MIN DIA {min_bore:.1}MM] -> RETRACT Z ONLY - DO NOT MOVE X -> STOP SPINDLE -> BORE MIC -> HIGHLIGHT {target_off_lbl} -> X<DIA> MEASURE"
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 3 - Z0: SPINDLE OFF -> TOUCH TIP TO {lathe_z_ref} WITH 0.05MM FEELER -> Z0.05 MEASURE IN {target_off_lbl}"
                        ),
                    );
                    push_comment(&mut lines, dialect, &format!("STEP 4 - {geom_msg}"));
                    push_comment(
                        &mut lines,
                        dialect,
                        "STEP 5: RETRACT BAR CLEAR OF BORE IN JOG, RETURN TO AUTO, PRESS CYCLE START",
                    );
                }
                "id_thread" => {
                    let min_bore = tf
                        .get("min_bore")
                        .and_then(EvalVal::as_qty)
                        .map(|q| q.value)
                        .unwrap_or(16.0);
                    let tip_off = tf
                        .get("tip_offset")
                        .and_then(EvalVal::as_qty)
                        .map(|q| q.value)
                        .unwrap_or(4.0);
                    push_comment(
                        &mut lines,
                        dialect,
                        "STEP 1: KEEP SPINDLE OFF - PROTECT 60 DEG TIP - SWITCH TO JOG/MPG",
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 2 - X: HIGHLIGHT {target_off_lbl} - TOUCH TIP TO SKIMMED KNOWN ID BORE [MIN {min_bore:.1}MM] WITH 0.05MM FEELER -> X<BORE-0.10> MEASURE [DIAL IN WITH PLUG GAUGE + X WEAR]"
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 3 - Z0: TOUCH TIP TO {lathe_z_ref} WITH 0.05MM FEELER -> Z0.05 MEASURE IN {target_off_lbl}"
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 4 - GEOM: CAM G40 -> SET R=0.00, TIP T={tip_dir}, TIP OFFSET={tip_off:.2}MM"
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        "STEP 5: RETRACT BAR CLEAR OF BORE IN JOG, RETURN TO AUTO, PRESS CYCLE START",
                    );
                }
                "od_groove" | "part_off" => {
                    let width = tf
                        .get("width")
                        .and_then(EvalVal::as_qty)
                        .map(|q| q.value)
                        .unwrap_or(3.0);
                    let ref_edge = tf
                        .get("ref_edge")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("front_edge")
                        .to_ascii_uppercase()
                        .replace('_', " ");
                    if is_lathe_auto_skim {
                        push_comment(
                            &mut lines,
                            dialect,
                            "STEP 1: KEEP SPINDLE OFF - PROTECT THIN BLADE - SWITCH TO JOG/MPG MODE",
                        );
                        push_comment(
                            &mut lines,
                            dialect,
                            &format!(
                                "STEP 2 - X: HIGHLIGHT {target_off_lbl} - TOUCH BLADE TIP TO SKIMMED KNOWN OD WITH 0.05MM FEELER -> X<OD+0.10> MEASURE"
                            ),
                        );
                        push_comment(
                            &mut lines,
                            dialect,
                            &format!(
                                "STEP 3 - Z0: TOUCH {ref_edge} OF {width:.2}MM BLADE TO {lathe_z_ref} WITH 0.05MM FEELER -> Z0.05 MEASURE IN {target_off_lbl}"
                            ),
                        );
                    } else {
                        push_comment(
                            &mut lines,
                            dialect,
                            "STEP 1: SWITCH CONTROLLER TO JOG/MPG MODE",
                        );
                        push_comment(
                            &mut lines,
                            dialect,
                            &format!(
                                "STEP 2 - X: SKIM OD [RETRACT Z ONLY] + MICROMETER, OR TOUCH SKIMMED KNOWN OD WITH 0.05MM FEELER -> X<DIA> MEASURE IN {target_off_lbl}"
                            ),
                        );
                        push_comment(
                            &mut lines,
                            dialect,
                            &format!(
                                "STEP 3 - Z0: SPINDLE OFF -> TOUCH {ref_edge} OF {width:.2}MM BLADE TO {lathe_z_ref} WITH 0.05MM FEELER -> Z0.05 MEASURE IN {target_off_lbl}"
                            ),
                        );
                    }
                    push_comment(
                        &mut lines,
                        dialect,
                        "STEP 4: RETRACT CLEAR IN JOG, RETURN TO AUTO, PRESS CYCLE START",
                    );
                }
                "face_groove" => {
                    let width = tf
                        .get("width")
                        .and_then(EvalVal::as_qty)
                        .map(|q| q.value)
                        .unwrap_or(3.0);
                    let ref_edge = tf
                        .get("ref_edge")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("front_edge")
                        .to_ascii_uppercase()
                        .replace('_', " ");
                    push_comment(
                        &mut lines,
                        dialect,
                        "STEP 1: KEEP SPINDLE OFF - PROTECT FACE GROOVE BLADE - SWITCH TO JOG/MPG MODE",
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!("STEP 2 - X: HIGHLIGHT {target_off_lbl}"),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "TOUCH {ref_edge} OF {width:.2}MM FACE GROOVE BLADE TO SKIMMED KNOWN OD"
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        "USE 0.05MM FEELER TO X OD+0.10 MEASURE",
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 3 - Z0: TOUCH FRONT CUTTING EDGE OF {width:.2}MM FACE GROOVE BLADE TO {lathe_z_ref} WITH 0.05MM FEELER -> Z0.05 MEASURE IN {target_off_lbl}"
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        "STEP 4: RETRACT CLEAR IN JOG, RETURN TO AUTO, PRESS CYCLE START",
                    );
                }
                "id_groove" => {
                    let width = tf
                        .get("width")
                        .and_then(EvalVal::as_qty)
                        .map(|q| q.value)
                        .unwrap_or(3.0);
                    let ref_edge = tf
                        .get("ref_edge")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("front_edge")
                        .to_ascii_uppercase()
                        .replace('_', " ");
                    push_comment(
                        &mut lines,
                        dialect,
                        "STEP 1: KEEP SPINDLE OFF - SWITCH TO JOG/MPG MODE",
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 2 - X: HIGHLIGHT {target_off_lbl} - TOUCH KNOWN SKIMMED ID BORE WALL WITH 0.05MM FEELER -> X<BORE-0.10> MEASURE"
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 3 - Z0: TOUCH {ref_edge} OF {width:.2}MM BLADE TO {lathe_z_ref} WITH 0.05MM FEELER -> Z0.05 MEASURE IN {target_off_lbl}"
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        "STEP 4: RETRACT CLEAR OF BORE IN JOG, RETURN TO AUTO, PRESS CYCLE START",
                    );
                }
                "bar_stop" => {
                    push_comment(
                        &mut lines,
                        dialect,
                        "STEP 1: KEEP SPINDLE OFF - SWITCH TO JOG/MPG MODE",
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 2: HIGHLIGHT {target_off_lbl} - SET X=0.000 [TURRET CENTERLINE] AND TOUCH STOP FACE TO {lathe_z_ref} -> Z0 MEASURE"
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        "STEP 3: RETRACT CLEAR IN JOG, RETURN TO AUTO, PRESS CYCLE START",
                    );
                }
                "u_drill" | "indexable_drill" => {
                    push_comment(
                        &mut lines,
                        dialect,
                        "STEP 1: KEEP SPINDLE OFF - SWITCH TO JOG/MPG MODE",
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 2 - X: NO OD TOUCH NEEDED - TURRET BORE IS ON SPINDLE CENTERLINE -> HIGHLIGHT {target_off_lbl} -> SET X=0.000"
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 3 - Z0: TOUCH FRONT INSERT TIP TO {lathe_z_ref} WITH 0.05MM FEELER -> Z0.05 MEASURE IN {target_off_lbl}"
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        "STEP 4: RETRACT CLEAR IN JOG, RETURN TO AUTO, PRESS CYCLE START",
                    );
                }
                _ => {
                    // twist_drill, center_drill, spot_drill, reamer, tap, rigid_tap
                    let depth_ref = tf
                        .get("depth_ref")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("full_dia");
                    push_comment(
                        &mut lines,
                        dialect,
                        "STEP 1: KEEP SPINDLE OFF - SWITCH TO JOG/MPG MODE",
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 2 - X: NO OD TOUCH NEEDED - TURRET BORE IS ON SPINDLE CENTERLINE -> HIGHLIGHT {target_off_lbl} -> SET X=0.000"
                        ),
                    );
                    let tip_note = if depth_ref == "full_dia"
                        && matches!(tt, "twist_drill" | "center_drill" | "spot_drill")
                    {
                        " [ALWAYS TOUCH DRILL TIP - CLEARNC ADDS POINT CONE AUTOMATICALLY]"
                    } else {
                        ""
                    };
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 3 - Z0: TOUCH TOOL TIP TO {lathe_z_ref} WITH 0.05MM FEELER -> Z0.05 MEASURE IN {target_off_lbl}{tip_note}"
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        "STEP 4: RETRACT CLEAR IN JOG, RETURN TO AUTO, PRESS CYCLE START",
                    );
                }
            }

            if let Some(so) = sub_off {
                push_comment(
                    &mut lines,
                    dialect,
                    &format!(
                        "DUAL-SPINDLE: ALSO TOUCH OFF SUB-SPINDLE REGISTER OFFSET {so:02} AGAINST SUB-SPINDLE FACE"
                    ),
                );
            }

            push_m00(
                &mut lines,
                dialect,
                &format!(
                    "HIGHLIGHT {target_off_lbl} - TOUCH OFF T{st:02}{h_off:02} {tname} -> PRESS CYCLE START FOR NEXT TOOL"
                ),
            );
        } else {
            // Mill 3-Axis / 5-Axis / Mill-Turn Live Tooling
            let dia = tf
                .get("dia")
                .and_then(EvalVal::as_qty)
                .map(|q| q.value)
                .unwrap_or(10.0);
            let length_ref = tf
                .get("length_ref")
                .and_then(EvalVal::as_str)
                .unwrap_or("tip");
            let touch_pt = if length_ref == "ball_center" {
                "BALL CENTER [OR TOUCH TIP AND SUBTRACT RADIUS]"
            } else {
                "TOOL TIP"
            };
            let comp_mode = tf
                .get("comp_mode")
                .and_then(EvalVal::as_str)
                .unwrap_or("cam");
            let dia_instruction = match comp_mode {
                "controller" => format!(
                    "STEP 3 - DIA OFFSET D{d_off:02}: ENTER CUTTER DIA/RAD [{dia:.2}MM NOMINAL] FOR G41/G42"
                ),
                "wear" => format!(
                    "STEP 3 - WEAR OFFSET D{d_off:02}: SET TO 0.000 [NOMINAL DIA {dia:.2}MM]"
                ),
                _ => format!(
                    "STEP 3 - DIA: NOMINAL DIA {dia:.2}MM [CAM-COMPENSATED PATH - NO D-OFFSET ENTRY REQUIRED]"
                ),
            };
            let depth_note = if matches!(tt, "twist_drill" | "spot_drill")
                && tf
                    .get("depth_ref")
                    .and_then(EvalVal::as_str)
                    .unwrap_or("full_dia")
                    == "full_dia"
            {
                " [ALWAYS TOUCH DRILL TIP - CLEARNC ADDS POINT CONE]"
            } else {
                ""
            };

            push_comment(
                &mut lines,
                dialect,
                "STEP 1: KEEP SPINDLE OFF - SWITCH TO JOG/MPG MODE",
            );
            push_comment(
                &mut lines,
                dialect,
                &format!(
                    "STEP 2 - Z LENGTH H{h_off:02}: HIGHLIGHT OFFSET H{h_off:02} - TOUCH {touch_pt} TO {mill_z_ref} -> PRESS Z MEASURE INTO H{h_off:02}{depth_note}"
                ),
            );
            push_comment(&mut lines, dialect, &dia_instruction);
            push_comment(
                &mut lines,
                dialect,
                "STEP 4: RETRACT Z TO MACHINE HOME IN JOG, RETURN TO AUTO, PRESS CYCLE START",
            );
            push_m00(
                &mut lines,
                dialect,
                &format!(
                    "TOUCH OFF T{st} H{h_off:02} {tname} -> PRESS CYCLE START FOR NEXT TOOL"
                ),
            );
        }
    }

    // 4. Safe Footer & Program End
    lines.push(String::new());
    emit_safe_home(&mut lines, dialect, &machine, is_lathe, is_millturn);
    let noun = if unreferenced.len() == 1 {
        "TOOL"
    } else {
        "TOOLS"
    };
    push_comment(
        &mut lines,
        dialect,
        &format!(
            "TOOL SETUP COMPLETE - {} {noun} REFERENCED - NOW LOAD MAIN PRODUCTION PROGRAM",
            unreferenced.len()
        ),
    );
    match dialect {
        ControllerDialect::OkumaOsp => {
            lines.push("M02".into());
        }
        ControllerDialect::Siemens840d => {
            lines.push("M30".into());
        }
        _ => {
            lines.push("M30".into());
            if emit_tape_percent {
                lines.push("%".into());
            }
        }
    }

    sanitize_lines_in_place(&mut lines, dialect);
    Some(format!("{}\n", lines.join("\n")))
}
