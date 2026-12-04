//! Companion One-Time Tool Setup G-code generator (`tool_setup_gcode`).
//!
//! When any used tool is declared with `referenced: false` (individually or via
//! block-level `tools { referenced: false ... }`), ClearNC emits a dedicated,
//! crash-safe one-time Tool Touch-Off / Referencing program alongside the clean
//! production G-code. Operators run this setup program once at job setup, then
//! run the production program non-stop for the entire batch.

use std::collections::HashMap;

use crate::compiler_mill3::PickupMode;
use crate::expander::{EvalVal, ExpandedProgram};
use crate::machines::{self, ControllerDialect, MachineProfile};
use crate::motion::{MotionPlan, ToolSlot, ToolingMap};
use crate::turning_geom;

fn sanitize_comment(s: &str) -> String {
    s.chars()
        .map(|c| match c {
            '(' | ')' | ';' => ' ',
            other => other,
        })
        .collect::<String>()
        .to_ascii_uppercase()
}

fn push_comment(lines: &mut Vec<String>, dialect: ControllerDialect, text: &str) {
    let clean = sanitize_comment(text);
    if dialect == ControllerDialect::Siemens840d {
        lines.push(format!("; {clean}"));
    } else {
        lines.push(format!("({clean})"));
    }
}

fn push_m00(lines: &mut Vec<String>, dialect: ControllerDialect, text: &str) {
    let clean = sanitize_comment(text);
    if dialect == ControllerDialect::Siemens840d {
        lines.push(format!("M00 ; {clean}"));
    } else {
        lines.push(format!("M00 ({clean})"));
    }
}

fn build_slot_map(plan: &MotionPlan, tooling_map: Option<&ToolingMap>) -> HashMap<String, ToolSlot> {
    let mut map = HashMap::new();
    for (idx, tname) in plan.tools_used.iter().enumerate() {
        let slot = tooling_map
            .and_then(|m| m.get(tname).copied())
            .unwrap_or_else(|| ToolSlot::simple(idx + 1));
        map.insert(tname.clone(), slot);
    }
    map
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

fn is_turning_tool_type(tt: &str) -> bool {
    matches!(
        tt,
        "od_turn" | "id_bore" | "od_groove" | "id_groove" | "od_thread" | "id_thread" | "part_off"
    )
}

fn is_centerline_lathe_tool(tt: &str) -> bool {
    matches!(
        tt,
        "twist_drill" | "center_drill" | "spot_drill" | "reamer" | "tap" | "rigid_tap" | "bar_stop"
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

fn infer_lathe_z_ref_label(prog: &ExpandedProgram) -> String {
    if let Some(first) = prog.setups.first() {
        let z0 = first
            .datum
            .get("z_zero")
            .or_else(|| first.datum.get("z0"))
            .and_then(EvalVal::as_str)
            .unwrap_or("finished_front_face")
            .to_ascii_lowercase();
        if matches!(z0.as_str(), "jaw_stop" | "chuck_face" | "back_face" | "collet_face") {
            return "CHUCK JAW STOP BACK FACE Z0".into();
        }
    }
    "SKIMMED FRONT FACE Z0".into()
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

fn emit_safe_home(lines: &mut Vec<String>, dialect: ControllerDialect, is_lathe_like: bool) {
    lines.push("M05".into());
    lines.push("M09".into());
    match dialect {
        ControllerDialect::Siemens840d => {
            if is_lathe_like {
                lines.push("SUPA G00 X300. Z300. D0".into());
            } else {
                lines.push("SUPA G00 Z0. D0".into());
            }
        }
        ControllerDialect::OkumaOsp => {
            if is_lathe_like {
                lines.push("G00 X300. Z300.".into());
            } else {
                lines.push("G30 P1".into());
            }
        }
        _ => {
            if is_lathe_like {
                lines.push("G28 U0.".into());
                lines.push("G28 W0.".into());
            } else {
                lines.push("G91 G28 Z0.".into());
                lines.push("G90".into());
            }
        }
    }
}

fn emit_tool_select(
    lines: &mut Vec<String>,
    dialect: ControllerDialect,
    is_lathe_like: bool,
    tname: &str,
    slot: ToolSlot,
) {
    let st = slot.tool_number;
    let off = slot.h_offset();
    let label = sanitize_comment(tname);
    if is_lathe_like {
        match dialect {
            ControllerDialect::Siemens840d => {
                lines.push(format!("T{st} D1 ; {label}"));
            }
            ControllerDialect::OkumaOsp => {
                lines.push(format!("T{off:02}{st:02}{off:02} ({label})"));
            }
            _ => {
                lines.push(format!("T{st:02}{off:02} ({label})"));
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

/// Generate a companion one-time Tool Setup G-code program if one or more used tools
/// are marked `referenced: false`. Returns `None` when all used tools are already referenced.
pub fn generate_tool_setup_gcode(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    controller: &str,
    tooling_map: Option<&ToolingMap>,
    main_program_number: u32,
    pickup_mode: PickupMode,
) -> Option<String> {
    let unreferenced: Vec<&String> = plan
        .tools_used
        .iter()
        .filter(|tname| {
            prog.tools
                .get(*tname)
                .and_then(|tf| tf.get("referenced"))
                .and_then(EvalVal::as_bool)
                == Some(false)
        })
        .collect();

    if unreferenced.is_empty() {
        return None;
    }

    let machine: MachineProfile = machines::resolve_machine(controller)
        .or_else(|| {
            let fallback = match prog.flavor.as_str() {
                "lathe" => "syntec_22ta",
                "mill_5axis" => "fanuc_31ib5",
                "mill_turn" => "mazak_integrex_i200",
                _ => "mitsubishi_m80",
            };
            machines::resolve_machine(fallback)
        })
        .expect("fallback machine must exist");

    let dialect = machine.dialect;
    let is_lathe = prog.flavor == "lathe";
    let is_millturn = prog.flavor == "mill_turn";
    let is_lathe_like = is_lathe || is_millturn;
    let slot_map = build_slot_map(plan, tooling_map);
    let setup_num = setup_program_number(main_program_number);
    let mode_label = match pickup_mode {
        PickupMode::Probe => "AUTO TOOL-SETTER PRESET",
        PickupMode::Manual | PickupMode::GuidedMacro => "MANUAL SKIM-CUT & TOUCH-OFF - NO PROBE",
    };

    let mut lines: Vec<String> = Vec::new();

    // 1. Dialect-native program header
    match dialect {
        ControllerDialect::Siemens840d => {
            lines.push(format!("; {}.MPF", siemens_setup_ident(&prog.name)));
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
            lines.push("%".into());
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
            lines.push("%".into());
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
    let turning_stock = if is_lathe_like {
        let ts = turning_geom::resolve_turning_stock(&prog.stock, 50.0);
        if ts.is_hex_bar {
            push_comment(
                &mut lines,
                dialect,
                &format!(
                    "STOCK: HEX BAR AF {:.2}MM / AC ENVELOPE DIA {:.2}MM",
                    ts.across_flats_mm, ts.envelope_dia_mm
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
    let mill_z_ref = infer_mill_z_ref_label(prog);
    push_comment(
        &mut lines,
        dialect,
        "SAFETY: NO RAPID APPROACH TO WORKPIECE - ALL INDEXING OCCURS AT MACHINE HOME",
    );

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

        lines.push(String::new());
        push_comment(
            &mut lines,
            dialect,
            &format!(
                "TOOL {}/{}: {} [TYPE: {}, {}, OFFSET {}]",
                idx + 1,
                unreferenced.len(),
                tname,
                tt,
                if is_lathe_like {
                    format!("STATION T{st:02}")
                } else {
                    format!("POCKET T{st}")
                },
                if is_lathe_like {
                    format!("{h_off:02}")
                } else {
                    format!("H{h_off:02}/D{d_off:02}")
                }
            ),
        );

        emit_safe_home(&mut lines, dialect, is_lathe_like);
        emit_tool_select(&mut lines, dialect, is_lathe_like, tname, slot);

        if pickup_mode == PickupMode::Probe && tt != "touch_probe" && tt != "bar_stop" {
            // Native controller tool-setter measurement cycle
            match dialect {
                ControllerDialect::Siemens840d => {
                    if is_lathe_like && (is_turning_tool_type(tt) || is_centerline_lathe_tool(tt)) {
                        lines.push(format!(
                            "CYCLE982(1,1,1,0,0,0,0,0,0,0) ; AUTO TOOL-SETTER MEASURE {tname}"
                        ));
                    } else {
                        lines.push(format!(
                            "CYCLE971(1,1,1,0,0,0,0,0) ; AUTO TOOL-SETTER LENGTH MEASURE {tname}"
                        ));
                    }
                }
                ControllerDialect::OkumaOsp => {
                    lines.push(format!(
                        "CALL OO30 PMOD=1 (AUTO TOOL-SETTER MEASURE {})",
                        sanitize_comment(tname)
                    ));
                }
                _ => {
                    lines.push(format!(
                        "G65 P9858 T{st} H{h_off} (AUTO TOOL-SETTER MEASURE {})",
                        sanitize_comment(tname)
                    ));
                }
            }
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

        if is_lathe_like && (is_turning_tool_type(tt) || is_centerline_lathe_tool(tt)) {
            let stock_dia = turning_stock
                .as_ref()
                .map(|s| s.envelope_dia_mm)
                .unwrap_or(50.0);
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
                ("od_groove" | "part_off", _) => 8,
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
                            "STEP 2 - Z0: SKIM {} -> RETRACT X ONLY - DO NOT MOVE Z -> STOP SPINDLE -> Z0 MEASURE IN OFFSET {h_off:02}",
                            lathe_z_ref.trim_start_matches("SKIMMED ")
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 3 - X: SKIM OD ~10MM ON {stock_dia:.1}MM BAR -> RETRACT Z ONLY - DO NOT MOVE X -> STOP SPINDLE -> MICROMETER -> X<DIA> MEASURE IN OFFSET {h_off:02}"
                        ),
                    );
                    let geom_msg = if uses_ctrl_tnrc {
                        format!(
                            "STEP 4 - GEOM: CONTROLLER G41/G42 -> SET R={nose_rad:.2}MM AND TIP T={tip_dir} IN OFFSET {h_off:02}"
                        )
                    } else {
                        format!(
                            "STEP 4 - GEOM: CAM G40 MODE -> SET R=0.00 IN OFFSET {h_off:02} [INSERT R={nose_rad:.2}MM, TIP T={tip_dir}]"
                        )
                    };
                    push_comment(&mut lines, dialect, &geom_msg);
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
                            "STEP 2 - X: TOUCH TIP TO SKIMMED KNOWN OD WITH 0.05MM FEELER -> X<OD+0.10> MEASURE IN OFFSET {h_off:02} [DIAL IN WITH THREAD GAUGE + X WEAR]"
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 3 - Z0: TOUCH TIP TO {lathe_z_ref} WITH 0.05MM FEELER -> Z0.05 MEASURE IN OFFSET {h_off:02}"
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
                            "STEP 2 - X: SKIM INSIDE BORE [MIN DIA {min_bore:.1}MM] -> RETRACT Z ONLY - DO NOT MOVE X -> STOP SPINDLE -> BORE MIC -> X<DIA> MEASURE IN OFFSET {h_off:02}"
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 3 - Z0: SPINDLE OFF -> TOUCH TIP TO {lathe_z_ref} WITH 0.05MM FEELER -> Z0.05 MEASURE IN OFFSET {h_off:02}"
                        ),
                    );
                    let geom_msg = if uses_ctrl_tnrc {
                        format!(
                            "STEP 4 - GEOM: CONTROLLER G41/G42 -> SET R={nose_rad:.2}MM AND TIP T={tip_dir} IN OFFSET {h_off:02}"
                        )
                    } else {
                        format!(
                            "STEP 4 - GEOM: CAM G40 MODE -> SET R=0.00 IN OFFSET {h_off:02} [INSERT R={nose_rad:.2}MM, TIP T={tip_dir}]"
                        )
                    };
                    push_comment(&mut lines, dialect, &geom_msg);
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
                            "STEP 2 - X: TOUCH TIP TO SKIMMED KNOWN ID BORE [MIN {min_bore:.1}MM] WITH 0.05MM FEELER -> X<BORE-0.10> MEASURE [DIAL IN WITH PLUG GAUGE + X WEAR]"
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 3 - Z0: TOUCH TIP TO {lathe_z_ref} WITH 0.05MM FEELER -> Z0.05 MEASURE IN OFFSET {h_off:02}"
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
                    push_comment(&mut lines, dialect, "STEP 1: SWITCH CONTROLLER TO JOG/MPG MODE");
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 2 - X: SKIM OD [RETRACT Z ONLY] + MICROMETER, OR TOUCH SKIMMED KNOWN OD WITH 0.05MM FEELER -> X<DIA> MEASURE IN OFFSET {h_off:02}"
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 3 - Z0: SPINDLE OFF -> TOUCH {ref_edge} OF {width:.2}MM BLADE TO {lathe_z_ref} WITH 0.05MM FEELER -> Z0.05 MEASURE IN OFFSET {h_off:02}"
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
                    push_comment(&mut lines, dialect, "STEP 1: KEEP SPINDLE OFF - SWITCH TO JOG/MPG MODE");
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 2 - X: TOUCH KNOWN SKIMMED ID BORE WALL WITH 0.05MM FEELER -> X<BORE-0.10> MEASURE IN OFFSET {h_off:02}"
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 3 - Z0: TOUCH {ref_edge} OF {width:.2}MM BLADE TO {lathe_z_ref} WITH 0.05MM FEELER -> Z0.05 MEASURE IN OFFSET {h_off:02}"
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        "STEP 4: RETRACT CLEAR OF BORE IN JOG, RETURN TO AUTO, PRESS CYCLE START",
                    );
                }
                "bar_stop" => {
                    push_comment(&mut lines, dialect, "STEP 1: KEEP SPINDLE OFF - SWITCH TO JOG/MPG MODE");
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 2: SET X=0.000 [TURRET CENTERLINE] AND TOUCH STOP FACE TO {lathe_z_ref} -> Z0 MEASURE IN OFFSET {h_off:02}"
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        "STEP 3: RETRACT CLEAR IN JOG, RETURN TO AUTO, PRESS CYCLE START",
                    );
                }
                _ => {
                    // twist_drill, center_drill, spot_drill, reamer, tap, rigid_tap
                    let depth_ref = tf
                        .get("depth_ref")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("full_dia");
                    push_comment(&mut lines, dialect, "STEP 1: KEEP SPINDLE OFF - SWITCH TO JOG/MPG MODE");
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 2 - X: NO OD TOUCH NEEDED - TURRET BORE IS ON SPINDLE CENTERLINE -> SET X=0.000 IN OFFSET {h_off:02}"
                        ),
                    );
                    let tip_note = if depth_ref == "full_dia" && matches!(tt, "twist_drill" | "center_drill" | "spot_drill") {
                        " [ALWAYS TOUCH DRILL TIP - CLEARNC ADDS POINT CONE AUTOMATICALLY]"
                    } else {
                        ""
                    };
                    push_comment(
                        &mut lines,
                        dialect,
                        &format!(
                            "STEP 3 - Z0: TOUCH TOOL TIP TO {lathe_z_ref} WITH 0.05MM FEELER -> Z0.05 MEASURE IN OFFSET {h_off:02}{tip_note}"
                        ),
                    );
                    push_comment(
                        &mut lines,
                        dialect,
                        "STEP 4: RETRACT CLEAR IN JOG, RETURN TO AUTO, PRESS CYCLE START",
                    );
                }
            }

            if let Some(sub_off) = tf
                .get("sub_spindle_offset")
                .or_else(|| tf.get("second_offset"))
                .and_then(EvalVal::as_qty)
                .map(|q| q.value.round() as usize)
            {
                push_comment(
                    &mut lines,
                    dialect,
                    &format!(
                        "DUAL-SPINDLE: ALSO TOUCH OFF SUB-SPINDLE REGISTER OFFSET {sub_off:02} AGAINST SUB-SPINDLE FACE"
                    ),
                );
            }

            push_m00(
                &mut lines,
                dialect,
                &format!("TOUCH OFF T{st:02}{h_off:02} {tname} -> PRESS CYCLE START FOR NEXT TOOL"),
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
                && tf.get("depth_ref").and_then(EvalVal::as_str).unwrap_or("full_dia") == "full_dia"
            {
                " [ALWAYS TOUCH DRILL TIP - CLEARNC ADDS POINT CONE]"
            } else {
                ""
            };

            push_comment(&mut lines, dialect, "STEP 1: KEEP SPINDLE OFF - SWITCH TO JOG/MPG MODE");
            push_comment(
                &mut lines,
                dialect,
                &format!(
                    "STEP 2 - Z LENGTH H{h_off:02}: TOUCH {touch_pt} TO {mill_z_ref} -> PRESS Z MEASURE INTO H{h_off:02}{depth_note}"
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
                &format!("TOUCH OFF T{st} H{h_off:02} {tname} -> PRESS CYCLE START FOR NEXT TOOL"),
            );
        }
    }

    // 4. Safe Footer & Program End
    lines.push(String::new());
    emit_safe_home(&mut lines, dialect, is_lathe_like);
    let noun = if unreferenced.len() == 1 { "TOOL" } else { "TOOLS" };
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
            lines.push("%".into());
        }
    }

    Some(format!("{}\n", lines.join("\n")))
}
