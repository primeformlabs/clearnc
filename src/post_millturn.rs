//! Mazak INTEGREX i-200ST (Matrix 2 — Single-Channel EIA/ISO Multi-Tasking Mill-Turn)
//! post-processor + exact step-to-G-code SourceMap.
//!
//! Emits full shop-floor ISO modal output with authentic Mazak Matrix 2 codes:
//! - Turning mode: `M202`, `G18`, `G99`, `G50 S..`, `G96`/`G97`, `T{st:02}{st:02}`, `G00`/`G01`/`G02`/`G03`/`G74`/`G92`
//! - Milling mode: `M200`, `G17`, `G94`, `M212`/`M210` C-axis brake unclamp/clamp,
//!   `G68.2` + `G53.1` + `G69` tilted working plane, `M203 S..` / `M205` live spindle,
//!   `M29 S..` + `G99 G84` + `G80` rigid tap
//! - Automated Sub-Spindle Handoff: `M511` spindle phase/speed sync, `G00 W..` sub-spindle approach,
//!   `M306` sub-chuck clamp, synchronized part-off, `M207` main chuck unclamp, `G28 W0.` retract, `G55` Op 2 offset

use std::collections::{BTreeMap, HashMap};

use crate::gcode_sanitize::{
    sanitize_comment_body, sanitize_lines_in_place, truncate_comment_body, wrap_comment_lines,
};
use crate::machines::ControllerDialect;
use crate::motion::{MillTurnPostOptions, MotionPlan, SourceMap, TraceEntry};

fn fmt_num(v: f64) -> String {
    let r = (v * 1000.0).round() / 1000.0;
    if r == 0.0 {
        return "0.".into();
    }
    let s = format!("{r:.3}");
    let mut out = s.trim_end_matches('0').to_string();
    if !out.contains('.') {
        out.push('.');
    }
    out
}

fn comment(text: &str) -> String {
    let clean = sanitize_comment_body(text, ControllerDialect::MazakEia);
    if clean.is_empty() {
        "CLEARNC".into()
    } else {
        truncate_comment_body(&clean, 68)
    }
}

fn ref_comment(text: &str) -> String {
    let clean = sanitize_comment_body(text, ControllerDialect::MazakEia);
    if clean.is_empty() {
        "CLEARNC".into()
    } else {
        truncate_comment_body(&clean, 70)
    }
}

fn emit_millturn_referencing_summary(
    lines: &mut Vec<String>,
    setup: &crate::motion::SetupMotion,
    pocket_map: &HashMap<String, usize>,
    dialect: crate::machines::ControllerDialect,
) {
    if setup.datum_comments.is_empty() {
        return;
    }
    let is_siemens = dialect == crate::machines::ControllerDialect::Siemens840d;
    let is_okuma = dialect == crate::machines::ControllerDialect::OkumaOsp;
    let max_inner = crate::gcode_sanitize::ControllerGcodeLimits::for_dialect(dialect)
        .max_comment_line_len
        .saturating_sub(2);
    let push_c = |lines: &mut Vec<String>, body: &str| {
        if body.contains(" | ") {
            let mut cur = String::new();
            for clause in body.split(" | ") {
                let clean_clause = sanitize_comment_body(clause, dialect);
                if clean_clause.is_empty() {
                    continue;
                }
                if cur.is_empty() {
                    cur = clean_clause;
                } else if cur.len() + 3 + clean_clause.len() <= max_inner {
                    cur.push_str(" / ");
                    cur.push_str(&clean_clause);
                } else {
                    lines.extend(wrap_comment_lines(&cur, dialect));
                    cur = clean_clause;
                }
            }
            if !cur.is_empty() {
                lines.extend(wrap_comment_lines(&cur, dialect));
            }
        } else {
            lines.extend(wrap_comment_lines(body, dialect));
        }
    };
    push_c(lines, "MILL-TURN REFERENCING CONTRACT");
    for dc in &setup.datum_comments {
        push_c(lines, &format!("REF: {dc}"));
    }
    let mut seen_tools: Vec<String> = Vec::new();
    for mv in &setup.moves {
        if mv.kind != "tool_change" {
            continue;
        }
        let Some(tn) = mv.tool_name.as_deref() else {
            continue;
        };
        if seen_tools.iter().any(|s| s == tn) {
            continue;
        }
        seen_tools.push(tn.to_string());
        let pk = pocket_map.get(tn).copied().unwrap_or(1);
        let tcode = if is_siemens {
            format!("T{pk} D1")
        } else if is_okuma {
            format!("T{pk:02}{pk:02}{pk:02}")
        } else {
            format!("T{pk:02}{pk:02}")
        };
        let mut parts: Vec<String> = Vec::new();
        if let Some(m) = mv.meta["mounting"].as_str() {
            parts.push(format!("MOUNT={}", m.to_ascii_uppercase()));
        }
        if let Some(gl) = mv.meta["gauge_len_mm"].as_f64() {
            parts.push(format!("GAUGE={gl:.1}MM"));
        }
        if let Some(so) = mv.meta["sub_spindle_offset"].as_u64() {
            let so_lbl = if is_siemens {
                format!("SUB_OFF=D{so}")
            } else {
                format!("SUB_OFF={so:02}")
            };
            parts.push(so_lbl);
        }
        if let Some(re) = mv.meta["ref_edge_label"].as_str() {
            let bw = mv.meta["blade_width_mm"].as_f64().unwrap_or(3.0);
            parts.push(format!("REF_EDGE={re} W={bw:.2}MM"));
        }
        if let Some(dr) = mv.meta["depth_ref"].as_str() {
            parts.push(format!("DEPTH_REF={}", dr.to_ascii_uppercase()));
        }
        if let Some(cm) = mv.meta["comp_mode"].as_str() {
            if cm == "controller" {
                if let Some(tnrc) = mv.meta["tnrc"].as_str() {
                    let tip = mv.meta["eff_tip_direction"].as_i64().unwrap_or(3);
                    let nr = mv.meta["nose_rad_mm"].as_f64().unwrap_or(0.0);
                    parts.push(format!("COMP=CTRL {tnrc} R={nr:.2} T={tip}"));
                } else {
                    parts.push("COMP=CONTROLLER".into());
                }
            } else {
                parts.push(format!("COMP={}", cm.to_ascii_uppercase()));
            }
        }
        if parts.is_empty() {
            let tt = mv.meta["tool_type"].as_str().unwrap_or("TOOL");
            parts.push(tt.to_ascii_uppercase());
        }
        push_c(
            lines,
            &format!("REF {tcode} {}: {}", tn.to_ascii_uppercase(), parts.join(" | ")),
        );
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Default)]
enum MtTurnFeedMode {
    #[default]
    PerRev,
    PerMin,
}

#[derive(Default)]
struct MtModalState {
    g_mode: Option<u8>,
    x: Option<String>,
    y: Option<String>,
    z: Option<String>,
    f: Option<String>,
    turn_feed_mode: MtTurnFeedMode,
}

impl MtModalState {
    fn reset(&mut self) {
        let tfm = self.turn_feed_mode;
        *self = Self::default();
        self.turn_feed_mode = tfm;
    }

    fn ensure_turn_feed_mode(
        &mut self,
        lines: &mut Vec<String>,
        desired: Option<&str>,
        per_min_code: &str,
        per_rev_code: &str,
    ) {
        let target = match desired {
            Some("mm_min") => MtTurnFeedMode::PerMin,
            Some("mm_rev") => MtTurnFeedMode::PerRev,
            _ => return,
        };
        if self.turn_feed_mode != target {
            lines.push(match target {
                MtTurnFeedMode::PerMin => per_min_code.to_string(),
                MtTurnFeedMode::PerRev => per_rev_code.to_string(),
            });
            self.turn_feed_mode = target;
            self.f = None;
        }
    }

    fn restore_turn_per_rev(&mut self, lines: &mut Vec<String>, per_rev_code: &str) {
        if self.turn_feed_mode != MtTurnFeedMode::PerRev {
            lines.push(per_rev_code.to_string());
            self.turn_feed_mode = MtTurnFeedMode::PerRev;
            self.f = None;
        }
    }
}

fn fmt_prove_banner_line(is_siemens: bool) -> String {
    const BANNER: &str =
        "=== FIRST-ARTICLE PROVING MODE: M01 ACTIVE, CHECK DTG BEFORE Z APPROACH ===";
    if is_siemens {
        format!("; {BANNER}")
    } else {
        format!("({BANNER})")
    }
}

fn fmt_prove_z_check_comment(is_siemens: bool, z_target_mm: f64) -> String {
    let msg = format!(
        "PROVE CHECK: Z-APPROACH TO Z{:+.3} - VERIFY DTG & RAPID OVERRIDE 25%",
        z_target_mm
    );
    if is_siemens {
        format!("; {msg}")
    } else {
        format!("({msg})")
    }
}

fn fmt_mt_comment(is_siemens: bool, body: &str) -> String {
    let clean = ref_comment(body);
    if is_siemens {
        format!("; {clean}")
    } else {
        format!("({clean})")
    }
}

fn compute_setup_max_rpm(
    setup: &crate::motion::SetupMotion,
    machine: &crate::machines::MachineProfile,
) -> i64 {
    let cap = machine.kinematics.max_spindle_rpm.max(1) as i64;
    let plan_max = setup
        .moves
        .iter()
        .filter_map(|m| m.max_rpm)
        .map(|r| r.round() as i64)
        .find(|&r| r > 0)
        .unwrap_or(3000);
    plan_max.clamp(1, cap)
}

fn next_step_has_tool_change_or_transfer(moves: &[crate::motion::Move], idx: usize) -> bool {
    let Some(cur) = moves.get(idx) else {
        return false;
    };
    for m in &moves[idx + 1..] {
        if m.step_index != cur.step_index || m.step_title != cur.step_title {
            break;
        }
        match m.kind.as_str() {
            "tool_change" | "part_transfer" => return true,
            "coolant" | "rapid" => continue,
            "spindle" if m.spindle_dir.as_deref() == Some("stop") => continue,
            _ => break,
        }
    }
    false
}

#[allow(clippy::too_many_arguments)]
fn emit_millturn_safe_restart_header(
    lines: &mut Vec<String>,
    n_block: &mut u32,
    step_index: usize,
    step_title: &str,
    transition_tag: Option<&str>,
    tool_label: Option<&str>,
    in_mill_mode: bool,
    active_spindle: &str,
    work_offset: &str,
    max_rpm: i64,
    machine: &crate::machines::MachineProfile,
) {
    let n = *n_block;
    *n_block += 100;
    let is_siemens = machine.dialect == crate::machines::ControllerDialect::Siemens840d;
    let is_okuma = machine.dialect == crate::machines::ControllerDialect::OkumaOsp;

    let step_lbl_raw = if step_index > 0 {
        format!("STEP {step_index} {}", comment(step_title))
    } else if !step_title.trim().is_empty() {
        comment(step_title)
    } else {
        "RESUME".to_string()
    };
    let step_lbl: String = if step_lbl_raw.len() > 44 {
        step_lbl_raw[..44].trim_end().to_string()
    } else {
        step_lbl_raw
    };
    let mut desc = format!("SAFE RESTART N{n} - {step_lbl}");
    if let Some(tag) = transition_tag {
        desc.push_str(&format!(" - {tag}"));
    }
    if let Some(tl) = tool_label {
        desc.push_str(&format!(" - TOOL {tl}"));
    }
    lines.push(fmt_mt_comment(is_siemens, &desc));

    let c_unclamp = machine
        .options
        .c_axis_unclamp_mcode
        .as_deref()
        .or(machine.options.rotary_unclamp_mcode.as_deref());

    if is_siemens {
        if in_mill_mode {
            lines.push(format!("N{n} G17 G40 G80 G90 G94"));
            lines.push("CYCLE800()".into());
            lines.push("M05".into());
            lines.push("SPOS=0".into());
            lines.push("DIAMOF".into());
        } else {
            lines.push(format!("N{n} G18 G40 G80 G97 G95 G90"));
            lines.push("CYCLE800()".into());
            lines.push("M05".into());
            lines.push(if active_spindle == "sub" {
                "SETMS(2)".into()
            } else {
                "SETMS(1)".into()
            });
            lines.push("DIAMON".into());
        }
        lines.push(work_offset.to_string());
        lines.push(format!("LIMS={max_rpm}"));
        lines.push("SUPA G00 Z0. D0".into());
        lines.push("M01".into());
    } else if is_okuma {
        if in_mill_mode {
            lines.push(format!("N{n} G17 G40 G80 G90 G94"));
            lines.push("G53".into());
            lines.push("M12".into());
            if let Some(m) = c_unclamp {
                lines.push(m.to_string());
            }
            lines.push("M05".into());
            lines.push("M110".into());
        } else {
            lines.push(format!("N{n} G18 G40 G80 G97 G95 G90"));
            lines.push("G53".into());
            lines.push("M12".into());
            if let Some(m) = c_unclamp {
                lines.push(m.to_string());
            }
            lines.push("M109".into());
            lines.push("M05".into());
        }
        lines.push("G30 P1".into());
        lines.push(if active_spindle == "sub" {
            "G141".into()
        } else {
            "G140".into()
        });
        lines.push(work_offset.to_string());
        lines.push(format!("G50 S{max_rpm}"));
        lines.push("M01".into());
    } else {
        if in_mill_mode {
            lines.push(format!("N{n} G17 G21 G40 G49 G69 G80 G90 G94"));
            lines.push("M205".into());
            if let Some(m) = c_unclamp {
                lines.push(m.to_string());
            }
            lines.push(if active_spindle == "sub" {
                "M305".into()
            } else {
                "M05".into()
            });
            lines.push("M200".into());
        } else {
            lines.push(format!("N{n} G18 G21 G40 G69 G80 G97 G99 G90"));
            lines.push("M205".into());
            if let Some(m) = c_unclamp {
                lines.push(m.to_string());
            }
            lines.push("M202".into());
            lines.push(if active_spindle == "sub" {
                "M305".into()
            } else {
                "M05".into()
            });
        }
        lines.push(work_offset.to_string());
        lines.push(format!("G50 S{max_rpm}"));
        lines.push("G91 G28 X0. Z0.".into());
        lines.push("G90".into());
        lines.push("M01".into());
    }
}

fn take_pending_restart_tag(
    pending_mode_restart: &mut Option<&'static str>,
    pending_handoff_restart: &mut bool,
) -> Option<&'static str> {
    match (pending_mode_restart.take(), *pending_handoff_restart) {
        (Some(m), true) => {
            *pending_handoff_restart = false;
            Some(m)
        }
        (Some(m), false) => Some(m),
        (None, true) => {
            *pending_handoff_restart = false;
            Some("SUB-SPINDLE HANDOFF")
        }
        (None, false) => None,
    }
}

pub fn post_millturn(
    plan: &MotionPlan,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    program_number: u32,
) -> Result<(BTreeMap<String, String>, SourceMap), String> {
    post_millturn_with_options(
        plan,
        controller,
        tooling_map,
        program_number,
        &MillTurnPostOptions::default(),
    )
}

/// Post-process a mill-turn `MotionPlan` with explicit `MillTurnPostOptions` (`prove_mode`,
/// `safe_restart`) across all supported mill-turn controller dialects.
pub fn post_millturn_with_options(
    plan: &MotionPlan,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    program_number: u32,
    opts: &MillTurnPostOptions,
) -> Result<(BTreeMap<String, String>, SourceMap), String> {
    let machine = crate::machines::resolve_machine_for_flavor(controller, "mill_turn")?;
    Ok(post_millturn_for_machine_with_options(
        plan,
        &machine,
        controller,
        tooling_map,
        program_number,
        opts,
    ))
}

/// Post-process a mill-turn `MotionPlan` for an explicit `MachineProfile` (Mazak/Fanuc EIA,
/// Okuma OSP, or Siemens SINUMERIK 840D sl / ONE).
pub fn post_millturn_for_machine(
    plan: &MotionPlan,
    machine: &crate::machines::MachineProfile,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    program_number: u32,
) -> (BTreeMap<String, String>, SourceMap) {
    post_millturn_for_machine_with_options(
        plan,
        machine,
        controller,
        tooling_map,
        program_number,
        &MillTurnPostOptions::default(),
    )
}

/// Post-process a mill-turn `MotionPlan` for an explicit `MachineProfile` with
/// `MillTurnPostOptions` (`prove_mode`, `safe_restart`).
pub fn post_millturn_for_machine_with_options(
    plan: &MotionPlan,
    machine: &crate::machines::MachineProfile,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    program_number: u32,
    opts: &MillTurnPostOptions,
) -> (BTreeMap<String, String>, SourceMap) {
    let pocket_map: HashMap<String, usize> = plan.resolve_pocket_map(tooling_map);

    if machine.dialect == crate::machines::ControllerDialect::OkumaOsp {
        return post_millturn_okuma_osp(
            plan,
            machine,
            controller,
            &pocket_map,
            program_number,
            opts,
        );
    }
    if machine.dialect == crate::machines::ControllerDialect::Siemens840d {
        return post_millturn_siemens_840d(
            plan,
            machine,
            controller,
            &pocket_map,
            opts,
        );
    }

    let emit_safe_restart = opts.safe_restart || opts.prove_mode;
    let machine_max_rpm = machine.kinematics.max_spindle_rpm.max(1) as i64;
    let mut out_files = BTreeMap::new();
    let mut entries = Vec::new();

    for setup in &plan.setups {
        let mut lines: Vec<String> = Vec::new();
        let prog_no = program_number + (setup.index as u32) - 1;
        let wo = if setup.work_offset.is_empty() {
            "G54".to_string()
        } else {
            setup.work_offset.clone()
        };

        lines.push("%".into());
        lines.push(format!(
            "O{prog_no:04} ({} - {})",
            comment(&plan.program_name),
            comment(&setup.title)
        ));
        lines.push(format!(
            "(CLEARNC MILL-TURN | CONTROLLER: {} | MATERIAL: {})",
            comment(&machine.header_label()),
            comment(&plan.material)
        ));
        if opts.prove_mode {
            lines.push(fmt_prove_banner_line(false));
        }
        for hook in &machine.hooks.program_header_lines {
            lines.push(hook.clone());
        }
        lines.push("G21 G40 G80 G90".into());
        lines.push("G69 (CANCEL TILTED WORK PLANE)".into());
        lines.push(wo.clone());
        emit_millturn_referencing_summary(&mut lines, setup, &pocket_map, machine.dialect);

        let mut in_mill_mode = false;
        let mut twp_active = false;
        let mut canned_active = false;
        let mut active_pocket = 1usize;
        let mut h_active = false;
        let mut active_spindle = "main";
        let mut active_sub_wo = "G55".to_string();
        let mut needs_retract_after_transfer = false;
        let mut modal = MtModalState::default();
        let mut next_restart_n = 100u32;
        let mut has_active_tool = false;
        let mut cur_max_rpm = compute_setup_max_rpm(setup, machine);
        let mut pending_mode_restart: Option<&'static str> = None;
        let mut pending_handoff_restart = false;
        let mut just_restarted_for_transfer = false;
        let mut need_prove_z_check = false;

        let mut cur_step: Option<(usize, String, usize, usize, Vec<String>)> = None;

        for (mv_idx, mv) in setup.moves.iter().enumerate() {
            if mv.op_kind != "setup_end" {
                let same = cur_step
                    .as_ref()
                    .is_some_and(|(idx, ttl, _, _, _)| *idx == mv.step_index && ttl == &mv.step_title);
                if !same {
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
                    lines.push(format!("(STEP {}: {})", mv.step_index, comment(&mv.step_title)));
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

            if canned_active && !matches!(mv.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap") {
                lines.push("G80".into());
                canned_active = false;
                modal.reset();
            }

            if let Some(auto_note) = mv.meta["auto_params_summary"].as_str() {
                let body = auto_note.strip_prefix("AUTO: ").unwrap_or(auto_note).replace('%', "PCT");
                lines.push(format!("(AUTO: {})", comment(&body)));
            }

            if let Some(mx) = mv.max_rpm {
                cur_max_rpm = (mx.round() as i64).clamp(1, machine_max_rpm);
            }
            if !matches!(
                mv.kind.as_str(),
                "tool_change" | "part_transfer" | "coolant" | "rapid" | "spindle"
            ) {
                just_restarted_for_transfer = false;
            }

            if emit_safe_restart
                && (pending_mode_restart.is_some() || pending_handoff_restart)
                && !matches!(
                    mv.kind.as_str(),
                    "tool_change"
                        | "part_transfer"
                        | "coolant"
                        | "rapid"
                        | "work_plane_off"
                        | "pause"
                        | "operator_stop"
                        | "optional_stop"
                        | "setup_end"
                        | "mode_mill"
                        | "mode_turn"
                )
            {
                let cur_wo = if active_spindle == "sub" {
                    active_sub_wo.as_str()
                } else {
                    wo.as_str()
                };
                let tag = take_pending_restart_tag(&mut pending_mode_restart, &mut pending_handoff_restart);
                emit_millturn_safe_restart_header(
                    &mut lines,
                    &mut next_restart_n,
                    mv.step_index,
                    &mv.step_title,
                    tag,
                    None,
                    in_mill_mode,
                    active_spindle,
                    cur_wo,
                    cur_max_rpm,
                    machine,
                );
                h_active = false;
                modal.reset();
                if opts.prove_mode {
                    need_prove_z_check = true;
                }
            }

            match mv.kind.as_str() {
                "mode_turn" => {
                    let was_mill = in_mill_mode;
                    if twp_active {
                        lines.push("G69 (CANCEL TILTED WORK PLANE)".into());
                        twp_active = false;
                    }
                    if h_active {
                        lines.push("G49".into());
                        h_active = false;
                    }
                    if in_mill_mode {
                        lines.push("M205 (STOP LIVE MILLING SPINDLE)".into());
                        lines.push("M212 (UNCLAMP C-AXIS BRAKE)".into());
                    }
                    active_spindle = mv.meta["spindle"].as_str().unwrap_or(active_spindle);
                    lines.push("M202 (MAZAK TURNING MODE)".into());
                    lines.push("G18 G99".into());
                    in_mill_mode = false;
                    just_restarted_for_transfer = false;
                    modal.turn_feed_mode = MtTurnFeedMode::PerRev;
                    modal.reset();
                    if emit_safe_restart && (was_mill || pending_handoff_restart) {
                        let tag = if pending_handoff_restart {
                            pending_handoff_restart = false;
                            if was_mill {
                                "SUB-SPINDLE HANDOFF | MILL -> TURN"
                            } else {
                                "SUB-SPINDLE HANDOFF"
                            }
                        } else {
                            "MILL -> TURN"
                        };
                        if next_step_has_tool_change_or_transfer(&setup.moves, mv_idx) {
                            pending_mode_restart = Some(tag);
                        } else {
                            let cur_wo = if active_spindle == "sub" {
                                active_sub_wo.as_str()
                            } else {
                                wo.as_str()
                            };
                            emit_millturn_safe_restart_header(
                                &mut lines,
                                &mut next_restart_n,
                                mv.step_index,
                                &mv.step_title,
                                Some(tag),
                                None,
                                false,
                                active_spindle,
                                cur_wo,
                                cur_max_rpm,
                                machine,
                            );
                            if opts.prove_mode {
                                need_prove_z_check = true;
                            }
                        }
                    }
                }
                "mode_mill" => {
                    if !in_mill_mode {
                        modal.restore_turn_per_rev(&mut lines, "G99");
                    }
                    let was_mill = in_mill_mode;
                    active_spindle = mv.meta["spindle"].as_str().unwrap_or(active_spindle);
                    let stop_turn = if active_spindle == "sub" { "M305" } else { "M05" };
                    lines.push(format!("{stop_turn} (STOP TURNING SPINDLE)"));
                    lines.push("M200 (MAZAK MILLING MODE / C-AXIS ENABLE)".into());
                    lines.push("G17 G94".into());
                    in_mill_mode = true;
                    h_active = false;
                    just_restarted_for_transfer = false;
                    modal.reset();
                    if emit_safe_restart && (!was_mill || has_active_tool || pending_handoff_restart) {
                        let tag = if pending_handoff_restart {
                            pending_handoff_restart = false;
                            "SUB-SPINDLE HANDOFF | TURN -> MILL"
                        } else {
                            "TURN -> MILL"
                        };
                        if next_step_has_tool_change_or_transfer(&setup.moves, mv_idx) {
                            pending_mode_restart = Some(tag);
                        } else {
                            let cur_wo = if active_spindle == "sub" {
                                active_sub_wo.as_str()
                            } else {
                                wo.as_str()
                            };
                            emit_millturn_safe_restart_header(
                                &mut lines,
                                &mut next_restart_n,
                                mv.step_index,
                                &mv.step_title,
                                Some(tag),
                                None,
                                true,
                                active_spindle,
                                cur_wo,
                                cur_max_rpm,
                                machine,
                            );
                            if opts.prove_mode {
                                need_prove_z_check = true;
                            }
                        }
                    }
                }
                "tool_change" => {
                    if !in_mill_mode {
                        modal.restore_turn_per_rev(&mut lines, "G99");
                    }
                    if twp_active {
                        lines.push("G69".into());
                        twp_active = false;
                    }
                    let tn = mv.tool_name.as_deref().unwrap_or("TOOL");
                    let pk = pocket_map.get(tn).copied().unwrap_or(1);
                    active_pocket = pk;
                    if emit_safe_restart {
                        if in_mill_mode && h_active {
                            lines.push("G49".into());
                            h_active = false;
                        }
                        let cur_wo = if active_spindle == "sub" {
                            active_sub_wo.as_str()
                        } else {
                            wo.as_str()
                        };
                        let tool_lbl = if in_mill_mode {
                            format!("T{pk:02} {}", comment(tn))
                        } else if let Some(so) = mv.meta["active_offset"].as_u64() {
                            format!("T{pk:02}{:02} {}", so as usize, comment(tn))
                        } else {
                            format!("T{pk:02}{pk:02} {}", comment(tn))
                        };
                        let tag = take_pending_restart_tag(&mut pending_mode_restart, &mut pending_handoff_restart);
                        emit_millturn_safe_restart_header(
                            &mut lines,
                            &mut next_restart_n,
                            mv.step_index,
                            &mv.step_title,
                            tag,
                            Some(&tool_lbl),
                            in_mill_mode,
                            active_spindle,
                            cur_wo,
                            cur_max_rpm,
                            machine,
                        );
                        needs_retract_after_transfer = false;
                        just_restarted_for_transfer = true;
                    }
                    has_active_tool = true;
                    if opts.prove_mode {
                        need_prove_z_check = true;
                    }
                    if in_mill_mode {
                        if h_active {
                            lines.push("G49".into());
                            h_active = false;
                        }
                        if !emit_safe_restart {
                            lines.push("G91 G28 X0. Z0.".into());
                            lines.push("G90".into());
                        }
                        lines.push(format!("T{pk:02} M06 ({})", comment(tn)));
                        lines.push(if active_spindle == "sub" { active_sub_wo.clone() } else { wo.clone() });
                    } else if let Some(so) = mv.meta["active_offset"].as_u64() {
                        if needs_retract_after_transfer {
                            lines.push("G91 G28 X0. Z0.".into());
                            lines.push("G90".into());
                            needs_retract_after_transfer = false;
                        }
                        let so_u = so as usize;
                        lines.push(format!("T{pk:02}{so_u:02} ({} SUB-SPINDLE OFFSET)", comment(tn)));
                        if let Some(b_deg) = mv.meta["b_axis_flip_deg"].as_f64() {
                            lines.push(format!("G00 B{} (B-AXIS SUB-SPINDLE FLIP)", fmt_num(b_deg)));
                        }
                    } else {
                        if needs_retract_after_transfer {
                            lines.push("G91 G28 X0. Z0.".into());
                            lines.push("G90".into());
                            needs_retract_after_transfer = false;
                        }
                        lines.push(format!("T{pk:02}{pk:02} ({})", comment(tn)));
                    }
                    modal.reset();
                }
                "spindle" => {
                    if mv.spindle_dir.as_deref() == Some("stop") {
                        if in_mill_mode {
                            lines.push("M205".into());
                        } else {
                            lines.push(if active_spindle == "sub" { "M305".into() } else { "M05".into() });
                        }
                    } else if in_mill_mode {
                        let rpm = mv.spindle_rpm.unwrap_or(6000.0).round() as i64;
                        lines.push(format!("M203 S{rpm} (LIVE TOOL SPINDLE)"));
                    } else {
                        let is_ccw = mv.spindle_dir.as_deref() == Some("ccw");
                        let m_run = match (active_spindle == "sub", is_ccw) {
                            (true, true) => "M304",
                            (true, false) => "M303",
                            (false, true) => "M04",
                            (false, false) => "M03",
                        };
                        if let Some(vc) = mv.surface_speed_m_min {
                            if let Some(mx) = mv.max_rpm {
                                lines.push(format!("G50 S{}", mx.round() as i64));
                            }
                            lines.push(format!("G96 S{} {m_run}", vc.round() as i64));
                        } else if let Some(rpm) = mv.spindle_rpm {
                            lines.push(format!("G97 S{} {m_run}", rpm.round() as i64));
                        }
                    }
                }
                "coolant" => {
                    let c = mv.coolant.as_deref().unwrap_or("flood");
                    lines.push(match c {
                        "off" => "M09".into(),
                        "through_spindle" | "tsc" => "M51 (THROUGH-SPINDLE COOLANT)".into(),
                        _ => "M08".into(),
                    });
                }
                "work_plane_on" => {
                    let wname = mv.meta["name"].as_str().unwrap_or("PLANE");
                    let ox = mv.meta["origin"][0].as_f64().unwrap_or(0.0);
                    let oy = mv.meta["origin"][1].as_f64().unwrap_or(0.0);
                    let oz = mv.meta["origin"][2].as_f64().unwrap_or(0.0);
                    let b = mv.meta["tilt_b_deg"].as_f64().unwrap_or(0.0);
                    let c = mv.meta["rotate_c_deg"].as_f64().unwrap_or(0.0);
                    lines.push("G91 G28 X0. Z0.".into());
                    lines.push("G90".into());
                    lines.push("M212 (UNCLAMP C-AXIS BRAKE)".into());
                    lines.push(format!(
                        "(INTEGREX WORK PLANE: {} B={} C={})",
                        comment(wname),
                        fmt_num(b),
                        fmt_num(c)
                    ));
                    // The B head tilts about Y: Rz(C) * Ry(B) is Z-X-Z (C + 90, B, -90).
                    let (ei, ej, ek) = crate::compiler_mill5::g68_2_euler_zxz(0.0, b, c);
                    lines.push(format!(
                        "G68.2 X{} Y{} Z{} I{} J{} K{}",
                        fmt_num(ox),
                        fmt_num(oy),
                        fmt_num(oz),
                        fmt_num(ei),
                        fmt_num(ej),
                        fmt_num(ek)
                    ));
                    lines.push("G53.1 (ALIGN B-AXIS HEAD TO WORK PLANE)".into());
                    lines.push("M210 (CLAMP C-AXIS BRAKE)".into());
                    twp_active = true;
                    modal.reset();
                }
                "work_plane_off" => {
                    if twp_active {
                        lines.push("G91 G28 X0. Z0.".into());
                        lines.push("G90".into());
                        lines.push("M212 (UNCLAMP C-AXIS BRAKE)".into());
                        lines.push("G69 (CANCEL TILTED WORK PLANE)".into());
                        lines.push("G00 B0. C0.".into());
                        twp_active = false;
                        modal.reset();
                    }
                }
                "part_transfer" => {
                    let sub_grip = mv.meta["sub_grip_len_mm"].as_f64().unwrap_or(20.0);
                    let sync_rpm = mv.meta["sync_rpm"].as_f64().unwrap_or(800.0).round() as i64;
                    let at_z = mv.meta["at_z_mm"].as_f64().unwrap_or(-80.0);
                    let start_dia = mv.meta["start_dia_mm"].as_f64().unwrap_or(54.0);
                    let feed = mv.feed.unwrap_or(0.08);
                    let max_r = mv.max_rpm.unwrap_or(3000.0).round() as i64;
                    let vc = mv.surface_speed_m_min.unwrap_or(110.0).round() as i64;
                    let cool = mv.coolant.as_deref().unwrap_or("flood");
                    let sub_wo = mv.meta["sub_work_offset"].as_str().unwrap_or("G55");
                    let c_phase_explicit = mv.meta["c_phase_sync_explicit"].as_bool().unwrap_or(false);
                    let c_phase_on = mv.meta["c_phase_sync"].as_bool().unwrap_or(false);
                    let seat_mode = mv.meta["seat_mode"].as_str().unwrap_or("grip_len");

                    if emit_safe_restart {
                        if !just_restarted_for_transfer {
                            let cur_wo = if active_spindle == "sub" {
                                active_sub_wo.as_str()
                            } else {
                                wo.as_str()
                            };
                            let tag = pending_mode_restart.take().unwrap_or("SUB-SPINDLE HANDOFF");
                            let tl = mv.tool_name.as_deref().map(comment);
                            emit_millturn_safe_restart_header(
                                &mut lines,
                                &mut next_restart_n,
                                mv.step_index,
                                &mv.step_title,
                                Some(tag),
                                tl.as_deref(),
                                false,
                                active_spindle,
                                cur_wo,
                                cur_max_rpm,
                                machine,
                            );
                        } else if opts.prove_mode {
                            lines.push("M01 (OPTIONAL STOP - SUB-SPINDLE HANDOFF)".into());
                        }
                    }
                    just_restarted_for_transfer = false;

                    lines.push("(AUTOMATED SUB-SPINDLE HANDOFF: OP 1 TO OP 2)".into());
                    lines.push("M307 (SUB-SPINDLE CHUCK OPEN)".into());
                    lines.push(format!("G97 S{sync_rpm} M03"));
                    if !c_phase_explicit {
                        lines.push("M511 (SYNCHRONIZE MAIN AND SUB-SPINDLE PHASE/SPEED)".into());
                    } else if c_phase_on {
                        lines.push("M511 (SYNCHRONIZE MAIN AND SUB-SPINDLE SPEED)".into());
                        lines.push("M513 (LOCK C1-C2 PHASE SYNC)".into());
                    } else {
                        lines.push("M511 (SPEED SYNC ONLY - C-PHASE SYNC SKIPPED)".into());
                    }
                    if seat_mode == "shoulder_seat" {
                        let pre_w = (sub_grip - 2.0).max(0.0);
                        lines.push(format!("G00 W{} (PRE-POSITION FOR SHOULDER SEAT)", fmt_num(-pre_w)));
                        lines.push(format!("G31 W{} F200. (TORQUE-SKIP SHOULDER SEAT ADVANCE)", fmt_num(-sub_grip)));
                    } else {
                        lines.push(format!("G00 W{} (SUB-SPINDLE APPROACH TO GRIP)", fmt_num(-sub_grip)));
                    }
                    lines.push("M306 (SUB-SPINDLE CHUCK CLAMP)".into());
                    lines.push(format!("G50 S{max_r}"));
                    lines.push(format!("G96 S{vc} M03"));
                    lines.push(if cool == "through_spindle" { "M51".into() } else { "M08".into() });
                    if opts.prove_mode && need_prove_z_check {
                        lines.push(fmt_prove_z_check_comment(false, at_z));
                        need_prove_z_check = false;
                    }
                    lines.push(format!("G00 X{} Z{}", fmt_num(start_dia), fmt_num(at_z)));
                    modal.ensure_turn_feed_mode(&mut lines, mv.feed_mode.as_deref(), "G98", "G99");
                    lines.push(format!("G01 X0. F{} (SYNCHRONIZED PART-OFF)", fmt_num(feed)));
                    modal.restore_turn_per_rev(&mut lines, "G99");
                    lines.push(format!("G00 X{}", fmt_num(start_dia)));
                    lines.push("M09".into());
                    lines.push("M510 (CANCEL SPINDLE SYNC)".into());
                    lines.push("M207 (MAIN CHUCK UNCLAMP)".into());
                    lines.push("G28 W0. (RETRACT SUB-SPINDLE TO HOME)".into());
                    lines.push(format!("{sub_wo} (SWITCH TO SUB-SPINDLE OP 2 WORK OFFSET)"));
                    active_spindle = "sub";
                    active_sub_wo = sub_wo.to_string();
                    needs_retract_after_transfer = true;
                    pending_handoff_restart = true;
                    modal.reset();
                }
                "pause" | "operator_stop" => {
                    if !in_mill_mode {
                        modal.restore_turn_per_rev(&mut lines, "G99");
                    }
                    let reason = mv.meta["reason"].as_str().unwrap_or("OPERATOR ACTION");
                    lines.push(format!("M00 ({})", ref_comment(reason)));
                    modal.reset();
                }
                "optional_stop" => {
                    if !in_mill_mode {
                        modal.restore_turn_per_rev(&mut lines, "G99");
                    }
                    let reason = mv.meta["reason"].as_str().unwrap_or("OPERATOR CHECK");
                    lines.push(format!("M01 ({})", ref_comment(reason)));
                    modal.reset();
                }
                "probe_datum_z" => {
                    if !in_mill_mode {
                        modal.restore_turn_per_rev(&mut lines, "G99");
                    }
                    let ez = mv.meta["expected_z_mm"].as_f64().or(mv.z).unwrap_or(0.0);
                    let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.5);
                    let loc_wo = mv.meta["work_offset"].as_str().unwrap_or(&wo);
                    let wo_num = mv.meta["wo_num"].as_u64().unwrap_or(54);
                    lines.push("G65 P9832 (PROBE ON)".into());
                    lines.push(format!(
                        "G65 P9811 Z{} H{} S{} (PROBE Z SURFACE -> {loc_wo})",
                        fmt_num(ez),
                        fmt_num(tol),
                        wo_num
                    ));
                    lines.push("G65 P9833 (PROBE OFF)".into());
                    modal.reset();
                }
                "probe_datum_c" => {
                    let az = mv.meta["at_z_mm"].as_f64().or(mv.z).unwrap_or(-20.0);
                    let ec = mv.meta["expected_c_deg"].as_f64().or(mv.c).unwrap_or(0.0);
                    let tol = mv.meta["tol_deg"].as_f64().unwrap_or(1.0);
                    let feat = mv.meta["feature"].as_str().unwrap_or("flat");
                    let loc_wo = mv.meta["work_offset"].as_str().unwrap_or(&wo);
                    let wo_num = mv.meta["wo_num"].as_u64().unwrap_or(54);
                    lines.push("G65 P9832 (PROBE ON)".into());
                    lines.push(format!(
                        "G65 P9822 Z{} C{} H{} S{} (PROBE C-AXIS {} -> {loc_wo})",
                        fmt_num(az),
                        fmt_num(ec),
                        fmt_num(tol),
                        wo_num,
                        ref_comment(feat)
                    ));
                    lines.push("G65 P9833 (PROBE OFF)".into());
                    modal.reset();
                }
                "check_tool" => {
                    if !in_mill_mode {
                        modal.restore_turn_per_rev(&mut lines, "G99");
                    }
                    let tn = mv.meta["tool_name"].as_str().or(mv.tool_name.as_deref()).unwrap_or("TOOL");
                    let mode = mv.meta["mode"].as_str().unwrap_or("breakage");
                    let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.1);
                    let st = pocket_map.get(tn).copied().unwrap_or(active_pocket);
                    lines.push(format!(
                        "G65 P9858 T{st} H{} ({})",
                        fmt_num(tol),
                        ref_comment(&format!("TOOL SETTER CHECK: {tn} MODE={mode} TOL={tol:.3}MM"))
                    ));
                    modal.reset();
                }
                "rapid" => {
                    needs_retract_after_transfer = false;
                    if in_mill_mode {
                        let px = mv.meta["local_x"].as_f64().or(mv.x);
                        let py = mv.meta["local_y"].as_f64().or(mv.y);
                        let pz = mv.meta["local_z"].as_f64().or(mv.z);
                        if !h_active {
                            if let Some(z) = pz {
                                let fx = px.map(fmt_num);
                                let fy = py.map(fmt_num);
                                let fz = fmt_num(z);
                                let mut w = vec!["G00".to_string()];
                                if let Some(ref s) = fx { w.push(format!("X{s}")); }
                                if let Some(ref s) = fy { w.push(format!("Y{s}")); }
                                if w.len() > 1 {
                                    lines.push(w.join(" "));
                                    lines.push(format!("G43 H{active_pocket:02} Z{fz}"));
                                } else {
                                    lines.push(format!("G00 G43 H{active_pocket:02} Z{fz}"));
                                }
                                modal.g_mode = Some(0);
                                if let Some(s) = fx { modal.x = Some(s); }
                                if let Some(s) = fy { modal.y = Some(s); }
                                modal.z = Some(fz);
                                h_active = true;
                                continue;
                            }
                        }
                        let fx = px.map(fmt_num);
                        let fy = py.map(fmt_num);
                        let fz = pz.map(fmt_num);
                        let mut axis_words = Vec::new();
                        if let Some(ref s) = fx {
                            if modal.x.as_deref() != Some(s.as_str()) { axis_words.push(format!("X{s}")); }
                        }
                        if let Some(ref s) = fy {
                            if modal.y.as_deref() != Some(s.as_str()) { axis_words.push(format!("Y{s}")); }
                        }
                        if let Some(ref s) = fz {
                            if modal.z.as_deref() != Some(s.as_str()) { axis_words.push(format!("Z{s}")); }
                        }
                        if !axis_words.is_empty() {
                            if opts.prove_mode && need_prove_z_check {
                                if let Some(z_val) = pz {
                                    let prev_z = modal.z.as_deref().and_then(|s| s.parse::<f64>().ok());
                                    if prev_z.is_some_and(|pz_prev| z_val < pz_prev - 1e-4) {
                                        lines.push(fmt_prove_z_check_comment(false, z_val));
                                        need_prove_z_check = false;
                                    }
                                }
                            }
                            let mut w = Vec::new();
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
                    } else {
                        let fx = mv.dia.map(fmt_num);
                        let fz = mv.z.map(fmt_num);
                        let mut axis_words = Vec::new();
                        if let Some(ref s) = fx {
                            if modal.x.as_deref() != Some(s.as_str()) { axis_words.push(format!("X{s}")); }
                        }
                        if let Some(ref s) = fz {
                            if modal.z.as_deref() != Some(s.as_str()) { axis_words.push(format!("Z{s}")); }
                        }
                        if !axis_words.is_empty() {
                            if opts.prove_mode && need_prove_z_check && has_active_tool {
                                if let Some(z_val) = mv.z {
                                    lines.push(fmt_prove_z_check_comment(false, z_val));
                                    need_prove_z_check = false;
                                }
                            }
                            let mut w = Vec::new();
                            if modal.g_mode != Some(0) {
                                w.push("G00".to_string());
                                modal.g_mode = Some(0);
                            }
                            w.extend(axis_words);
                            if let Some(s) = fx { modal.x = Some(s); }
                            if let Some(s) = fz { modal.z = Some(s); }
                            lines.push(w.join(" "));
                        }
                    }
                }
                "linear" => {
                    just_restarted_for_transfer = false;
                    if in_mill_mode {
                        let crc = mv.meta.get("crc").and_then(|v| v.as_str()).filter(|s| matches!(*s, "G41" | "G42" | "G40"));
                        let pz_val = mv.meta["local_z"].as_f64().or(mv.z);
                        let fx = mv.meta["local_x"].as_f64().or(mv.x).map(fmt_num);
                        let fy = mv.meta["local_y"].as_f64().or(mv.y).map(fmt_num);
                        let fz = pz_val.map(fmt_num);
                        let mut axis_words = Vec::new();
                        if let Some(ref s) = fx {
                            if modal.x.as_deref() != Some(s.as_str()) { axis_words.push(format!("X{s}")); }
                        }
                        if let Some(ref s) = fy {
                            if modal.y.as_deref() != Some(s.as_str()) { axis_words.push(format!("Y{s}")); }
                        }
                        if let Some(ref s) = fz {
                            if modal.z.as_deref() != Some(s.as_str()) { axis_words.push(format!("Z{s}")); }
                        }
                        if crc.is_some() || !axis_words.is_empty() {
                            if opts.prove_mode && need_prove_z_check {
                                if let Some(z_val) = pz_val {
                                    let prev_z = modal.z.as_deref().and_then(|s| s.parse::<f64>().ok());
                                    if prev_z.is_none_or(|pz_prev| z_val < pz_prev - 1e-4) {
                                        lines.push(fmt_prove_z_check_comment(false, z_val));
                                        need_prove_z_check = false;
                                    }
                                }
                            }
                            let mut w = Vec::new();
                            if let Some(code) = crc {
                                w.push(code.to_string());
                                if matches!(code, "G41" | "G42") {
                                    w.push(format!("D{active_pocket:02}"));
                                }
                                w.push("G01".to_string());
                                modal.g_mode = Some(1);
                            } else if modal.g_mode != Some(1) {
                                w.push("G01".to_string());
                                modal.g_mode = Some(1);
                            }
                            w.extend(axis_words);
                            if let Some(f) = mv.feed {
                                let fs = fmt_num(f);
                                if modal.f.as_deref() != Some(fs.as_str()) {
                                    w.push(format!("F{fs}"));
                                    modal.f = Some(fs);
                                }
                            }
                            if let Some(s) = fx { modal.x = Some(s); }
                            if let Some(s) = fy { modal.y = Some(s); }
                            if let Some(s) = fz { modal.z = Some(s); }
                            lines.push(w.join(" "));
                        }
                    } else {
                        modal.ensure_turn_feed_mode(&mut lines, mv.feed_mode.as_deref(), "G98", "G99");
                        let tnrc = mv.meta.get("tnrc").and_then(|v| v.as_str()).filter(|s| matches!(*s, "G41" | "G42" | "G40"));
                        let fx = mv.dia.map(fmt_num);
                        let fz = mv.z.map(fmt_num);
                        let mut axis_words = Vec::new();
                        if let Some(ref s) = fx {
                            if modal.x.as_deref() != Some(s.as_str()) { axis_words.push(format!("X{s}")); }
                        }
                        if let Some(ref s) = fz {
                            if modal.z.as_deref() != Some(s.as_str()) { axis_words.push(format!("Z{s}")); }
                        }
                        if tnrc.is_some() || !axis_words.is_empty() {
                            let mut w = Vec::new();
                            if let Some(code) = tnrc {
                                w.push(code.to_string());
                                w.push("G01".to_string());
                                modal.g_mode = Some(1);
                            } else if modal.g_mode != Some(1) {
                                w.push("G01".to_string());
                                modal.g_mode = Some(1);
                            }
                            w.extend(axis_words);
                            if let Some(f) = mv.feed {
                                let fs = fmt_num(f);
                                if modal.f.as_deref() != Some(fs.as_str()) {
                                    w.push(format!("F{fs}"));
                                    modal.f = Some(fs);
                                }
                            }
                            if let Some(s) = fx { modal.x = Some(s); }
                            if let Some(s) = fz { modal.z = Some(s); }
                            lines.push(w.join(" "));
                        }
                    }
                }
                "arc_cw" | "arc_ccw" => {
                    if !in_mill_mode {
                        modal.ensure_turn_feed_mode(&mut lines, mv.feed_mode.as_deref(), "G98", "G99");
                    }
                    let code_num = if mv.kind == "arc_cw" { 2u8 } else { 3u8 };
                    let g = if code_num == 2 { "G02" } else { "G03" };
                    let mut w = vec![g.to_string()];
                    if in_mill_mode {
                        let fx = mv.meta["local_x"].as_f64().or(mv.x).map(fmt_num);
                        let fy = mv.meta["local_y"].as_f64().or(mv.y).map(fmt_num);
                        let fz = mv.meta["local_z"].as_f64().or(mv.z).map(fmt_num);
                        let ii = mv.meta["local_i"].as_f64().or(mv.i);
                        let jj = mv.meta["local_j"].as_f64().or(mv.j);
                        let xc = fx.as_ref().is_some_and(|s| modal.x.as_deref() != Some(s.as_str()));
                        let yc = fy.as_ref().is_some_and(|s| modal.y.as_deref() != Some(s.as_str()));
                        let zc = fz.as_ref().is_some_and(|s| modal.z.as_deref() != Some(s.as_str()));
                        let force_xy = !xc && !yc && !zc;
                        if let Some(s) = fx {
                            if xc || force_xy { w.push(format!("X{s}")); }
                            modal.x = Some(s);
                        }
                        if let Some(s) = fy {
                            if yc || force_xy { w.push(format!("Y{s}")); }
                            modal.y = Some(s);
                        }
                        if let Some(s) = fz {
                            if zc { w.push(format!("Z{s}")); }
                            modal.z = Some(s);
                        }
                        if let Some(i) = ii { w.push(format!("I{}", fmt_num(i))); }
                        if let Some(j) = jj { w.push(format!("J{}", fmt_num(j))); }
                    } else {
                        let fx = mv.dia.map(fmt_num);
                        let fz = mv.z.map(fmt_num);
                        let xc = fx.as_ref().is_some_and(|s| modal.x.as_deref() != Some(s.as_str()));
                        let zc = fz.as_ref().is_some_and(|s| modal.z.as_deref() != Some(s.as_str()));
                        let force_xz = !xc && !zc;
                        if let Some(s) = fx {
                            if xc || force_xz { w.push(format!("X{s}")); }
                            modal.x = Some(s);
                        }
                        if let Some(s) = fz {
                            if zc || force_xz { w.push(format!("Z{s}")); }
                            modal.z = Some(s);
                        }
                        if let Some(r) = mv.r { w.push(format!("R{}", fmt_num(r))); }
                    }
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
                "cycle_drill" | "cycle_peck" | "cycle_tap" => {
                    just_restarted_for_transfer = false;
                    if in_mill_mode {
                        let px = mv.meta["local_x"].as_f64().or(mv.x).unwrap_or(0.0);
                        let py = mv.meta["local_y"].as_f64().or(mv.y).unwrap_or(0.0);
                        let pz = mv.meta["local_z"].as_f64().or(mv.z).unwrap_or(-10.0);
                        let r_pl = mv.meta["r_plane_mm"].as_f64().unwrap_or(2.0);
                        if !h_active {
                            lines.push(format!("G00 X{} Y{}", fmt_num(px), fmt_num(py)));
                            lines.push(format!("G43 H{active_pocket:02} Z{}", fmt_num(r_pl + 10.0)));
                            h_active = true;
                        }
                        if opts.prove_mode && need_prove_z_check {
                            lines.push(fmt_prove_z_check_comment(false, r_pl));
                            need_prove_z_check = false;
                        }
                        let feed = mv.feed.unwrap_or(300.0);
                        match mv.kind.as_str() {
                            "cycle_drill" => lines.push(format!(
                                "G99 G81 X{} Y{} Z{} R{} F{}",
                                fmt_num(px), fmt_num(py), fmt_num(pz), fmt_num(r_pl), fmt_num(feed)
                            )),
                            "cycle_peck" => {
                                let q = mv.meta["peck_mm"].as_f64().unwrap_or(3.0);
                                lines.push(format!(
                                    "G99 G83 X{} Y{} Z{} R{} Q{} F{}",
                                    fmt_num(px), fmt_num(py), fmt_num(pz), fmt_num(r_pl), fmt_num(q), fmt_num(feed)
                                ));
                            }
                            "cycle_tap" => {
                                let rpm = mv.spindle_rpm.unwrap_or(600.0).round() as i64;
                                let pitch = mv.meta["pitch_mm"]
                                    .as_f64()
                                    .unwrap_or_else(|| feed / (rpm.max(1) as f64));
                                match machine.options.rigid_tap_style {
                                    crate::machines::RigidTapStyle::FanucM29 => {
                                        lines.push(format!("M29 S{rpm}"));
                                        lines.push(format!(
                                            "G99 G84 X{} Y{} Z{} R{} F{}",
                                            fmt_num(px), fmt_num(py), fmt_num(pz), fmt_num(r_pl), fmt_num(feed)
                                        ));
                                    }
                                    crate::machines::RigidTapStyle::HaasDirectG84 => {
                                        lines.push(format!(
                                            "G99 G84 X{} Y{} Z{} R{} F{}",
                                            fmt_num(px), fmt_num(py), fmt_num(pz), fmt_num(r_pl), fmt_num(feed)
                                        ));
                                    }
                                    crate::machines::RigidTapStyle::MitsubishiCommaR1 => {
                                        lines.push(format!(
                                            "G99 G84 X{} Y{} Z{} R{} F{} ,R1 S{rpm} ,S{rpm}",
                                            fmt_num(px), fmt_num(py), fmt_num(pz), fmt_num(r_pl), fmt_num(pitch)
                                        ));
                                    }
                                    crate::machines::RigidTapStyle::SiemensCycle84 => {
                                        lines.push(format!(
                                            "G00 X{} Y{}",
                                            fmt_num(px), fmt_num(py)
                                        ));
                                        lines.push(format!(
                                            "MCALL CYCLE84({}, {}, 2., {}, , 0., 3, , {}, 0., {rpm}., {rpm}.)",
                                            fmt_num(r_pl), fmt_num(0.0), fmt_num(pz), fmt_num(pitch)
                                        ));
                                        lines.push("MCALL".into());
                                    }
                                    crate::machines::RigidTapStyle::BrotherG77 => {
                                        lines.push(format!(
                                            "G99 G77 X{} Y{} Z{} R{} I{} S{rpm}",
                                            fmt_num(px), fmt_num(py), fmt_num(pz), fmt_num(r_pl), fmt_num(pitch)
                                        ));
                                    }
                                    crate::machines::RigidTapStyle::OkumaG284 => {
                                        lines.push(format!("G71 Z{}", fmt_num(r_pl)));
                                        lines.push(format!(
                                            "G284 X{} Y{} Z{} R{} F{} M53",
                                            fmt_num(px), fmt_num(py), fmt_num(pz), fmt_num(r_pl), fmt_num(feed)
                                        ));
                                    }
                                }
                            }
                            _ => {}
                        }
                        canned_active = true;
                        modal.reset();
                    } else {
                        let z_target = mv.z.unwrap_or(-15.0);
                        let peck = mv.meta["peck_mm"].as_f64().unwrap_or(0.0);
                        let retract = mv.meta["retract_z_mm"].as_f64().unwrap_or(2.0);
                        let fword = mv.feed.map(|f| format!(" F{}", fmt_num(f))).unwrap_or_default();
                        if opts.prove_mode && need_prove_z_check {
                            lines.push(fmt_prove_z_check_comment(false, z_target));
                            need_prove_z_check = false;
                        }
                        if mv.kind == "cycle_tap" {
                            modal.restore_turn_per_rev(&mut lines, "G99");
                            let rpm_opt = mv.spindle_rpm.filter(|&r| r > 0.0).map(|r| r.round() as i64);
                            let pitch_opt = mv.meta["pitch_mm"].as_f64();
                            match machine.options.rigid_tap_style {
                                crate::machines::RigidTapStyle::FanucM29 => {
                                    if let Some(rpm) = rpm_opt {
                                        lines.push(format!("M29 S{rpm}"));
                                    }
                                    lines.push(format!("G84 Z{}{}", fmt_num(z_target), fword));
                                }
                                crate::machines::RigidTapStyle::HaasDirectG84 => {
                                    lines.push(format!("G84 Z{}{}", fmt_num(z_target), fword));
                                }
                                crate::machines::RigidTapStyle::MitsubishiCommaR1 => {
                                    let p_str = pitch_opt
                                        .map(|p| format!(" F{}", fmt_num(p)))
                                        .unwrap_or_else(|| fword.clone());
                                    let s_str = rpm_opt
                                        .map(|r| format!(" S{r} ,S{r}"))
                                        .unwrap_or_default();
                                    lines.push(format!("G84 Z{}{p_str} ,R1{s_str}", fmt_num(z_target)));
                                }
                                crate::machines::RigidTapStyle::OkumaG284 => {
                                    lines.push(format!("G284 Z{}{fword} M53", fmt_num(z_target)));
                                }
                                crate::machines::RigidTapStyle::SiemensCycle84 => {
                                    let p = pitch_opt.unwrap_or(1.0);
                                    let r = rpm_opt.unwrap_or(600);
                                    lines.push(format!(
                                        "MCALL CYCLE84({}, {}, 2., {}, , 0., 3, , {}, 0., {r}., {r}.)",
                                        fmt_num(retract), fmt_num(0.0), fmt_num(z_target), fmt_num(p)
                                    ));
                                    lines.push("MCALL".into());
                                }
                                crate::machines::RigidTapStyle::BrotherG77 => {
                                    let p = pitch_opt.unwrap_or(1.0);
                                    let s_str = rpm_opt.map(|r| format!(" S{r}")).unwrap_or_default();
                                    lines.push(format!(
                                        "G77 Z{} I{}{s_str}",
                                        fmt_num(z_target), fmt_num(p)
                                    ));
                                }
                            }
                            lines.push("G80".into());
                        } else if peck > 0.0 {
                            modal.ensure_turn_feed_mode(&mut lines, mv.feed_mode.as_deref(), "G98", "G99");
                            lines.push("G74 R1.".into());
                            lines.push(format!(
                                "G74 Z{} Q{}{}",
                                fmt_num(z_target),
                                (peck * 1000.0).round() as i64,
                                fword
                            ));
                        } else {
                            modal.ensure_turn_feed_mode(&mut lines, mv.feed_mode.as_deref(), "G98", "G99");
                            lines.push(format!("G01 Z{}{}", fmt_num(z_target), fword));
                            lines.push(format!("G00 Z{}", fmt_num(retract)));
                        }
                        modal.reset();
                    }
                }
                "cycle_thread" => {
                    just_restarted_for_transfer = false;
                    modal.restore_turn_per_rev(&mut lines, "G99");
                    let major = mv.meta["major_dia_mm"].as_f64().unwrap_or(24.0);
                    let minor = mv.meta["minor_dia_mm"].as_f64().unwrap_or(major - 1.84);
                    let side = mv.meta["side"].as_str().unwrap_or("od");
                    let pitch = mv.meta["pitch_mm"].as_f64().unwrap_or(1.5);
                    let z_start = mv.meta["z_start_mm"].as_f64().unwrap_or(2.0);
                    let z_end = mv.meta["z_end_mm"].as_f64().unwrap_or(-20.0);
                    if opts.prove_mode && need_prove_z_check {
                        lines.push(fmt_prove_z_check_comment(false, z_start));
                        need_prove_z_check = false;
                    }
                    let pass_z_starts: Vec<f64> = mv.meta["pass_z_starts_mm"]
                        .as_array()
                        .map(|a| a.iter().filter_map(|v| v.as_f64()).collect())
                        .unwrap_or_default();
                    let mut cur_tz = z_start;
                    if let Some(arr) = mv.meta["pass_depths_mm"].as_array() {
                        for (idx, d) in arr.iter().enumerate() {
                            if let Some(dv) = d.as_f64() {
                                if let Some(&zp) = pass_z_starts.get(idx) {
                                    if (zp - cur_tz).abs() > 1e-4 {
                                        lines.push(format!("G00 Z{}", fmt_num(zp)));
                                        cur_tz = zp;
                                    }
                                }
                                let pass_dia = if side == "id" {
                                    minor + 2.0 * dv
                                } else {
                                    major - 2.0 * dv
                                };
                                lines.push(format!(
                                    "G92 X{} Z{} F{}",
                                    fmt_num(pass_dia),
                                    fmt_num(z_end),
                                    fmt_num(pitch)
                                ));
                            }
                        }
                    }
                    modal.reset();
                }
                _ => {}
            }
        }

        if canned_active {
            lines.push("G80".into());
        }
        if twp_active {
            lines.push("G69 (CANCEL TILTED WORK PLANE)".into());
        }
        if h_active {
            lines.push("G49".into());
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

        if !in_mill_mode {
            modal.restore_turn_per_rev(&mut lines, "G99");
        }
        lines.push("M09".into());
        lines.push("M05".into());
        lines.push("M205".into());
        lines.push("M305".into());
        if in_mill_mode {
            lines.push("M212 (UNCLAMP C-AXIS BRAKE)".into());
            lines.push("M202 (MAZAK TURNING MODE)".into());
        }
        lines.push("G91 G28 X0. Z0.".into());
        lines.push("G90".into());
        lines.push("M30".into());
        lines.push("%".into());

        sanitize_lines_in_place(&mut lines, ControllerDialect::MazakEia);
        out_files.insert(format!("setup_{}", setup.index), format!("{}\n", lines.join("\n")));
    }

    (
        out_files,
        SourceMap {
            program_name: plan.program_name.clone(),
            controller: controller.to_string(),
            entries,
        },
    )
}

fn okuma_prog_filename(name: &str, setup_idx: usize) -> String {
    let mut out = String::new();
    for ch in name.to_ascii_uppercase().chars() {
        if ch.is_ascii_alphanumeric() {
            out.push(ch);
        }
        if out.len() >= 12 {
            break;
        }
    }
    if out.is_empty() {
        out.push_str("CLEARNC");
    }
    format!("${out}S{setup_idx}.MIN%")
}

fn okuma_wcs_h(wo: &str) -> u32 {
    let up = wo.trim().to_ascii_uppercase();
    if let Some(rest) = up.strip_prefix("G15") {
        if let Some(h_part) = rest.split_whitespace().find(|t| t.starts_with('H')) {
            if let Ok(n) = h_part[1..].parse::<u32>() {
                if n > 0 {
                    return n;
                }
            }
        }
    }
    match up.as_str() {
        "G54" => 1,
        "G55" => 2,
        "G56" => 3,
        "G57" => 4,
        "G58" => 5,
        "G59" => 6,
        _ => 1,
    }
}

/// Okuma OSP-P300SA / P500 (MULTUS U3000) Multi-Tasking Mill-Turn Post-Processor.
///
/// Authentic Okuma OSP mill-turn idioms:
/// - Program envelope: `$<NAME>.MIN%`, `Oxxxx`, `M02` + `%` footer
/// - Twin-spindle selection: `G140` (Main / Left spindle) and `G141` (Sub / Right spindle)
///   with mandatory `G40` + safe retract `G30 P1` before switching
/// - Turning tools: 6-digit `T<TNRC><Station><Offset>` (e.g. `T010101`), `G18 G95`,
///   `G50 S..` + `G96`/`G97`, Okuma `G71` compound longitudinal threading (`B60. D.. U.. H.. F.. M32 M73`),
///   Okuma 1-line `G74 X0. Z.. D.. L.. F..` longitudinal peck drilling
/// - B/C-axis milling: `M110`/`M109` C-axis engage/cancel, `M146`/`M147` C-axis brake unclamp/clamp,
///   `T.. M06`, `G15 H<n>` WCS, `G56 H<n>` / `G53` tool length offset, `G00 B.. C..` + `CALL OO88`
///   3D coordinate conversion, `M13`/`M12` live milling spindle, `G71 Z..` + `G81`/`G83`/`G284` + `M53` + `G80`
fn post_millturn_okuma_osp(
    plan: &MotionPlan,
    machine: &crate::machines::MachineProfile,
    controller: &str,
    pocket_map: &HashMap<String, usize>,
    program_number: u32,
    opts: &MillTurnPostOptions,
) -> (BTreeMap<String, String>, SourceMap) {
    let emit_safe_restart = opts.safe_restart || opts.prove_mode;
    let machine_max_rpm = machine.kinematics.max_spindle_rpm.max(1) as i64;
    let mut out_files = BTreeMap::new();
    let mut entries = Vec::new();

    for setup in &plan.setups {
        let mut lines: Vec<String> = Vec::new();
        let prog_no = program_number + (setup.index as u32) - 1;
        let wo_h = okuma_wcs_h(&setup.work_offset);

        lines.push(okuma_prog_filename(&plan.program_name, setup.index));
        lines.push(format!(
            "O{prog_no:04} ({} - {})",
            comment(&plan.program_name),
            comment(&setup.title)
        ));
        lines.push(format!(
            "(CLEARNC MILL-TURN | CONTROLLER: {} | MATERIAL: {})",
            comment(&machine.header_label()),
            comment(&plan.material)
        ));
        if opts.prove_mode {
            lines.push(fmt_prove_banner_line(false));
        }
        for hook in &machine.hooks.program_header_lines {
            lines.push(hook.clone());
        }
        lines.push("G140 (MAIN SPINDLE MODE)".into());
        lines.push("G18 G40 G80 G90 G95".into());
        lines.push(format!("G15 H{wo_h} (OKUMA WORK COORDINATE SYSTEM {wo_h})"));
        lines.push("G130 (ENSURE SUPER-NURBS OFF)".into());
        lines.push("G53 (CANCEL TOOL LENGTH OFFSET)".into());
        emit_millturn_referencing_summary(&mut lines, setup, pocket_map, machine.dialect);

        let mut in_mill_mode = false;
        let mut twp_active = false;
        let mut c_axis_engaged = false;
        let mut c_axis_clamped = false;
        let mut canned_active = false;
        let mut active_pocket = 1usize;
        let mut h_active = false;
        let mut g71_ret_plane: Option<f64> = None;
        let mut active_spindle = "main";
        let mut active_spindle_g = 140i32;
        let mut active_sub_h = 2u32;
        let mut modal = MtModalState::default();
        let mut next_restart_n = 100u32;
        let mut has_active_tool = false;
        let mut cur_max_rpm = compute_setup_max_rpm(setup, machine);
        let mut pending_mode_restart: Option<&'static str> = None;
        let mut pending_handoff_restart = false;
        let mut just_restarted_for_transfer = false;
        let mut need_prove_z_check = false;

        let mut cur_step: Option<(usize, String, usize, usize, Vec<String>)> = None;

        for (mv_idx, mv) in setup.moves.iter().enumerate() {
            if mv.op_kind != "setup_end" {
                let same = cur_step
                    .as_ref()
                    .is_some_and(|(idx, ttl, _, _, _)| *idx == mv.step_index && ttl == &mv.step_title);
                if !same {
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
                    lines.push(format!("(STEP {}: {})", mv.step_index, comment(&mv.step_title)));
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

            if canned_active && !matches!(mv.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap") {
                lines.push("G80".into());
                canned_active = false;
                modal.reset();
            }

            if let Some(auto_note) = mv.meta["auto_params_summary"].as_str() {
                let body = auto_note.strip_prefix("AUTO: ").unwrap_or(auto_note).replace('%', "PCT");
                lines.push(format!("(AUTO: {})", comment(&body)));
            }

            if let Some(mx) = mv.max_rpm {
                cur_max_rpm = (mx.round() as i64).clamp(1, machine_max_rpm);
            }
            if !matches!(
                mv.kind.as_str(),
                "tool_change" | "part_transfer" | "coolant" | "rapid" | "spindle"
            ) {
                just_restarted_for_transfer = false;
            }
            if emit_safe_restart
                && (pending_mode_restart.is_some() || pending_handoff_restart)
                && !matches!(
                    mv.kind.as_str(),
                    "tool_change"
                        | "part_transfer"
                        | "coolant"
                        | "rapid"
                        | "work_plane_off"
                        | "pause"
                        | "operator_stop"
                        | "optional_stop"
                        | "setup_end"
                        | "mode_mill"
                        | "mode_turn"
                )
            {
                let h_wcs = if active_spindle == "sub" { active_sub_h } else { wo_h };
                let cur_wo = format!("G15 H{h_wcs}");
                let tag = take_pending_restart_tag(&mut pending_mode_restart, &mut pending_handoff_restart);
                emit_millturn_safe_restart_header(
                    &mut lines,
                    &mut next_restart_n,
                    mv.step_index,
                    &mv.step_title,
                    tag,
                    None,
                    in_mill_mode,
                    active_spindle,
                    &cur_wo,
                    cur_max_rpm,
                    machine,
                );
                h_active = false;
                c_axis_clamped = false;
                c_axis_engaged = in_mill_mode;
                g71_ret_plane = None;
                modal.reset();
                if opts.prove_mode {
                    need_prove_z_check = true;
                }
            }

            match mv.kind.as_str() {
                "mode_turn" => {
                    let was_mill = in_mill_mode;
                    if twp_active {
                        lines.push("CALL OO88 (CANCEL 3D COORDINATE CONVERSION)".into());
                        twp_active = false;
                    }
                    if h_active {
                        lines.push("G53 (CANCEL TOOL LENGTH OFFSET)".into());
                        h_active = false;
                    }
                    if in_mill_mode {
                        lines.push("M12 (STOP LIVE MILLING SPINDLE)".into());
                        if c_axis_clamped {
                            lines.push("M146 (UNCLAMP C-AXIS BRAKE)".into());
                            c_axis_clamped = false;
                        }
                        if c_axis_engaged {
                            lines.push("M109 (CANCEL C-AXIS MILLING MODE)".into());
                            c_axis_engaged = false;
                        }
                    }
                    active_spindle = mv.meta["spindle"].as_str().unwrap_or(active_spindle);
                    let desired_g = if active_spindle == "sub" { 141 } else { 140 };
                    if active_spindle_g != desired_g {
                        lines.push("G40".into());
                        lines.push("G30 P1 (SAFE RETRACT BEFORE SPINDLE SWITCH)".into());
                        lines.push(if desired_g == 141 {
                            "G141 (SUB-SPINDLE MODE)".into()
                        } else {
                            "G140 (MAIN SPINDLE MODE)".into()
                        });
                        active_spindle_g = desired_g;
                    }
                    lines.push("G18 G95 (OKUMA TURNING MODE)".into());
                    in_mill_mode = false;
                    g71_ret_plane = None;
                    modal.turn_feed_mode = MtTurnFeedMode::PerRev;
                    modal.reset();
                    if emit_safe_restart && (was_mill || pending_handoff_restart) {
                        let tag = if pending_handoff_restart {
                            pending_handoff_restart = false;
                            if was_mill {
                                "SUB-SPINDLE HANDOFF | MILL -> TURN"
                            } else {
                                "SUB-SPINDLE HANDOFF"
                            }
                        } else {
                            "MILL -> TURN"
                        };
                        if next_step_has_tool_change_or_transfer(&setup.moves, mv_idx) {
                            pending_mode_restart = Some(tag);
                        } else {
                            let h_wcs = if active_spindle == "sub" { active_sub_h } else { wo_h };
                            let cur_wo = format!("G15 H{h_wcs}");
                            emit_millturn_safe_restart_header(
                                &mut lines,
                                &mut next_restart_n,
                                mv.step_index,
                                &mv.step_title,
                                Some(tag),
                                None,
                                false,
                                active_spindle,
                                &cur_wo,
                                cur_max_rpm,
                                machine,
                            );
                            if opts.prove_mode {
                                need_prove_z_check = true;
                            }
                        }
                    }
                }
                "mode_mill" => {
                    if !in_mill_mode {
                        modal.restore_turn_per_rev(&mut lines, "G95");
                    }
                    let was_mill = in_mill_mode;
                    active_spindle = mv.meta["spindle"].as_str().unwrap_or(active_spindle);
                    lines.push("M05 (STOP TURNING SPINDLE)".into());
                    lines.push("M110 (ENGAGE C-AXIS MILLING MODE)".into());
                    c_axis_engaged = true;
                    lines.push("G17 G94 (OKUMA MILLING MODE)".into());
                    in_mill_mode = true;
                    h_active = false;
                    g71_ret_plane = None;
                    modal.reset();
                    if emit_safe_restart && (!was_mill || has_active_tool || pending_handoff_restart) {
                        let tag = if pending_handoff_restart {
                            pending_handoff_restart = false;
                            "SUB-SPINDLE HANDOFF | TURN -> MILL"
                        } else {
                            "TURN -> MILL"
                        };
                        if next_step_has_tool_change_or_transfer(&setup.moves, mv_idx) {
                            pending_mode_restart = Some(tag);
                        } else {
                            let h_wcs = if active_spindle == "sub" { active_sub_h } else { wo_h };
                            let cur_wo = format!("G15 H{h_wcs}");
                            emit_millturn_safe_restart_header(
                                &mut lines,
                                &mut next_restart_n,
                                mv.step_index,
                                &mv.step_title,
                                Some(tag),
                                None,
                                true,
                                active_spindle,
                                &cur_wo,
                                cur_max_rpm,
                                machine,
                            );
                            c_axis_clamped = false;
                            if opts.prove_mode {
                                need_prove_z_check = true;
                            }
                        }
                    }
                }
                "tool_change" => {
                    if !in_mill_mode {
                        modal.restore_turn_per_rev(&mut lines, "G95");
                    }
                    if twp_active {
                        lines.push("CALL OO88 (CANCEL 3D COORDINATE CONVERSION)".into());
                        twp_active = false;
                    }
                    if h_active {
                        lines.push("G53 (CANCEL TOOL LENGTH OFFSET)".into());
                        h_active = false;
                    }
                    for hook in &machine.hooks.tool_change_prefix_lines {
                        lines.push(hook.clone());
                    }
                    let tn = mv.tool_name.as_deref().unwrap_or("TOOL");
                    let pk = pocket_map.get(tn).copied().unwrap_or(1);
                    active_pocket = pk;
                    if emit_safe_restart {
                        let h_wcs = if active_spindle == "sub" { active_sub_h } else { wo_h };
                        let cur_wo = format!("G15 H{h_wcs}");
                        let tool_lbl = if in_mill_mode {
                            format!("T{pk:02} {}", comment(tn))
                        } else if let Some(so) = mv.meta["active_offset"].as_u64() {
                            format!("T{:02}{pk:02}{:02} {}", so as usize, so as usize, comment(tn))
                        } else {
                            format!("T{pk:02}{pk:02}{pk:02} {}", comment(tn))
                        };
                        let tag = take_pending_restart_tag(&mut pending_mode_restart, &mut pending_handoff_restart);
                        emit_millturn_safe_restart_header(
                            &mut lines,
                            &mut next_restart_n,
                            mv.step_index,
                            &mv.step_title,
                            tag,
                            Some(&tool_lbl),
                            in_mill_mode,
                            active_spindle,
                            &cur_wo,
                            cur_max_rpm,
                            machine,
                        );
                        c_axis_clamped = false;
                        c_axis_engaged = in_mill_mode;
                        just_restarted_for_transfer = true;
                    }
                    has_active_tool = true;
                    if opts.prove_mode {
                        need_prove_z_check = true;
                    }
                    if in_mill_mode {
                        if !emit_safe_restart {
                            lines.push("G30 P1 (SAFE TOOL CHANGE HOME)".into());
                        }
                        lines.push(format!("T{pk:02} M06 ({})", comment(tn)));
                        let h_wcs = if active_spindle == "sub" { active_sub_h } else { wo_h };
                        lines.push(format!("G15 H{h_wcs}"));
                    } else if let Some(so) = mv.meta["active_offset"].as_u64() {
                        let so_u = so as usize;
                        lines.push(format!("T{so_u:02}{pk:02}{so_u:02} ({} SUB-SPINDLE OFFSET)", comment(tn)));
                        if let Some(b_deg) = mv.meta["b_axis_flip_deg"].as_f64() {
                            lines.push(format!("G00 B{} (B-AXIS SUB-SPINDLE FLIP)", fmt_num(b_deg)));
                        }
                    } else {
                        lines.push(format!("T{pk:02}{pk:02}{pk:02} ({})", comment(tn)));
                    }
                    g71_ret_plane = None;
                    modal.reset();
                }
                "spindle" => {
                    if mv.spindle_dir.as_deref() == Some("stop") {
                        if in_mill_mode {
                            lines.push("M12".into());
                        } else {
                            lines.push("M05".into());
                        }
                    } else if in_mill_mode {
                        let rpm = mv.spindle_rpm.unwrap_or(6000.0).round() as i64;
                        lines.push(format!("M13 S{rpm} (LIVE TOOL SPINDLE)"));
                    } else {
                        let m_run = if mv.spindle_dir.as_deref() == Some("ccw") { "M04" } else { "M03" };
                        if let Some(vc) = mv.surface_speed_m_min {
                            if let Some(mx) = mv.max_rpm {
                                lines.push(format!("G50 S{}", mx.round() as i64));
                            }
                            lines.push(format!("G96 S{} {m_run}", vc.round() as i64));
                        } else if let Some(rpm) = mv.spindle_rpm {
                            lines.push(format!("G97 S{} {m_run}", rpm.round() as i64));
                        }
                    }
                }
                "coolant" => {
                    let c = mv.coolant.as_deref().unwrap_or("flood");
                    lines.push(match c {
                        "off" => "M09".into(),
                        "through_spindle" | "tsc" => {
                            if let Some(ref m) = machine.options.tsc_on_mcode {
                                format!("{m} (THROUGH-SPINDLE COOLANT)")
                            } else {
                                "M08".into()
                            }
                        }
                        _ => "M08".into(),
                    });
                }
                "work_plane_on" => {
                    let wname = mv.meta["name"].as_str().unwrap_or("PLANE");
                    let ox = mv.meta["origin"][0].as_f64().unwrap_or(0.0);
                    let oy = mv.meta["origin"][1].as_f64().unwrap_or(0.0);
                    let oz = mv.meta["origin"][2].as_f64().unwrap_or(0.0);
                    let b = mv.meta["tilt_b_deg"].as_f64().unwrap_or(0.0);
                    let c = mv.meta["rotate_c_deg"].as_f64().unwrap_or(0.0);
                    let h_wcs = if active_spindle == "sub" { active_sub_h } else { wo_h };
                    if h_active {
                        lines.push("G53 (CANCEL TOOL LENGTH OFFSET)".into());
                        h_active = false;
                    }
                    lines.push("G30 P1".into());
                    lines.push("M146 (UNCLAMP C-AXIS BRAKE)".into());
                    lines.push(format!(
                        "(OKUMA MULTUS WORK PLANE: {} B={} C={})",
                        comment(wname),
                        fmt_num(b),
                        fmt_num(c)
                    ));
                    lines.push(format!(
                        "G00 B{} C{} (INDEX B-AXIS HEAD AND C-AXIS)",
                        fmt_num(b),
                        fmt_num(c)
                    ));
                    lines.push("M147 (CLAMP C-AXIS BRAKE)".into());
                    c_axis_clamped = true;
                    lines.push(format!(
                        "CALL OO88 PX={} PY={} PZ={} PH={h_wcs} PA=0. PB={} PC={}",
                        fmt_num(ox),
                        fmt_num(oy),
                        fmt_num(oz),
                        fmt_num(b),
                        fmt_num(c)
                    ));
                    twp_active = true;
                    g71_ret_plane = None;
                    modal.reset();
                }
                "work_plane_off" => {
                    if twp_active {
                        if h_active {
                            lines.push("G53 (CANCEL TOOL LENGTH OFFSET)".into());
                            h_active = false;
                        }
                        lines.push("G30 P1".into());
                        lines.push("CALL OO88 (CANCEL 3D COORDINATE CONVERSION)".into());
                        lines.push("M146 (UNCLAMP C-AXIS BRAKE)".into());
                        c_axis_clamped = false;
                        lines.push("G00 B0. C0.".into());
                        twp_active = false;
                        g71_ret_plane = None;
                        modal.reset();
                    }
                }
                "part_transfer" => {
                    let sub_grip = mv.meta["sub_grip_len_mm"].as_f64().unwrap_or(20.0);
                    let sync_rpm = mv.meta["sync_rpm"].as_f64().unwrap_or(800.0).round() as i64;
                    let at_z = mv.meta["at_z_mm"].as_f64().unwrap_or(-80.0);
                    let start_dia = mv.meta["start_dia_mm"].as_f64().unwrap_or(54.0);
                    let feed = mv.feed.unwrap_or(0.08);
                    let max_r = mv.max_rpm.unwrap_or(3000.0).round() as i64;
                    let vc = mv.surface_speed_m_min.unwrap_or(110.0).round() as i64;
                    let cool = mv.coolant.as_deref().unwrap_or("flood");
                    let sub_wo = mv.meta["sub_work_offset"].as_str().unwrap_or("G55");
                    let sub_h = okuma_wcs_h(sub_wo);
                    let c_phase_explicit = mv.meta["c_phase_sync_explicit"].as_bool().unwrap_or(false);
                    let c_phase_on = mv.meta["c_phase_sync"].as_bool().unwrap_or(false);
                    let seat_mode = mv.meta["seat_mode"].as_str().unwrap_or("grip_len");

                    if emit_safe_restart {
                        if !just_restarted_for_transfer {
                            let h_wcs = if active_spindle == "sub" { active_sub_h } else { wo_h };
                            let cur_wo = format!("G15 H{h_wcs}");
                            let tag = pending_mode_restart.take().unwrap_or("SUB-SPINDLE HANDOFF");
                            let tl = mv.tool_name.as_deref().map(comment);
                            emit_millturn_safe_restart_header(
                                &mut lines,
                                &mut next_restart_n,
                                mv.step_index,
                                &mv.step_title,
                                Some(tag),
                                tl.as_deref(),
                                false,
                                active_spindle,
                                &cur_wo,
                                cur_max_rpm,
                                machine,
                            );
                        } else if opts.prove_mode {
                            lines.push("M01 (OPTIONAL STOP - SUB-SPINDLE HANDOFF)".into());
                        }
                    }
                    just_restarted_for_transfer = false;

                    lines.push("(AUTOMATED SUB-SPINDLE HANDOFF: OP 1 G140 -> OP 2 G141)".into());
                    lines.push("M249 (SUB-SPINDLE CHUCK OPEN)".into());
                    lines.push(format!("G97 S{sync_rpm} M03"));
                    if !c_phase_explicit {
                        lines.push("M151 (SYNCHRONIZE MAIN AND SUB-SPINDLE PHASE/SPEED)".into());
                    } else if c_phase_on {
                        lines.push("M151 (SYNCHRONIZE MAIN AND SUB-SPINDLE SPEED)".into());
                        lines.push("M189 (LOCK C1-C2 PHASE SYNC)".into());
                    } else {
                        lines.push("M151 (SPEED SYNC ONLY - C-PHASE SYNC SKIPPED)".into());
                    }
                    if seat_mode == "shoulder_seat" {
                        lines.push(format!(
                            "G22 W{} D5. L1. F200. (TORQUE-LIMIT SHOULDER SEAT ADVANCE)",
                            fmt_num(-sub_grip)
                        ));
                    } else {
                        lines.push(format!("G00 W{} (SUB-SPINDLE APPROACH TO GRIP)", fmt_num(-sub_grip)));
                    }
                    lines.push("M248 (SUB-SPINDLE CHUCK CLAMP)".into());
                    lines.push(format!("G50 S{max_r}"));
                    lines.push(format!("G96 S{vc} M03"));
                    lines.push(if cool == "through_spindle" || cool == "tsc" {
                        machine.options.tsc_on_mcode.clone().unwrap_or_else(|| "M08".into())
                    } else {
                        "M08".into()
                    });
                    if opts.prove_mode && need_prove_z_check {
                        lines.push(fmt_prove_z_check_comment(false, at_z));
                        need_prove_z_check = false;
                    }
                    lines.push(format!("G00 X{} Z{}", fmt_num(start_dia), fmt_num(at_z)));
                    modal.ensure_turn_feed_mode(&mut lines, mv.feed_mode.as_deref(), "G94", "G95");
                    lines.push(format!("G01 X0. F{} (SYNCHRONIZED PART-OFF)", fmt_num(feed)));
                    modal.restore_turn_per_rev(&mut lines, "G95");
                    lines.push(format!("G00 X{}", fmt_num(start_dia)));
                    lines.push("M09".into());
                    lines.push("M150 (CANCEL SPINDLE SYNC)".into());
                    lines.push("M84 (MAIN CHUCK UNCLAMP)".into());
                    lines.push("G30 P1 (SAFE RETRACT BEFORE G141 SPINDLE SWITCH)".into());
                    lines.push("G40".into());
                    lines.push("G141 (SWITCH TO SUB-SPINDLE OP 2 MODE)".into());
                    lines.push(format!("G15 H{sub_h} (SUB-SPINDLE WORK COORDINATE SYSTEM {sub_h})"));
                    active_spindle = "sub";
                    active_spindle_g = 141;
                    active_sub_h = sub_h;
                    pending_handoff_restart = true;
                    modal.reset();
                }
                "pause" | "operator_stop" => {
                    if !in_mill_mode {
                        modal.restore_turn_per_rev(&mut lines, "G95");
                    }
                    let reason = mv.meta["reason"].as_str().unwrap_or("OPERATOR ACTION");
                    lines.push(format!("M00 ({})", ref_comment(reason)));
                    modal.reset();
                }
                "optional_stop" => {
                    if !in_mill_mode {
                        modal.restore_turn_per_rev(&mut lines, "G95");
                    }
                    let reason = mv.meta["reason"].as_str().unwrap_or("OPERATOR CHECK");
                    lines.push(format!("M01 ({})", ref_comment(reason)));
                    modal.reset();
                }
                "probe_datum_z" => {
                    if !in_mill_mode {
                        modal.restore_turn_per_rev(&mut lines, "G95");
                    }
                    let ez = mv.meta["expected_z_mm"].as_f64().or(mv.z).unwrap_or(0.0);
                    let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.5);
                    let loc_wo = mv.meta["work_offset"].as_str().unwrap_or(&setup.work_offset);
                    let h_idx = okuma_wcs_h(loc_wo);
                    lines.push(format!(
                        "(PROBE Z SURFACE EXPECTED Z={} TOL={}MM -> G15 H{h_idx})",
                        fmt_num(ez),
                        fmt_num(tol)
                    ));
                    lines.push(format!(
                        "CALL OO10 PMOD=1 PZ={} PTOL={}",
                        fmt_num(ez),
                        fmt_num(tol)
                    ));
                    modal.reset();
                }
                "probe_datum_c" => {
                    let az = mv.meta["at_z_mm"].as_f64().or(mv.z).unwrap_or(-20.0);
                    let ec = mv.meta["expected_c_deg"].as_f64().or(mv.c).unwrap_or(0.0);
                    let tol = mv.meta["tol_deg"].as_f64().unwrap_or(1.0);
                    let feat = mv.meta["feature"].as_str().unwrap_or("flat");
                    let loc_wo = mv.meta["work_offset"].as_str().unwrap_or(&setup.work_offset);
                    let h_idx = okuma_wcs_h(loc_wo);
                    lines.push(format!(
                        "(PROBE C-AXIS {} AT Z={} EXPECTED C={} -> G15 H{h_idx})",
                        ref_comment(feat),
                        fmt_num(az),
                        fmt_num(ec)
                    ));
                    lines.push(format!(
                        "CALL OO18 PMOD=1 PZ={} PC={} PTOL={}",
                        fmt_num(az),
                        fmt_num(ec),
                        fmt_num(tol)
                    ));
                    modal.reset();
                }
                "check_tool" => {
                    if !in_mill_mode {
                        modal.restore_turn_per_rev(&mut lines, "G95");
                    }
                    let tn = mv.meta["tool_name"].as_str().or(mv.tool_name.as_deref()).unwrap_or("TOOL");
                    let mode = mv.meta["mode"].as_str().unwrap_or("breakage");
                    let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.1);
                    let st = pocket_map.get(tn).copied().unwrap_or(active_pocket);
                    lines.push(format!(
                        "({})",
                        ref_comment(&format!("TOOL SETTER CHECK: {tn} MODE={mode} TOL={tol:.3}MM"))
                    ));
                    lines.push(format!("CALL OO30 PT={st} PMOD=1 PTOL={}", fmt_num(tol)));
                    modal.reset();
                }
                "rapid" => {
                    if in_mill_mode {
                        let px = mv.meta["local_x"].as_f64().or(mv.x);
                        let py = mv.meta["local_y"].as_f64().or(mv.y);
                        let pz = mv.meta["local_z"].as_f64().or(mv.z);
                        if !h_active {
                            if let Some(z) = pz {
                                let fx = px.map(fmt_num);
                                let fy = py.map(fmt_num);
                                let fz = fmt_num(z);
                                let mut w = vec!["G00".to_string()];
                                if let Some(ref s) = fx { w.push(format!("X{s}")); }
                                if let Some(ref s) = fy { w.push(format!("Y{s}")); }
                                if w.len() > 1 {
                                    lines.push(w.join(" "));
                                    lines.push(format!("G56 H{active_pocket:02} Z{fz}"));
                                } else {
                                    lines.push(format!("G00 G56 H{active_pocket:02} Z{fz}"));
                                }
                                modal.g_mode = Some(0);
                                if let Some(s) = fx { modal.x = Some(s); }
                                if let Some(s) = fy { modal.y = Some(s); }
                                modal.z = Some(fz);
                                h_active = true;
                                continue;
                            }
                        }
                        let fx = px.map(fmt_num);
                        let fy = py.map(fmt_num);
                        let fz = pz.map(fmt_num);
                        let mut axis_words = Vec::new();
                        if let Some(ref s) = fx {
                            if modal.x.as_deref() != Some(s.as_str()) { axis_words.push(format!("X{s}")); }
                        }
                        if let Some(ref s) = fy {
                            if modal.y.as_deref() != Some(s.as_str()) { axis_words.push(format!("Y{s}")); }
                        }
                        if let Some(ref s) = fz {
                            if modal.z.as_deref() != Some(s.as_str()) { axis_words.push(format!("Z{s}")); }
                        }
                        if !axis_words.is_empty() {
                            if opts.prove_mode && need_prove_z_check {
                                if let Some(z_val) = pz {
                                    let prev_z = modal.z.as_deref().and_then(|s| s.parse::<f64>().ok());
                                    if prev_z.is_some_and(|pz_prev| z_val < pz_prev - 1e-4) {
                                        lines.push(fmt_prove_z_check_comment(false, z_val));
                                        need_prove_z_check = false;
                                    }
                                }
                            }
                            let mut w = Vec::new();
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
                    } else {
                        let fx = mv.dia.map(fmt_num);
                        let fz = mv.z.map(fmt_num);
                        let mut axis_words = Vec::new();
                        if let Some(ref s) = fx {
                            if modal.x.as_deref() != Some(s.as_str()) { axis_words.push(format!("X{s}")); }
                        }
                        if let Some(ref s) = fz {
                            if modal.z.as_deref() != Some(s.as_str()) { axis_words.push(format!("Z{s}")); }
                        }
                        if !axis_words.is_empty() {
                            if opts.prove_mode && need_prove_z_check && has_active_tool {
                                if let Some(z_val) = mv.z {
                                    lines.push(fmt_prove_z_check_comment(false, z_val));
                                    need_prove_z_check = false;
                                }
                            }
                            let mut w = Vec::new();
                            if modal.g_mode != Some(0) {
                                w.push("G00".to_string());
                                modal.g_mode = Some(0);
                            }
                            w.extend(axis_words);
                            if let Some(s) = fx { modal.x = Some(s); }
                            if let Some(s) = fz { modal.z = Some(s); }
                            lines.push(w.join(" "));
                        }
                    }
                }
                "linear" => {
                    if in_mill_mode {
                        let crc = mv.meta.get("crc").and_then(|v| v.as_str()).filter(|s| matches!(*s, "G41" | "G42" | "G40"));
                        let pz_val = mv.meta["local_z"].as_f64().or(mv.z);
                        let fx = mv.meta["local_x"].as_f64().or(mv.x).map(fmt_num);
                        let fy = mv.meta["local_y"].as_f64().or(mv.y).map(fmt_num);
                        let fz = pz_val.map(fmt_num);
                        let mut axis_words = Vec::new();
                        if let Some(ref s) = fx {
                            if modal.x.as_deref() != Some(s.as_str()) { axis_words.push(format!("X{s}")); }
                        }
                        if let Some(ref s) = fy {
                            if modal.y.as_deref() != Some(s.as_str()) { axis_words.push(format!("Y{s}")); }
                        }
                        if let Some(ref s) = fz {
                            if modal.z.as_deref() != Some(s.as_str()) { axis_words.push(format!("Z{s}")); }
                        }
                        if crc.is_some() || !axis_words.is_empty() {
                            if opts.prove_mode && need_prove_z_check {
                                if let Some(z_val) = pz_val {
                                    let prev_z = modal.z.as_deref().and_then(|s| s.parse::<f64>().ok());
                                    if prev_z.is_none_or(|pz_prev| z_val < pz_prev - 1e-4) {
                                        lines.push(fmt_prove_z_check_comment(false, z_val));
                                        need_prove_z_check = false;
                                    }
                                }
                            }
                            let mut w = Vec::new();
                            if let Some(code) = crc {
                                w.push(code.to_string());
                                if matches!(code, "G41" | "G42") {
                                    w.push(format!("D{active_pocket:02}"));
                                }
                                w.push("G01".to_string());
                                modal.g_mode = Some(1);
                            } else if modal.g_mode != Some(1) {
                                w.push("G01".to_string());
                                modal.g_mode = Some(1);
                            }
                            w.extend(axis_words);
                            if let Some(f) = mv.feed {
                                let fs = fmt_num(f);
                                if modal.f.as_deref() != Some(fs.as_str()) {
                                    w.push(format!("F{fs}"));
                                    modal.f = Some(fs);
                                }
                            }
                            if let Some(s) = fx { modal.x = Some(s); }
                            if let Some(s) = fy { modal.y = Some(s); }
                            if let Some(s) = fz { modal.z = Some(s); }
                            lines.push(w.join(" "));
                        }
                    } else {
                        modal.ensure_turn_feed_mode(&mut lines, mv.feed_mode.as_deref(), "G94", "G95");
                        let tnrc = mv.meta.get("tnrc").and_then(|v| v.as_str()).filter(|s| matches!(*s, "G41" | "G42" | "G40"));
                        let fx = mv.dia.map(fmt_num);
                        let fz = mv.z.map(fmt_num);
                        let mut axis_words = Vec::new();
                        if let Some(ref s) = fx {
                            if modal.x.as_deref() != Some(s.as_str()) { axis_words.push(format!("X{s}")); }
                        }
                        if let Some(ref s) = fz {
                            if modal.z.as_deref() != Some(s.as_str()) { axis_words.push(format!("Z{s}")); }
                        }
                        if tnrc.is_some() || !axis_words.is_empty() {
                            let mut w = Vec::new();
                            if let Some(code) = tnrc {
                                w.push(code.to_string());
                                w.push("G01".to_string());
                                modal.g_mode = Some(1);
                            } else if modal.g_mode != Some(1) {
                                w.push("G01".to_string());
                                modal.g_mode = Some(1);
                            }
                            w.extend(axis_words);
                            if let Some(f) = mv.feed {
                                let fs = fmt_num(f);
                                if modal.f.as_deref() != Some(fs.as_str()) {
                                    w.push(format!("F{fs}"));
                                    modal.f = Some(fs);
                                }
                            }
                            if let Some(s) = fx { modal.x = Some(s); }
                            if let Some(s) = fz { modal.z = Some(s); }
                            lines.push(w.join(" "));
                        }
                    }
                }
                "arc_cw" | "arc_ccw" => {
                    if !in_mill_mode {
                        modal.ensure_turn_feed_mode(&mut lines, mv.feed_mode.as_deref(), "G94", "G95");
                    }
                    let code_num = if mv.kind == "arc_cw" { 2u8 } else { 3u8 };
                    let g = if code_num == 2 { "G02" } else { "G03" };
                    let mut w = vec![g.to_string()];
                    if in_mill_mode {
                        let fx = mv.meta["local_x"].as_f64().or(mv.x).map(fmt_num);
                        let fy = mv.meta["local_y"].as_f64().or(mv.y).map(fmt_num);
                        let fz = mv.meta["local_z"].as_f64().or(mv.z).map(fmt_num);
                        let ii = mv.meta["local_i"].as_f64().or(mv.i);
                        let jj = mv.meta["local_j"].as_f64().or(mv.j);
                        let xc = fx.as_ref().is_some_and(|s| modal.x.as_deref() != Some(s.as_str()));
                        let yc = fy.as_ref().is_some_and(|s| modal.y.as_deref() != Some(s.as_str()));
                        let zc = fz.as_ref().is_some_and(|s| modal.z.as_deref() != Some(s.as_str()));
                        let force_xy = !xc && !yc && !zc;
                        if let Some(s) = fx {
                            if xc || force_xy { w.push(format!("X{s}")); }
                            modal.x = Some(s);
                        }
                        if let Some(s) = fy {
                            if yc || force_xy { w.push(format!("Y{s}")); }
                            modal.y = Some(s);
                        }
                        if let Some(s) = fz {
                            if zc { w.push(format!("Z{s}")); }
                            modal.z = Some(s);
                        }
                        if let Some(i) = ii { w.push(format!("I{}", fmt_num(i))); }
                        if let Some(j) = jj { w.push(format!("J{}", fmt_num(j))); }
                    } else {
                        let fx = mv.dia.map(fmt_num);
                        let fz = mv.z.map(fmt_num);
                        let xc = fx.as_ref().is_some_and(|s| modal.x.as_deref() != Some(s.as_str()));
                        let zc = fz.as_ref().is_some_and(|s| modal.z.as_deref() != Some(s.as_str()));
                        let force_xz = !xc && !zc;
                        if let Some(s) = fx {
                            if xc || force_xz { w.push(format!("X{s}")); }
                            modal.x = Some(s);
                        }
                        if let Some(s) = fz {
                            if zc || force_xz { w.push(format!("Z{s}")); }
                            modal.z = Some(s);
                        }
                        if let Some(r) = mv.r { w.push(format!("R{}", fmt_num(r))); }
                    }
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
                "cycle_drill" | "cycle_peck" | "cycle_tap" => {
                    if in_mill_mode {
                        let px = mv.meta["local_x"].as_f64().or(mv.x).unwrap_or(0.0);
                        let py = mv.meta["local_y"].as_f64().or(mv.y).unwrap_or(0.0);
                        let pz = mv.meta["local_z"].as_f64().or(mv.z).unwrap_or(-10.0);
                        let r_pl = mv.meta["r_plane_mm"].as_f64().unwrap_or(2.0);
                        let ret_z = r_pl + 10.0;
                        if !h_active {
                            lines.push(format!("G00 X{} Y{}", fmt_num(px), fmt_num(py)));
                            lines.push(format!("G56 H{active_pocket:02} Z{}", fmt_num(ret_z)));
                            h_active = true;
                        }
                        if g71_ret_plane.is_none_or(|z| (z - ret_z).abs() > 1e-4) {
                            lines.push(format!("G71 Z{} (OKUMA RETURN PLANE)", fmt_num(ret_z)));
                            g71_ret_plane = Some(ret_z);
                        }
                        if opts.prove_mode && need_prove_z_check {
                            lines.push(fmt_prove_z_check_comment(false, r_pl));
                            need_prove_z_check = false;
                        }
                        let feed = mv.feed.unwrap_or(300.0);
                        match mv.kind.as_str() {
                            "cycle_drill" => lines.push(format!(
                                "G81 X{} Y{} Z{} R{} F{} M53",
                                fmt_num(px), fmt_num(py), fmt_num(pz), fmt_num(r_pl), fmt_num(feed)
                            )),
                            "cycle_peck" => {
                                let q = mv.meta["peck_mm"].as_f64().unwrap_or(3.0);
                                lines.push(format!(
                                    "G83 X{} Y{} Z{} R{} Q{} F{} M53",
                                    fmt_num(px), fmt_num(py), fmt_num(pz), fmt_num(r_pl), fmt_num(q), fmt_num(feed)
                                ));
                            }
                            "cycle_tap" => lines.push(format!(
                                "G284 X{} Y{} Z{} R{} F{} M53",
                                fmt_num(px), fmt_num(py), fmt_num(pz), fmt_num(r_pl), fmt_num(feed)
                            )),
                            _ => {}
                        }
                        canned_active = true;
                        modal.reset();
                    } else {
                        let z_target = mv.z.unwrap_or(-15.0);
                        let peck = mv.meta["peck_mm"].as_f64().unwrap_or(0.0);
                        let retract = mv.meta["retract_z_mm"].as_f64().unwrap_or(2.0);
                        let fword = mv.feed.map(|f| format!(" F{}", fmt_num(f))).unwrap_or_default();
                        if opts.prove_mode && need_prove_z_check {
                            lines.push(fmt_prove_z_check_comment(false, z_target));
                            need_prove_z_check = false;
                        }
                        if mv.kind == "cycle_tap" {
                            modal.restore_turn_per_rev(&mut lines, "G95");
                            lines.push(format!("G284 Z{}{}", fmt_num(z_target), fword));
                            lines.push("G80".into());
                        } else if peck > 0.0 {
                            modal.ensure_turn_feed_mode(&mut lines, mv.feed_mode.as_deref(), "G94", "G95");
                            lines.push(format!(
                                "G74 X0. Z{} D{} L{}{}",
                                fmt_num(z_target),
                                fmt_num(peck),
                                fmt_num(peck),
                                fword
                            ));
                        } else {
                            modal.ensure_turn_feed_mode(&mut lines, mv.feed_mode.as_deref(), "G94", "G95");
                            lines.push(format!("G01 Z{}{}", fmt_num(z_target), fword));
                            lines.push(format!("G00 Z{}", fmt_num(retract)));
                        }
                        modal.reset();
                    }
                }
                "cycle_thread" => {
                    modal.restore_turn_per_rev(&mut lines, "G95");
                    let major = mv.meta["major_dia_mm"].as_f64().unwrap_or(24.0);
                    let pitch = mv.meta["pitch_mm"].as_f64().unwrap_or(1.5);
                    let z_end = mv.meta["z_end_mm"].as_f64().unwrap_or(-20.0);
                    let z_start = mv.meta["z_start_mm"].as_f64().unwrap_or(2.0);
                    if opts.prove_mode && need_prove_z_check {
                        lines.push(fmt_prove_z_check_comment(false, z_start));
                        need_prove_z_check = false;
                    }
                    let infeed_angle = mv.meta["infeed_angle_deg"].as_i64().unwrap_or(60).clamp(0, 80);
                    let infeed_mode = mv.meta["infeed"].as_str().unwrap_or("flank_29deg");
                    let infeed_m = match infeed_mode {
                        "radial" if infeed_angle == 0 => "M31",
                        "alternating" => "M33",
                        _ => "M32",
                    };
                    let depths = mv.meta["pass_depths_mm"].as_array();
                    let tdepth_rad = depths
                        .and_then(|arr| arr.last())
                        .and_then(|v| v.as_f64())
                        .unwrap_or(0.6134 * pitch);
                    let final_dia = major - 2.0 * tdepth_rad;
                    let h_dia = (major - final_dia).max(0.1);
                    let d_first_rad = depths
                        .and_then(|arr| arr.first())
                        .and_then(|v| v.as_f64())
                        .unwrap_or(0.25);
                    let d_first_dia = (2.0 * d_first_rad).min(h_dia).max(0.05);
                    let u_fin_dia = 0.1_f64.min(h_dia * 0.25);
                    lines.push(format!(
                        "G71 X{} Z{} B{infeed_angle}. D{} U{} H{} F{} {infeed_m} M73",
                        fmt_num(final_dia),
                        fmt_num(z_end),
                        fmt_num(d_first_dia),
                        fmt_num(u_fin_dia),
                        fmt_num(h_dia),
                        fmt_num(pitch)
                    ));
                    modal.reset();
                }
                _ => {}
            }
        }

        if canned_active {
            lines.push("G80".into());
        }
        if twp_active {
            lines.push("CALL OO88 (CANCEL 3D COORDINATE CONVERSION)".into());
        }
        if h_active {
            lines.push("G53 (CANCEL TOOL LENGTH OFFSET)".into());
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

        if !in_mill_mode {
            modal.restore_turn_per_rev(&mut lines, "G95");
        }
        lines.push("G130 (SUPER-NURBS OFF)".into());
        lines.push("M09".into());
        lines.push("M05".into());
        lines.push("M12".into());
        if c_axis_clamped {
            lines.push("M146".into());
        }
        if c_axis_engaged {
            lines.push("M109".into());
        }
        lines.push("G40".into());
        lines.push("G30 P1".into());
        if active_spindle_g != 140 {
            lines.push("G140 (RESTORE MAIN SPINDLE MODE)".into());
        }
        for hook in &machine.hooks.program_footer_lines {
            lines.push(hook.clone());
        }
        lines.push("M02".into());
        lines.push("%".into());

        sanitize_lines_in_place(&mut lines, ControllerDialect::OkumaOsp);
        out_files.insert(format!("setup_{}", setup.index), format!("{}\n", lines.join("\n")));
    }

    (
        out_files,
        SourceMap {
            program_name: plan.program_name.clone(),
            controller: controller.to_string(),
            entries,
        },
    )
}

fn siemens_mt_prog_ident(name: &str) -> String {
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
        if out.len() >= 24 {
            break;
        }
    }
    let trimmed = out.trim_end_matches('_');
    if trimmed.is_empty() {
        "CLEARNC_MT".into()
    } else {
        trimmed.to_string()
    }
}

/// Siemens SINUMERIK 840D sl / ONE Multi-Tasking Mill-Turn Post-Processor.
///
/// Emits native SINUMERIK mill-turn syntax:
/// - `%_N_<PROG>_MPF`, `; ...` comments, `DIAMON`, `G18 G95` / `G17 G94`, `SETMS(1)`/`SETMS(2)`
/// - Secondary B-axis sub-spindle tool offsets via `T<st> D<sub_off>` (e.g. `D2`) + `G00 B180.`
/// - Sub-spindle handoff: `COUPON(S2,S1,0)` (C-phase locked) vs `COUPON(S2,S1)` (speed-only),
///   `FXS[Z2]=1 FXST[Z2]=25` torque-limit shoulder seating, `COUPOF(S2,S1)`
/// - Native probing & tool-setter cycles: `CYCLE978` (Z surface), `CYCLE998` (C-axis rotary), `CYCLE982` (tool check)
fn post_millturn_siemens_840d(
    plan: &MotionPlan,
    machine: &crate::machines::MachineProfile,
    controller: &str,
    pocket_map: &HashMap<String, usize>,
    opts: &MillTurnPostOptions,
) -> (BTreeMap<String, String>, SourceMap) {
    let emit_safe_restart = opts.safe_restart || opts.prove_mode;
    let machine_max_rpm = machine.kinematics.max_spindle_rpm.max(1) as i64;
    let mut out_files = BTreeMap::new();
    let mut entries = Vec::new();
    let ident = siemens_mt_prog_ident(&plan.program_name);

    for setup in &plan.setups {
        let mut lines: Vec<String> = Vec::new();
        let wo = if setup.work_offset.is_empty() {
            "G54".to_string()
        } else {
            setup.work_offset.clone()
        };

        lines.push(format!("%_N_{ident}_S{}_MPF", setup.index));
        lines.push(format!(
            "; CLEARNC MILL-TURN | CONTROLLER: {} | MATERIAL: {}",
            comment(&machine.header_label()),
            comment(&plan.material)
        ));
        if opts.prove_mode {
            lines.push(fmt_prove_banner_line(true));
        }
        lines.push("G21 G40 G80 G90".into());
        lines.push("DIAMON".into());
        lines.push("CYCLE800() ; CANCEL SWIVEL WORK PLANE".into());
        lines.push(wo.clone());
        emit_millturn_referencing_summary(&mut lines, setup, pocket_map, machine.dialect);

        let mut in_mill_mode = false;
        let mut twp_active = false;
        let mut active_pocket = 1usize;
        let mut active_spindle = "main";
        let mut active_sub_wo = "G55".to_string();
        let mut active_rpm: i64 = 500;
        let mut modal = MtModalState::default();
        let mut next_restart_n = 100u32;
        let mut has_active_tool = false;
        let mut cur_max_rpm = compute_setup_max_rpm(setup, machine);
        let mut pending_mode_restart: Option<&'static str> = None;
        let mut pending_handoff_restart = false;
        let mut just_restarted_for_transfer = false;
        let mut need_prove_z_check = false;
        let mut last_z_mm: Option<f64> = None;
        let mut cur_step: Option<(usize, String, usize, usize, Vec<String>)> = None;

        for (mv_idx, mv) in setup.moves.iter().enumerate() {
            if mv.op_kind != "setup_end" {
                let same = cur_step
                    .as_ref()
                    .is_some_and(|(idx, ttl, _, _, _)| *idx == mv.step_index && ttl == &mv.step_title);
                if !same {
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
                    lines.push(format!("; STEP {}: {}", mv.step_index, comment(&mv.step_title)));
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

            if let Some(auto_note) = mv.meta["auto_params_summary"].as_str() {
                let body = auto_note.strip_prefix("AUTO: ").unwrap_or(auto_note).replace('%', "PCT");
                lines.push(format!("; AUTO: {}", comment(&body)));
            }

            if let Some(mx) = mv.max_rpm {
                cur_max_rpm = (mx.round() as i64).clamp(1, machine_max_rpm);
            }
            if !matches!(
                mv.kind.as_str(),
                "tool_change" | "part_transfer" | "coolant" | "rapid" | "spindle"
            ) {
                just_restarted_for_transfer = false;
            }
            if emit_safe_restart
                && (pending_mode_restart.is_some() || pending_handoff_restart)
                && !matches!(
                    mv.kind.as_str(),
                    "tool_change"
                        | "part_transfer"
                        | "coolant"
                        | "rapid"
                        | "work_plane_off"
                        | "pause"
                        | "operator_stop"
                        | "optional_stop"
                        | "setup_end"
                        | "mode_mill"
                        | "mode_turn"
                )
            {
                let cur_wo = if active_spindle == "sub" {
                    active_sub_wo.as_str()
                } else {
                    wo.as_str()
                };
                let tag = take_pending_restart_tag(&mut pending_mode_restart, &mut pending_handoff_restart);
                emit_millturn_safe_restart_header(
                    &mut lines,
                    &mut next_restart_n,
                    mv.step_index,
                    &mv.step_title,
                    tag,
                    None,
                    in_mill_mode,
                    active_spindle,
                    cur_wo,
                    cur_max_rpm,
                    machine,
                );
                last_z_mm = None;
                modal.reset();
                if opts.prove_mode {
                    need_prove_z_check = true;
                }
            }

            match mv.kind.as_str() {
                "mode_turn" => {
                    let was_mill = in_mill_mode;
                    if twp_active {
                        lines.push("CYCLE800()".into());
                        twp_active = false;
                    }
                    active_spindle = mv.meta["spindle"].as_str().unwrap_or(active_spindle);
                    lines.push(if active_spindle == "sub" {
                        "SETMS(2) ; SUB-SPINDLE TURNING MODE".into()
                    } else {
                        "SETMS(1) ; MAIN SPINDLE TURNING MODE".into()
                    });
                    lines.push("DIAMON".into());
                    lines.push("G18 G95".into());
                    in_mill_mode = false;
                    last_z_mm = None;
                    modal.turn_feed_mode = MtTurnFeedMode::PerRev;
                    modal.reset();
                    if emit_safe_restart && (was_mill || pending_handoff_restart) {
                        let tag = if pending_handoff_restart {
                            pending_handoff_restart = false;
                            if was_mill {
                                "SUB-SPINDLE HANDOFF | MILL -> TURN"
                            } else {
                                "SUB-SPINDLE HANDOFF"
                            }
                        } else {
                            "MILL -> TURN"
                        };
                        if next_step_has_tool_change_or_transfer(&setup.moves, mv_idx) {
                            pending_mode_restart = Some(tag);
                        } else {
                            let cur_wo = if active_spindle == "sub" {
                                active_sub_wo.as_str()
                            } else {
                                wo.as_str()
                            };
                            emit_millturn_safe_restart_header(
                                &mut lines,
                                &mut next_restart_n,
                                mv.step_index,
                                &mv.step_title,
                                Some(tag),
                                None,
                                false,
                                active_spindle,
                                cur_wo,
                                cur_max_rpm,
                                machine,
                            );
                            if opts.prove_mode {
                                need_prove_z_check = true;
                            }
                        }
                    }
                }
                "mode_mill" => {
                    if !in_mill_mode {
                        modal.restore_turn_per_rev(&mut lines, "G95");
                    }
                    let was_mill = in_mill_mode;
                    active_spindle = mv.meta["spindle"].as_str().unwrap_or(active_spindle);
                    lines.push("M05".into());
                    lines.push("SPOS=0 ; ENGAGE C-AXIS MILLING MODE".into());
                    lines.push("DIAMOF".into());
                    lines.push("G17 G94".into());
                    in_mill_mode = true;
                    last_z_mm = None;
                    modal.reset();
                    if emit_safe_restart && (!was_mill || has_active_tool || pending_handoff_restart) {
                        let tag = if pending_handoff_restart {
                            pending_handoff_restart = false;
                            "SUB-SPINDLE HANDOFF | TURN -> MILL"
                        } else {
                            "TURN -> MILL"
                        };
                        if next_step_has_tool_change_or_transfer(&setup.moves, mv_idx) {
                            pending_mode_restart = Some(tag);
                        } else {
                            let cur_wo = if active_spindle == "sub" {
                                active_sub_wo.as_str()
                            } else {
                                wo.as_str()
                            };
                            emit_millturn_safe_restart_header(
                                &mut lines,
                                &mut next_restart_n,
                                mv.step_index,
                                &mv.step_title,
                                Some(tag),
                                None,
                                true,
                                active_spindle,
                                cur_wo,
                                cur_max_rpm,
                                machine,
                            );
                            if opts.prove_mode {
                                need_prove_z_check = true;
                            }
                        }
                    }
                }
                "tool_change" => {
                    if !in_mill_mode {
                        modal.restore_turn_per_rev(&mut lines, "G95");
                    }
                    if twp_active {
                        lines.push("CYCLE800()".into());
                        twp_active = false;
                    }
                    let tn = mv.tool_name.as_deref().unwrap_or("TOOL");
                    let pk = pocket_map.get(tn).copied().unwrap_or(1);
                    active_pocket = pk;
                    let d_edge = mv.meta["active_offset"].as_u64().unwrap_or(1);
                    if emit_safe_restart {
                        let cur_wo = if active_spindle == "sub" {
                            active_sub_wo.as_str()
                        } else {
                            wo.as_str()
                        };
                        let tool_lbl = format!("T{pk} D{d_edge} {}", comment(tn));
                        let tag = take_pending_restart_tag(&mut pending_mode_restart, &mut pending_handoff_restart);
                        emit_millturn_safe_restart_header(
                            &mut lines,
                            &mut next_restart_n,
                            mv.step_index,
                            &mv.step_title,
                            tag,
                            Some(&tool_lbl),
                            in_mill_mode,
                            active_spindle,
                            cur_wo,
                            cur_max_rpm,
                            machine,
                        );
                        just_restarted_for_transfer = true;
                    }
                    has_active_tool = true;
                    last_z_mm = None;
                    if opts.prove_mode {
                        need_prove_z_check = true;
                    }
                    lines.push(format!("T{pk} M06 ; {}", comment(tn)));
                    lines.push(format!("D{d_edge}"));
                    if let Some(b_deg) = mv.meta["b_axis_flip_deg"].as_f64() {
                        lines.push(format!("G00 B{} ; B-AXIS SUB-SPINDLE FLIP", fmt_num(b_deg)));
                    }
                    if in_mill_mode {
                        lines.push(if active_spindle == "sub" { active_sub_wo.clone() } else { wo.clone() });
                    }
                    modal.reset();
                }
                "spindle" => {
                    if mv.spindle_dir.as_deref() == Some("stop") {
                        lines.push("M05".into());
                    } else if in_mill_mode {
                        let rpm = mv.spindle_rpm.unwrap_or(6000.0).round() as i64;
                        active_rpm = rpm.max(1);
                        lines.push(format!("S3={rpm} M3=3 ; LIVE TOOL SPINDLE"));
                    } else {
                        let m_run = if mv.spindle_dir.as_deref() == Some("ccw") { "M04" } else { "M03" };
                        if let Some(vc) = mv.surface_speed_m_min {
                            if let Some(mx) = mv.max_rpm {
                                lines.push(format!("LIMS={}", mx.round() as i64));
                            }
                            lines.push(format!("G96 S{} {m_run}", vc.round() as i64));
                        } else if let Some(rpm) = mv.spindle_rpm {
                            active_rpm = (rpm.round() as i64).max(1);
                            lines.push(format!("G97 S{} {m_run}", rpm.round() as i64));
                        }
                    }
                }
                "coolant" => {
                    let c = mv.coolant.as_deref().unwrap_or("flood");
                    lines.push(match c {
                        "off" => "M09".into(),
                        "through_spindle" | "tsc" => "M07 ; THROUGH-SPINDLE COOLANT".into(),
                        _ => "M08".into(),
                    });
                }
                "work_plane_on" => {
                    let wname = mv.meta["name"].as_str().unwrap_or("PLANE");
                    let ox = mv.meta["origin"][0].as_f64().unwrap_or(0.0);
                    let oy = mv.meta["origin"][1].as_f64().unwrap_or(0.0);
                    let oz = mv.meta["origin"][2].as_f64().unwrap_or(0.0);
                    let b = mv.meta["tilt_b_deg"].as_f64().unwrap_or(0.0);
                    let c = mv.meta["rotate_c_deg"].as_f64().unwrap_or(0.0);
                    lines.push(format!(
                        "; SWIVEL WORK PLANE: {} B={} C={}",
                        comment(wname),
                        fmt_num(b),
                        fmt_num(c)
                    ));
                    lines.push(format!(
                        "CYCLE800(1,\"\",0,57,{},{},{},{},{},0,0,0,0,1)",
                        fmt_num(ox),
                        fmt_num(oy),
                        fmt_num(oz),
                        fmt_num(c),
                        fmt_num(b)
                    ));
                    twp_active = true;
                    modal.reset();
                }
                "work_plane_off" => {
                    if twp_active {
                        lines.push("CYCLE800()".into());
                        twp_active = false;
                        modal.reset();
                    }
                }
                "part_transfer" => {
                    let sub_grip = mv.meta["sub_grip_len_mm"].as_f64().unwrap_or(20.0);
                    let sync_rpm = mv.meta["sync_rpm"].as_f64().unwrap_or(800.0).round() as i64;
                    let at_z = mv.meta["at_z_mm"].as_f64().unwrap_or(-80.0);
                    let start_dia = mv.meta["start_dia_mm"].as_f64().unwrap_or(54.0);
                    let feed = mv.feed.unwrap_or(0.08);
                    let max_r = mv.max_rpm.unwrap_or(3000.0).round() as i64;
                    let vc = mv.surface_speed_m_min.unwrap_or(110.0).round() as i64;
                    let sub_wo = mv.meta["sub_work_offset"].as_str().unwrap_or("G55");
                    let c_phase_on = mv.meta["c_phase_sync"].as_bool().unwrap_or(false);
                    let seat_mode = mv.meta["seat_mode"].as_str().unwrap_or("grip_len");

                    if emit_safe_restart {
                        if !just_restarted_for_transfer {
                            let cur_wo = if active_spindle == "sub" {
                                active_sub_wo.as_str()
                            } else {
                                wo.as_str()
                            };
                            let tag = pending_mode_restart.take().unwrap_or("SUB-SPINDLE HANDOFF");
                            let tl = mv.tool_name.as_deref().map(comment);
                            emit_millturn_safe_restart_header(
                                &mut lines,
                                &mut next_restart_n,
                                mv.step_index,
                                &mv.step_title,
                                Some(tag),
                                tl.as_deref(),
                                false,
                                active_spindle,
                                cur_wo,
                                cur_max_rpm,
                                machine,
                            );
                        } else if opts.prove_mode {
                            lines.push("M01 ; OPTIONAL STOP - SUB-SPINDLE HANDOFF".into());
                        }
                    }
                    just_restarted_for_transfer = false;
                    last_z_mm = None;

                    lines.push("; AUTOMATED SUB-SPINDLE HANDOFF: OP 1 -> OP 2".into());
                    lines.push(format!("G97 S1={sync_rpm} M1=3"));
                    if c_phase_on {
                        lines.push("COUPDEF(S2,S1,1,1,\"FINE\",\"DV\") ; C1-C2 PHASE SYNC".into());
                        lines.push("COUPON(S2,S1,0) ; LOCK C1-C2 PHASE SYNC".into());
                    } else {
                        lines.push("COUPON(S2,S1) ; SPEED SYNC ONLY - C-PHASE SYNC SKIPPED".into());
                    }
                    if seat_mode == "shoulder_seat" {
                        lines.push("FXS[Z2]=1 FXST[Z2]=25 ; TORQUE-LIMIT SHOULDER SEAT".into());
                        lines.push(format!("G01 W={} F200. ; SHOULDER SEAT ADVANCE", fmt_num(-sub_grip)));
                        lines.push("FXS[Z2]=0".into());
                    } else {
                        lines.push(format!("G00 W={} ; SUB-SPINDLE APPROACH TO GRIP", fmt_num(-sub_grip)));
                    }
                    lines.push(format!("LIMS={max_r}"));
                    lines.push(format!("G96 S{vc} M03"));
                    lines.push("M08".into());
                    if opts.prove_mode && need_prove_z_check {
                        lines.push(fmt_prove_z_check_comment(true, at_z));
                        need_prove_z_check = false;
                    }
                    lines.push(format!("G00 X{} Z{}", fmt_num(start_dia), fmt_num(at_z)));
                    lines.push(format!("G01 X0. F{} ; SYNCHRONIZED PART-OFF", fmt_num(feed)));
                    lines.push(format!("G00 X{}", fmt_num(start_dia)));
                    lines.push("M09".into());
                    lines.push("COUPOF(S2,S1) ; CANCEL SPINDLE SYNC".into());
                    lines.push("SETMS(2)".into());
                    lines.push(format!("{sub_wo} ; SWITCH TO SUB-SPINDLE OP 2 WORK OFFSET"));
                    active_spindle = "sub";
                    active_sub_wo = sub_wo.to_string();
                    pending_handoff_restart = true;
                    modal.reset();
                }
                "pause" | "operator_stop" => {
                    let reason = mv.meta["reason"].as_str().unwrap_or("OPERATOR ACTION");
                    lines.push(format!("M00 ; {}", ref_comment(reason)));
                    modal.reset();
                }
                "optional_stop" => {
                    let reason = mv.meta["reason"].as_str().unwrap_or("OPERATOR CHECK");
                    lines.push(format!("M01 ; {}", ref_comment(reason)));
                    modal.reset();
                }
                "probe_datum_z" => {
                    let ez = mv.meta["expected_z_mm"].as_f64().or(mv.z).unwrap_or(0.0);
                    let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.5);
                    let loc_wo = mv.meta["work_offset"].as_str().unwrap_or(&wo);
                    lines.push(format!(
                        "; PROBE Z SURFACE EXPECTED Z={} TOL={}MM -> {loc_wo}",
                        fmt_num(ez),
                        fmt_num(tol)
                    ));
                    lines.push(format!(
                        "CYCLE978(100,10000,,1,{},10,10,3,2,1,\"\",,0,1.01,1.01,-1.01,0.34,1,0,,1,1)",
                        fmt_num(ez)
                    ));
                    modal.reset();
                }
                "probe_datum_c" => {
                    let az = mv.meta["at_z_mm"].as_f64().or(mv.z).unwrap_or(-20.0);
                    let ec = mv.meta["expected_c_deg"].as_f64().or(mv.c).unwrap_or(0.0);
                    let feat = mv.meta["feature"].as_str().unwrap_or("flat");
                    let loc_wo = mv.meta["work_offset"].as_str().unwrap_or(&wo);
                    lines.push(format!(
                        "; PROBE C-AXIS {} AT Z={} EXPECTED C={} -> {loc_wo}",
                        ref_comment(feat),
                        fmt_num(az),
                        fmt_num(ec)
                    ));
                    lines.push(format!(
                        "CYCLE998(100,10000,,1,{},10,10,3,2,1,\"\",,0,1.01,1.01,-1.01,0.34,1,0,,1,1)",
                        fmt_num(ec)
                    ));
                    modal.reset();
                }
                "check_tool" => {
                    let tn = mv.meta["tool_name"].as_str().or(mv.tool_name.as_deref()).unwrap_or("TOOL");
                    let mode = mv.meta["mode"].as_str().unwrap_or("breakage");
                    let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.1);
                    let st = pocket_map.get(tn).copied().unwrap_or(active_pocket);
                    lines.push(format!(
                        "; {}",
                        ref_comment(&format!("TOOL SETTER CHECK: {tn} MODE={mode} TOL={tol:.3}MM"))
                    ));
                    lines.push(format!("CYCLE982(100,10000,{st},1,{},0,0,0)", fmt_num(tol)));
                    modal.reset();
                }
                "rapid" => {
                    let z_val_opt = if in_mill_mode {
                        mv.meta["local_z"].as_f64().or(mv.z)
                    } else {
                        mv.z
                    };
                    let (fx, fy, fz) = if in_mill_mode {
                        (
                            mv.meta["local_x"].as_f64().or(mv.x).map(fmt_num),
                            mv.meta["local_y"].as_f64().or(mv.y).map(fmt_num),
                            z_val_opt.map(fmt_num),
                        )
                    } else {
                        (mv.dia.map(fmt_num), None, z_val_opt.map(fmt_num))
                    };
                    let mut w = vec!["G00".to_string()];
                    if let Some(s) = fx { w.push(format!("X{s}")); }
                    if let Some(s) = fy { w.push(format!("Y{s}")); }
                    if let Some(s) = fz { w.push(format!("Z{s}")); }
                    if w.len() > 1 {
                        if opts.prove_mode && need_prove_z_check {
                            if let Some(zv) = z_val_opt {
                                if in_mill_mode {
                                    if last_z_mm.is_some_and(|pz_prev| zv < pz_prev - 1e-4) {
                                        lines.push(fmt_prove_z_check_comment(true, zv));
                                        need_prove_z_check = false;
                                    }
                                } else if has_active_tool {
                                    lines.push(fmt_prove_z_check_comment(true, zv));
                                    need_prove_z_check = false;
                                }
                            }
                        }
                        if let Some(zv) = z_val_opt {
                            last_z_mm = Some(zv);
                        }
                        lines.push(w.join(" "));
                    }
                }
                "linear" => {
                    if !in_mill_mode {
                        modal.ensure_turn_feed_mode(&mut lines, mv.feed_mode.as_deref(), "G94", "G95");
                    }
                    let comp = if in_mill_mode {
                        mv.meta.get("crc").and_then(|v| v.as_str()).filter(|s| matches!(*s, "G41" | "G42" | "G40"))
                    } else {
                        mv.meta.get("tnrc").and_then(|v| v.as_str()).filter(|s| matches!(*s, "G41" | "G42" | "G40"))
                    };
                    let z_val_opt = if in_mill_mode {
                        mv.meta["local_z"].as_f64().or(mv.z)
                    } else {
                        mv.z
                    };
                    let (fx, fy, fz) = if in_mill_mode {
                        (
                            mv.meta["local_x"].as_f64().or(mv.x).map(fmt_num),
                            mv.meta["local_y"].as_f64().or(mv.y).map(fmt_num),
                            z_val_opt.map(fmt_num),
                        )
                    } else {
                        (mv.dia.map(fmt_num), None, z_val_opt.map(fmt_num))
                    };
                    let mut w = Vec::new();
                    if let Some(code) = comp { w.push(code.to_string()); }
                    w.push("G01".to_string());
                    if let Some(s) = fx { w.push(format!("X{s}")); }
                    if let Some(s) = fy { w.push(format!("Y{s}")); }
                    if let Some(s) = fz { w.push(format!("Z{s}")); }
                    if let Some(f) = mv.feed { w.push(format!("F{}", fmt_num(f))); }
                    if w.len() > 1 {
                        if opts.prove_mode && need_prove_z_check {
                            if let Some(zv) = z_val_opt {
                                if !in_mill_mode || last_z_mm.is_none_or(|pz_prev| zv < pz_prev - 1e-4) {
                                    lines.push(fmt_prove_z_check_comment(true, zv));
                                    need_prove_z_check = false;
                                }
                            }
                        }
                        if let Some(zv) = z_val_opt {
                            last_z_mm = Some(zv);
                        }
                        lines.push(w.join(" "));
                    }
                }
                "arc_cw" | "arc_ccw" => {
                    let g = if mv.kind == "arc_cw" { "G02" } else { "G03" };
                    let mut w = vec![g.to_string()];
                    if in_mill_mode {
                        if let Some(v) = mv.meta["local_x"].as_f64().or(mv.x) { w.push(format!("X{}", fmt_num(v))); }
                        if let Some(v) = mv.meta["local_y"].as_f64().or(mv.y) { w.push(format!("Y{}", fmt_num(v))); }
                        if let Some(v) = mv.meta["local_i"].as_f64().or(mv.i) { w.push(format!("I{}", fmt_num(v))); }
                        if let Some(v) = mv.meta["local_j"].as_f64().or(mv.j) { w.push(format!("J{}", fmt_num(v))); }
                    } else {
                        if let Some(v) = mv.dia { w.push(format!("X{}", fmt_num(v))); }
                        if let Some(v) = mv.z { w.push(format!("Z{}", fmt_num(v))); }
                        if let Some(v) = mv.r { w.push(format!("CR={}", fmt_num(v))); }
                    }
                    if let Some(f) = mv.feed { w.push(format!("F{}", fmt_num(f))); }
                    lines.push(w.join(" "));
                }
                "cycle_drill" | "cycle_peck" => {
                    let z_target = mv.z.unwrap_or(-15.0);
                    if opts.prove_mode && need_prove_z_check {
                        let check_z = if in_mill_mode {
                            mv.meta["r_plane_mm"].as_f64().unwrap_or(z_target)
                        } else {
                            z_target
                        };
                        lines.push(fmt_prove_z_check_comment(true, check_z));
                        need_prove_z_check = false;
                    }
                    let fword = mv.feed.map(|f| format!(" F{}", fmt_num(f))).unwrap_or_default();
                    lines.push(format!("G01 Z{}{}", fmt_num(z_target), fword));
                }
                "cycle_tap" => {
                    if in_mill_mode {
                        let px = mv.meta["local_x"].as_f64().or(mv.x).unwrap_or(0.0);
                        let py = mv.meta["local_y"].as_f64().or(mv.y).unwrap_or(0.0);
                        let pz = mv.meta["local_z"].as_f64().or(mv.z).unwrap_or(-10.0);
                        lines.push(format!("G00 X{} Y{}", fmt_num(px), fmt_num(py)));
                        if let Some((call, _, _)) =
                            crate::post_mill3::siemens_drill_cycle(mv, pz, active_rpm)
                        {
                            lines.push(call);
                        } else {
                            let r_pl = mv.meta["r_plane_mm"].as_f64().unwrap_or(2.0);
                            let rpm = mv.spindle_rpm.map(|r| r.round() as i64).unwrap_or(active_rpm);
                            let pitch = mv.meta["pitch_mm"]
                                .as_f64()
                                .unwrap_or_else(|| mv.feed.unwrap_or(rpm as f64) / (rpm.max(1) as f64));
                            lines.push(format!(
                                "CYCLE84({}, 0., {}, {}, , 0., 3, , {}, 0., {rpm}., {rpm}.)",
                                fmt_num(r_pl),
                                fmt_num(r_pl.max(2.0)),
                                fmt_num(pz),
                                fmt_num(pitch),
                            ));
                        }
                    } else {
                        modal.restore_turn_per_rev(&mut lines, "G95");
                        let depth = mv.meta["depth_mm"].as_f64().unwrap_or(10.0);
                        let z_start = mv.meta["z_start_mm"].as_f64().unwrap_or(0.0);
                        let z_bottom = mv.meta["z_bottom_mm"].as_f64().or(mv.z).unwrap_or(-depth);
                        let retract = mv.meta["retract_z_mm"].as_f64().unwrap_or(z_start + 2.0);
                        let pitch = mv.meta["pitch_mm"].as_f64().or(mv.feed).unwrap_or(1.25);
                        let rpm = mv
                            .spindle_rpm
                            .map(|r| r.round() as i64)
                            .unwrap_or(active_rpm)
                            .max(1);
                        lines.push(format!(
                            "MCALL CYCLE84({}, {}, {}, {}, , 0., 3, , {}, 0., {rpm}., {rpm}.)",
                            fmt_num(retract.max(z_start + 5.0)),
                            fmt_num(z_start),
                            fmt_num((retract - z_start).abs().max(2.0)),
                            fmt_num(z_bottom),
                            fmt_num(pitch),
                        ));
                        lines.push("G00 X0.".into());
                        lines.push("MCALL".into());
                    }
                    modal.reset();
                }
                _ => {}
            }
        }

        if twp_active {
            lines.push("CYCLE800()".into());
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
        lines.push("M09".into());
        lines.push("M05".into());
        lines.push("M30".into());

        sanitize_lines_in_place(&mut lines, ControllerDialect::Siemens840d);
        out_files.insert(format!("setup_{}", setup.index), format!("{}\n", lines.join("\n")));
    }

    (
        out_files,
        SourceMap {
            program_name: plan.program_name.clone(),
            controller: controller.to_string(),
            entries,
        },
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion::{MotionPlan, Move, SetupMotion};
    use serde_json::json;

    #[test]
    fn mazak_sub_spindle_mode_mill_stops_with_m305_and_footer_resets_m202() {
        let plan = MotionPlan {
            program_name: "Sub_Mill_End_Test".into(),
            flavor: "mill_turn".into(),
            material: "4140".into(),
            tools_used: vec!["em10".into()],
            tools_declared: vec!["em10".into()],
            tool_declared_slots: HashMap::new(),
            setups: vec![SetupMotion {
                index: 1,
                title: "Op2 Sub Mill".into(),
                orientation: "Z".into(),
                work_offset: "G54".into(),
                work_offsets: Vec::new(),
                station_order: None,
                g52_shift: None,
                datum_comments: Vec::new(),
                soft_jaw: None,
                flipped: false,
                setup_pause: None,
                engagement_opt: None,
                moves: vec![
                    Move {
                        kind: "mode_mill".into(),
                        step_index: 1,
                        step_title: "Sub Milling".into(),
                        meta: json!({ "spindle": "sub" }),
                        ..Default::default()
                    },
                    Move {
                        kind: "tool_change".into(),
                        tool_name: Some("em10".into()),
                        step_index: 1,
                        step_title: "Sub Milling".into(),
                        ..Default::default()
                    },
                    Move {
                        kind: "spindle".into(),
                        spindle_rpm: Some(4000.0),
                        spindle_dir: Some("cw".into()),
                        step_index: 1,
                        step_title: "Sub Milling".into(),
                        ..Default::default()
                    },
                ],
            }],
        };

        let (files, _) = post_millturn(&plan, "mazak_integrex_i200st", None, 6001).unwrap();
        let nc = files.get("setup_1").expect("setup_1");
        assert!(
            nc.contains("M305 (STOP TURNING SPINDLE)"),
            "expected M305 when entering mode_mill on sub-spindle, got:\n{nc}"
        );
        assert!(
            nc.contains("M202 (MAZAK TURNING MODE)\nG91 G28 X0. Z0.\nG90\nM30"),
            "expected Mazak footer to reset to M202 turning mode when ending in mill mode, got:\n{nc}"
        );
    }
}
