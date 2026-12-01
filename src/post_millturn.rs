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

use crate::motion::{MotionPlan, SourceMap, TraceEntry};

fn fmt_num(v: f64) -> String {
    let r = (v * 1000.0).round() / 1000.0;
    if r == 0.0 {
        return "0.".into();
    }
    let s = format!("{r:.3}");
    s.trim_end_matches('0').to_string()
}

fn comment(text: &str) -> String {
    let mut out = String::new();
    for ch in text.chars() {
        if ch == '°' {
            continue;
        }
        let mapped = match ch {
            '—' | '–' | '−' => '-',
            c if c.is_ascii_alphanumeric() || matches!(c, ' ' | '.' | '_' | '/' | '+' | '-') => {
                c.to_ascii_uppercase()
            }
            _ => ' ',
        };
        out.push(mapped);
        if out.len() >= 68 {
            break;
        }
    }
    let trimmed = out.trim();
    if trimmed.is_empty() { "CLEARNC".into() } else { trimmed.to_string() }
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

pub fn post_millturn(
    plan: &MotionPlan,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    program_number: u32,
) -> Result<(BTreeMap<String, String>, SourceMap), String> {
    let machine = crate::machines::resolve_machine_for_flavor(controller, "mill_turn")?;

    let mut pocket_map: HashMap<String, usize> = HashMap::new();
    for (idx, t) in plan.tools_used.iter().enumerate() {
        let pk = tooling_map.and_then(|m| m.get(t).copied()).unwrap_or(idx + 1);
        pocket_map.insert(t.clone(), pk);
    }

    if machine.dialect == crate::machines::ControllerDialect::OkumaOsp {
        return Ok(post_millturn_okuma_osp(
            plan,
            &machine,
            controller,
            &pocket_map,
            program_number,
        ));
    }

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
        for hook in &machine.hooks.program_header_lines {
            lines.push(hook.clone());
        }
        lines.push("G21 G40 G80 G90".into());
        lines.push("G69 (CANCEL TILTED WORK PLANE)".into());
        lines.push(wo.clone());

        let mut in_mill_mode = false;
        let mut twp_active = false;
        let mut canned_active = false;
        let mut active_pocket = 1usize;
        let mut h_active = false;
        let mut active_spindle = "main";
        let mut modal = MtModalState::default();

        let mut cur_step: Option<(usize, String, usize, usize, Vec<String>)> = None;

        for mv in &setup.moves {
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

            match mv.kind.as_str() {
                "mode_turn" => {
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
                    modal.turn_feed_mode = MtTurnFeedMode::PerRev;
                    modal.reset();
                }
                "mode_mill" => {
                    if !in_mill_mode {
                        modal.restore_turn_per_rev(&mut lines, "G99");
                    }
                    active_spindle = mv.meta["spindle"].as_str().unwrap_or(active_spindle);
                    lines.push("M05 (STOP TURNING SPINDLE)".into());
                    lines.push("M200 (MAZAK MILLING MODE / C-AXIS ENABLE)".into());
                    lines.push("G17 G94".into());
                    in_mill_mode = true;
                    h_active = false;
                    modal.reset();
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
                    if in_mill_mode {
                        if h_active {
                            lines.push("G49".into());
                            h_active = false;
                        }
                        lines.push("G91 G28 X0. Z0.".into());
                        lines.push("G90".into());
                        lines.push(format!("T{pk:02} M06 ({})", comment(tn)));
                        lines.push(if active_spindle == "sub" { "G55".into() } else { wo.clone() });
                    } else {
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

                    lines.push("(AUTOMATED SUB-SPINDLE HANDOFF: OP 1 -> OP 2)".into());
                    lines.push("M307 (SUB-SPINDLE CHUCK OPEN)".into());
                    lines.push(format!("G97 S{sync_rpm} M03"));
                    lines.push("M511 (SYNCHRONIZE MAIN & SUB-SPINDLE PHASE/SPEED)".into());
                    lines.push(format!("G00 W{} (SUB-SPINDLE APPROACH TO GRIP)", fmt_num(-sub_grip)));
                    lines.push("M306 (SUB-SPINDLE CHUCK CLAMP)".into());
                    lines.push(format!("G50 S{max_r}"));
                    lines.push(format!("G96 S{vc} M03"));
                    lines.push(if cool == "through_spindle" { "M51".into() } else { "M08".into() });
                    lines.push(format!("G00 X{} Z{}", fmt_num(start_dia), fmt_num(at_z)));
                    modal.ensure_turn_feed_mode(&mut lines, mv.feed_mode.as_deref(), "G98", "G99");
                    lines.push(format!("G01 X0. F{} (SYNCHRONIZED PART-OFF)", fmt_num(feed)));
                    modal.restore_turn_per_rev(&mut lines, "G99");
                    lines.push(format!("G00 X{}", fmt_num(start_dia)));
                    lines.push("M09".into());
                    lines.push("M510 (CANCEL SPINDLE SYNC)".into());
                    lines.push("M207 (MAIN CHUCK UNCLAMP)".into());
                    lines.push("G28 W0. (RETRACT SUB-SPINDLE TO HOME)".into());
                    lines.push("G55 (SWITCH TO SUB-SPINDLE OP 2 WORK OFFSET)".into());
                    active_spindle = "sub";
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
                        let fx = mv.meta["local_x"].as_f64().or(mv.x).map(fmt_num);
                        let fy = mv.meta["local_y"].as_f64().or(mv.y).map(fmt_num);
                        let fz = mv.meta["local_z"].as_f64().or(mv.z).map(fmt_num);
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
                            let mut w = Vec::new();
                            if modal.g_mode != Some(1) {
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
                            let mut w = Vec::new();
                            if modal.g_mode != Some(1) {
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
                                lines.push(format!("M29 S{rpm}"));
                                lines.push(format!(
                                    "G99 G84 X{} Y{} Z{} R{} F{}",
                                    fmt_num(px), fmt_num(py), fmt_num(pz), fmt_num(r_pl), fmt_num(feed)
                                ));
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
                        if mv.kind == "cycle_tap" {
                            modal.restore_turn_per_rev(&mut lines, "G99");
                            lines.push(format!("G84 Z{}{}", fmt_num(z_target), fword));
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
                    modal.restore_turn_per_rev(&mut lines, "G99");
                    let major = mv.meta["major_dia_mm"].as_f64().unwrap_or(24.0);
                    let minor = mv.meta["minor_dia_mm"].as_f64().unwrap_or(major - 1.84);
                    let side = mv.meta["side"].as_str().unwrap_or("od");
                    let pitch = mv.meta["pitch_mm"].as_f64().unwrap_or(1.5);
                    let z_start = mv.meta["z_start_mm"].as_f64().unwrap_or(2.0);
                    let z_end = mv.meta["z_end_mm"].as_f64().unwrap_or(-20.0);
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
        lines.push("G91 G28 X0. Z0.".into());
        lines.push("G90".into());
        lines.push("M30".into());
        lines.push("%".into());

        out_files.insert(format!("setup_{}", setup.index), format!("{}\n", lines.join("\n")));
    }

    Ok((
        out_files,
        SourceMap {
            program_name: plan.program_name.clone(),
            controller: controller.to_string(),
            entries,
        },
    ))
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
) -> (BTreeMap<String, String>, SourceMap) {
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
        for hook in &machine.hooks.program_header_lines {
            lines.push(hook.clone());
        }
        lines.push("G140 (MAIN SPINDLE MODE)".into());
        lines.push("G18 G40 G80 G90 G95".into());
        lines.push(format!("G15 H{wo_h} (OKUMA WORK COORDINATE SYSTEM {wo_h})"));
        lines.push("G130 (ENSURE SUPER-NURBS OFF)".into());
        lines.push("G53 (CANCEL TOOL LENGTH OFFSET)".into());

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
        let mut modal = MtModalState::default();

        let mut cur_step: Option<(usize, String, usize, usize, Vec<String>)> = None;

        for mv in &setup.moves {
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

            match mv.kind.as_str() {
                "mode_turn" => {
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
                }
                "mode_mill" => {
                    if !in_mill_mode {
                        modal.restore_turn_per_rev(&mut lines, "G95");
                    }
                    active_spindle = mv.meta["spindle"].as_str().unwrap_or(active_spindle);
                    lines.push("M05 (STOP TURNING SPINDLE)".into());
                    lines.push("M110 (ENGAGE C-AXIS MILLING MODE)".into());
                    c_axis_engaged = true;
                    lines.push("G17 G94 (OKUMA MILLING MODE)".into());
                    in_mill_mode = true;
                    h_active = false;
                    g71_ret_plane = None;
                    modal.reset();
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
                    if in_mill_mode {
                        lines.push("G30 P1 (SAFE TOOL CHANGE HOME)".into());
                        lines.push(format!("T{pk:02} M06 ({})", comment(tn)));
                        let h_wcs = if active_spindle == "sub" { 2 } else { wo_h };
                        lines.push(format!("G15 H{h_wcs}"));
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
                    let h_wcs = if active_spindle == "sub" { 2 } else { wo_h };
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

                    lines.push("(AUTOMATED SUB-SPINDLE HANDOFF: OP 1 G140 -> OP 2 G141)".into());
                    lines.push("M249 (SUB-SPINDLE CHUCK OPEN)".into());
                    lines.push(format!("G97 S{sync_rpm} M03"));
                    lines.push("M151 (SYNCHRONIZE MAIN AND SUB-SPINDLE PHASE/SPEED)".into());
                    lines.push(format!("G00 W{} (SUB-SPINDLE APPROACH TO GRIP)", fmt_num(-sub_grip)));
                    lines.push("M248 (SUB-SPINDLE CHUCK CLAMP)".into());
                    lines.push(format!("G50 S{max_r}"));
                    lines.push(format!("G96 S{vc} M03"));
                    lines.push(if cool == "through_spindle" || cool == "tsc" {
                        machine.options.tsc_on_mcode.clone().unwrap_or_else(|| "M08".into())
                    } else {
                        "M08".into()
                    });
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
                    lines.push("G15 H2 (SUB-SPINDLE WORK COORDINATE SYSTEM 2)".into());
                    active_spindle = "sub";
                    active_spindle_g = 141;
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
                        let fx = mv.meta["local_x"].as_f64().or(mv.x).map(fmt_num);
                        let fy = mv.meta["local_y"].as_f64().or(mv.y).map(fmt_num);
                        let fz = mv.meta["local_z"].as_f64().or(mv.z).map(fmt_num);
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
                            let mut w = Vec::new();
                            if modal.g_mode != Some(1) {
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
                            let mut w = Vec::new();
                            if modal.g_mode != Some(1) {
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
