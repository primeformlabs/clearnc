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
    for ch in text.to_ascii_uppercase().chars() {
        if ch.is_ascii_alphanumeric() || matches!(ch, ' ' | '.' | '_' | '/' | '+' | '-') {
            out.push(ch);
        } else {
            out.push(' ');
        }
        if out.len() >= 68 {
            break;
        }
    }
    let trimmed = out.trim();
    if trimmed.is_empty() { "CLEARNC".into() } else { trimmed.to_string() }
}

#[derive(Default)]
struct MtModalState {
    g_mode: Option<u8>,
    x: Option<String>,
    y: Option<String>,
    z: Option<String>,
    f: Option<String>,
}

impl MtModalState {
    fn reset(&mut self) {
        *self = Self::default();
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
                    modal.reset();
                }
                "mode_mill" => {
                    active_spindle = mv.meta["spindle"].as_str().unwrap_or(active_spindle);
                    lines.push("M05 (STOP TURNING SPINDLE)".into());
                    lines.push("M200 (MAZAK MILLING MODE / C-AXIS ENABLE)".into());
                    lines.push("G17 G94".into());
                    in_mill_mode = true;
                    h_active = false;
                    modal.reset();
                }
                "tool_change" => {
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
                    } else if let Some(vc) = mv.surface_speed_m_min {
                        if let Some(mx) = mv.max_rpm {
                            lines.push(format!("G50 S{}", mx.round() as i64));
                        }
                        let m_run = if active_spindle == "sub" { "M303" } else { "M03" };
                        lines.push(format!("G96 S{} {m_run}", vc.round() as i64));
                    } else if let Some(rpm) = mv.spindle_rpm {
                        let m_run = if active_spindle == "sub" { "M303" } else { "M03" };
                        lines.push(format!("G97 S{} {m_run}", rpm.round() as i64));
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
                    lines.push(format!("G01 X0. F{} (SYNCHRONIZED PART-OFF)", fmt_num(feed)));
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
                            lines.push(format!("G84 Z{}{}", fmt_num(z_target), fword));
                            lines.push("G80".into());
                        } else if peck > 0.0 {
                            lines.push("G74 R1.".into());
                            lines.push(format!(
                                "G74 Z{} Q{}{}",
                                fmt_num(z_target),
                                (peck * 1000.0).round() as i64,
                                fword
                            ));
                        } else {
                            lines.push(format!("G01 Z{}{}", fmt_num(z_target), fword));
                            lines.push(format!("G00 Z{}", fmt_num(retract)));
                        }
                        modal.reset();
                    }
                }
                "cycle_thread" => {
                    let major = mv.meta["major_dia_mm"].as_f64().unwrap_or(24.0);
                    let pitch = mv.meta["pitch_mm"].as_f64().unwrap_or(1.5);
                    let z_end = mv.meta["z_end_mm"].as_f64().unwrap_or(-20.0);
                    if let Some(arr) = mv.meta["pass_depths_mm"].as_array() {
                        for d in arr {
                            if let Some(dv) = d.as_f64() {
                                let pass_dia = major - 2.0 * dv;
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
