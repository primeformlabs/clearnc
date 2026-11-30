//! 5-Axis Milling Post-Processors for ClearNC (`mill_5axis`):
//! - `fanuc_5axis`: Fanuc 30i/31i-B5 (`G68.2` + `G53.1` + `G69`, `G43.4 H..` + `G49`, `M11`/`M10`, `G93`/`G94`)
//! - `mitsubishi_m80_5axis`: Mitsubishi M80 5-Axis (`G68.2` + `G53.1` + `G69`, `G43.4 H..`, `G52 X0. Y0. Z0.`)
//! - `siemens_840d`: Siemens SINUMERIK 840D (`CYCLE800(...)` tilted work plane, `TRAORI`/`TRAFOOF`, `G93`/`G94`)

use std::collections::{BTreeMap, HashMap};

use crate::motion::{MotionPlan, SourceMap, TraceEntry};

fn fmt_num(v: f64) -> String {
    let r = (v * 1000.0).round() / 1000.0;
    if r == 0.0 {
        return "0.".into();
    }
    let s = format!("{r:.3}");
    let trimmed = s.trim_end_matches('0');
    if trimmed.ends_with('.') {
        trimmed.to_string()
    } else {
        trimmed.to_string()
    }
}

fn comment(s: &str) -> String {
    s.chars()
        .map(|c| match c {
            '(' => '[',
            ')' => ']',
            _ => c.to_ascii_uppercase(),
        })
        .collect()
}

/// ISO modal state tracker per 5-axis setup.
/// Note: `f` is NEVER suppressed when `G93` inverse-time feed mode is active.
#[derive(Default)]
struct Mill5ModalState {
    g_mode: Option<u8>,
    x: Option<String>,
    y: Option<String>,
    z: Option<String>,
    a: Option<String>,
    b: Option<String>,
    c: Option<String>,
    f: Option<String>,
}

impl Mill5ModalState {
    fn reset(&mut self) {
        *self = Self::default();
    }
}

pub fn post_mill5(
    plan: &MotionPlan,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    program_number: u32,
) -> Result<(BTreeMap<String, String>, SourceMap), String> {
    let machine = crate::machines::resolve_machine_for_flavor(controller, "mill_5axis")?;
    let is_siemens = machine.dialect == crate::machines::ControllerDialect::Siemens840d;
    let is_m80 = machine.options.emit_g52_reset;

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

        if is_siemens {
            lines.push(format!("; CLEARNC 5-AXIS {} - {}", comment(&plan.program_name), comment(&setup.title)));
            lines.push(format!("; CONTROLLER: {} | MATERIAL: {}", comment(&machine.header_label()), comment(&plan.material)));
            for hook in &machine.hooks.program_header_lines {
                lines.push(hook.clone());
            }
            lines.push(format!("G17 G40 G90 G71 G94 {wo}"));
            lines.push("TRAFOOF".into());
            lines.push("CYCLE800()".into());
        } else {
            lines.push("%".into());
            lines.push(format!(
                "O{prog_no:04} ({} - {})",
                comment(&plan.program_name),
                comment(&setup.title)
            ));
            lines.push(format!(
                "(CLEARNC 5-AXIS | CONTROLLER: {} | MATERIAL: {})",
                comment(&machine.header_label()),
                comment(&plan.material)
            ));
            for hook in &machine.hooks.program_header_lines {
                lines.push(hook.clone());
            }
            lines.push("G17 G21 G40 G49 G80 G90 G94".into());
            lines.push("G69 (CANCEL TILTED WORK PLANE)".into());
            if is_m80 {
                lines.push("G52 X0. Y0. Z0.".into());
            }
            lines.push(wo.clone());
        }

        let mut active_pocket: usize = 1;
        let mut h_active = false;
        let mut twp_active = false;
        let mut rtcp_active = false;
        let mut g93_active = false;
        let mut canned_active = false;
        let mut modal = Mill5ModalState::default();

        let mut cur_step_idx: Option<usize> = None;
        let mut cur_step_title = String::new();
        let mut cur_step_src_line = 0usize;
        let mut cur_step_start_line = 0usize;
        let mut cur_step_tools: Vec<String> = Vec::new();

        let flush_trace = |entries: &mut Vec<TraceEntry>,
                           lines: &[String],
                           cur_step_idx: &mut Option<usize>,
                           cur_step_title: &mut String,
                           cur_step_src_line: &mut usize,
                           cur_step_start_line: &mut usize,
                           cur_step_tools: &mut Vec<String>| {
            if let Some(st_i) = cur_step_idx.take() {
                let end_l = lines.len().max(*cur_step_start_line);
                entries.push(TraceEntry {
                    setup_index: setup.index,
                    setup_title: setup.title.clone(),
                    step_index: st_i,
                    step_title: cur_step_title.clone(),
                    source_line: *cur_step_src_line,
                    gcode_start_line: *cur_step_start_line,
                    gcode_end_line: end_l,
                    tools: std::mem::take(cur_step_tools),
                });
            }
        };

        for mv in &setup.moves {
            if cur_step_idx != Some(mv.step_index) {
                flush_trace(
                    &mut entries,
                    &lines,
                    &mut cur_step_idx,
                    &mut cur_step_title,
                    &mut cur_step_src_line,
                    &mut cur_step_start_line,
                    &mut cur_step_tools,
                );
                cur_step_idx = Some(mv.step_index);
                cur_step_title = mv.step_title.clone();
                cur_step_src_line = mv.source_line;
                cur_step_start_line = lines.len() + 1;
                if is_siemens {
                    lines.push(format!("; STEP {}: {}", mv.step_index, comment(&mv.step_title)));
                } else {
                    lines.push(format!("(STEP {}: {})", mv.step_index, comment(&mv.step_title)));
                }
            }
            if let Some(ref tn) = mv.tool_name {
                if !cur_step_tools.contains(tn) {
                    cur_step_tools.push(tn.clone());
                }
            }

            if canned_active && !matches!(mv.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap") {
                lines.push("G80".into());
                canned_active = false;
                modal.reset();
            }

            match mv.kind.as_str() {
                "tool_change" => {
                    let tn = mv.tool_name.as_deref().unwrap_or("tool");
                    let pk = *pocket_map.get(tn).unwrap_or(&1);
                    active_pocket = pk;
                    if g93_active {
                        lines.push("G94".into());
                        g93_active = false;
                    }
                    if rtcp_active {
                        lines.push(if is_siemens { "TRAFOOF".into() } else { "G49".into() });
                        rtcp_active = false;
                        h_active = false;
                    }
                    if twp_active {
                        lines.push(if is_siemens { "CYCLE800()".into() } else { "G69".into() });
                        twp_active = false;
                    }
                    if is_siemens {
                        lines.push("SUPA G00 Z0. D0".into());
                        lines.push(format!("T{pk} M06 ; {}", comment(tn)));
                        lines.push("D1".into());
                        h_active = true;
                    } else {
                        if h_active {
                            lines.push("G49".into());
                            h_active = false;
                        }
                        lines.push("G91 G28 Z0.".into());
                        lines.push("G90".into());
                        lines.push(format!("T{pk:02} M06 ({})", comment(tn)));
                        lines.push(wo.clone());
                    }
                    modal.reset();
                }
                "spindle" => {
                    let rpm = mv.spindle_rpm.unwrap_or(6000.0).round() as i64;
                    let m = if mv.spindle_dir.as_deref() == Some("ccw") { "M04" } else { "M03" };
                    lines.push(format!("S{rpm} {m}"));
                }
                "coolant" => {
                    lines.push(if mv.coolant.as_deref() == Some("off") { "M09".into() } else { "M08".into() });
                }
                "work_plane_on" => {
                    let wname = mv.meta["name"].as_str().unwrap_or("PLANE");
                    let ox = mv.meta["origin"][0].as_f64().unwrap_or(0.0);
                    let oy = mv.meta["origin"][1].as_f64().unwrap_or(0.0);
                    let oz = mv.meta["origin"][2].as_f64().unwrap_or(0.0);
                    let a = mv.meta["tilt_a_deg"].as_f64().unwrap_or(0.0);
                    let b = mv.meta["tilt_b_deg"].as_f64().unwrap_or(0.0);
                    let c = mv.meta["rotate_c_deg"].as_f64().unwrap_or(0.0);

                    if is_siemens {
                        lines.push("SUPA G00 Z0.".into());
                        lines.push(format!(
                            "; WORK PLANE {} A={} B={} C={}",
                            comment(wname),
                            fmt_num(a),
                            fmt_num(b),
                            fmt_num(c)
                        ));
                        lines.push(format!(
                            "CYCLE800(1,\"\",0,57,{},{},{},{},{},{},0,0,0,1)",
                            fmt_num(ox),
                            fmt_num(oy),
                            fmt_num(oz),
                            fmt_num(c),
                            fmt_num(b),
                            fmt_num(a)
                        ));
                    } else {
                        lines.push("G91 G28 Z0.".into());
                        lines.push("G90".into());
                        lines.push("M11 (UNCLAMP ROTARY BRAKES)".into());
                        lines.push(format!(
                            "(WORK PLANE: {} A={} B={} C={})",
                            comment(wname),
                            fmt_num(a),
                            fmt_num(b),
                            fmt_num(c)
                        ));
                        lines.push(format!(
                            "G68.2 X{} Y{} Z{} I{} J{} K{}",
                            fmt_num(ox),
                            fmt_num(oy),
                            fmt_num(oz),
                            fmt_num(c),
                            fmt_num(b),
                            fmt_num(a)
                        ));
                        lines.push("G53.1 (ALIGN TOOL AXIS TO WORK PLANE)".into());
                        lines.push("M10 (CLAMP ROTARY BRAKES)".into());
                    }
                    twp_active = true;
                    modal.reset();
                }
                "work_plane_off" => {
                    if twp_active {
                        if is_siemens {
                            lines.push("SUPA G00 Z0.".into());
                            lines.push("CYCLE800()".into());
                        } else {
                            lines.push("G91 G28 Z0.".into());
                            lines.push("G90".into());
                            lines.push("M11".into());
                            lines.push("G69 (CANCEL TILTED WORK PLANE)".into());
                            lines.push("G00 A0. B0. C0.".into());
                            lines.push("M10".into());
                        }
                        twp_active = false;
                        modal.reset();
                    }
                }
                "rtcp_on" => {
                    if is_siemens {
                        lines.push("SUPA G00 Z0.".into());
                        lines.push("TRAORI(1) ; ENABLE 5-AXIS RTCP".into());
                    } else {
                        lines.push("G91 G28 Z0.".into());
                        lines.push("G90".into());
                        lines.push("M11 (UNCLAMP ROTARY FOR SIMULTANEOUS 5-AXIS)".into());
                        lines.push(format!("G43.4 H{active_pocket:02} (ENABLE 5-AXIS RTCP)"));
                        h_active = true;
                    }
                    rtcp_active = true;
                    if mv.meta["feed_mode"].as_str() == Some("inverse_time") {
                        lines.push("G93 (INVERSE-TIME FEED)".into());
                        g93_active = true;
                    }
                    modal.reset();
                }
                "rtcp_off" => {
                    if g93_active {
                        lines.push("G94 (RESTORE MM/MIN FEED)".into());
                        g93_active = false;
                    }
                    if rtcp_active {
                        if is_siemens {
                            lines.push("TRAFOOF ; CANCEL 5-AXIS RTCP".into());
                            lines.push("SUPA G00 Z0.".into());
                        } else {
                            lines.push("G49 (CANCEL 5-AXIS RTCP)".into());
                            lines.push("G91 G28 Z0.".into());
                            lines.push("G90".into());
                            lines.push("G00 A0. B0. C0.".into());
                            lines.push("M10 (CLAMP ROTARY BRAKES)".into());
                            h_active = false;
                        }
                        rtcp_active = false;
                    }
                    modal.reset();
                }
                "rapid" => {
                    let (px, py, pz) = if rtcp_active {
                        (mv.x, mv.y, mv.z)
                    } else {
                        (
                            mv.meta["local_x"].as_f64().or(mv.x),
                            mv.meta["local_y"].as_f64().or(mv.y),
                            mv.meta["local_z"].as_f64().or(mv.z),
                        )
                    };
                    if !is_siemens && !h_active && !rtcp_active {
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
                    let fa = if rtcp_active {
                        mv.a.filter(|&a| a.abs() > 1e-4 || mv.b.map_or(true, |b| b.abs() <= 1e-4) || modal.a.is_some())
                            .map(fmt_num)
                    } else {
                        None
                    };
                    let fb = if rtcp_active {
                        mv.b.filter(|&b| b.abs() > 1e-4 || modal.b.is_some())
                            .map(fmt_num)
                    } else {
                        None
                    };
                    let fc = if rtcp_active { mv.c.map(fmt_num) } else { None };

                    let mut axis_words: Vec<String> = Vec::new();
                    if let Some(ref s) = fx {
                        if modal.x.as_deref() != Some(s.as_str()) { axis_words.push(format!("X{s}")); }
                    }
                    if let Some(ref s) = fy {
                        if modal.y.as_deref() != Some(s.as_str()) { axis_words.push(format!("Y{s}")); }
                    }
                    if let Some(ref s) = fz {
                        if modal.z.as_deref() != Some(s.as_str()) { axis_words.push(format!("Z{s}")); }
                    }
                    if let Some(ref s) = fa {
                        if modal.a.as_deref() != Some(s.as_str()) { axis_words.push(format!("A{s}")); }
                    }
                    if let Some(ref s) = fb {
                        if modal.b.as_deref() != Some(s.as_str()) { axis_words.push(format!("B{s}")); }
                    }
                    if let Some(ref s) = fc {
                        if modal.c.as_deref() != Some(s.as_str()) { axis_words.push(format!("C{s}")); }
                    }
                    if !axis_words.is_empty() {
                        let mut w: Vec<String> = Vec::new();
                        if modal.g_mode != Some(0) {
                            w.push("G00".to_string());
                            modal.g_mode = Some(0);
                        }
                        w.extend(axis_words);
                        if let Some(s) = fx { modal.x = Some(s); }
                        if let Some(s) = fy { modal.y = Some(s); }
                        if let Some(s) = fz { modal.z = Some(s); }
                        if let Some(s) = fa { modal.a = Some(s); }
                        if let Some(s) = fb { modal.b = Some(s); }
                        if let Some(s) = fc { modal.c = Some(s); }
                        lines.push(w.join(" "));
                    }
                }
                "linear" => {
                    let (px, py, pz) = if rtcp_active {
                        (mv.x, mv.y, mv.z)
                    } else {
                        (
                            mv.meta["local_x"].as_f64().or(mv.x),
                            mv.meta["local_y"].as_f64().or(mv.y),
                            mv.meta["local_z"].as_f64().or(mv.z),
                        )
                    };
                    let fx = px.map(fmt_num);
                    let fy = py.map(fmt_num);
                    let fz = pz.map(fmt_num);
                    let fa = if rtcp_active {
                        mv.a.filter(|&a| a.abs() > 1e-4 || mv.b.map_or(true, |b| b.abs() <= 1e-4) || modal.a.is_some())
                            .map(fmt_num)
                    } else {
                        None
                    };
                    let fb = if rtcp_active {
                        mv.b.filter(|&b| b.abs() > 1e-4 || modal.b.is_some())
                            .map(fmt_num)
                    } else {
                        None
                    };
                    let fc = if rtcp_active { mv.c.map(fmt_num) } else { None };

                    let mut axis_words: Vec<String> = Vec::new();
                    if let Some(ref s) = fx {
                        if modal.x.as_deref() != Some(s.as_str()) { axis_words.push(format!("X{s}")); }
                    }
                    if let Some(ref s) = fy {
                        if modal.y.as_deref() != Some(s.as_str()) { axis_words.push(format!("Y{s}")); }
                    }
                    if let Some(ref s) = fz {
                        if modal.z.as_deref() != Some(s.as_str()) { axis_words.push(format!("Z{s}")); }
                    }
                    if let Some(ref s) = fa {
                        if modal.a.as_deref() != Some(s.as_str()) { axis_words.push(format!("A{s}")); }
                    }
                    if let Some(ref s) = fb {
                        if modal.b.as_deref() != Some(s.as_str()) { axis_words.push(format!("B{s}")); }
                    }
                    if let Some(ref s) = fc {
                        if modal.c.as_deref() != Some(s.as_str()) { axis_words.push(format!("C{s}")); }
                    }
                    if !axis_words.is_empty() {
                        let mut w: Vec<String> = Vec::new();
                        if modal.g_mode != Some(1) {
                            w.push("G01".to_string());
                            modal.g_mode = Some(1);
                        }
                        w.extend(axis_words);
                        if g93_active {
                            // G93 inverse-time feed is strictly non-modal: ALWAYS emit explicit F!
                            if let Some(frn) = mv.meta["frn"].as_f64() {
                                w.push(format!("F{}", fmt_num(frn)));
                            } else if let Some(f) = mv.feed {
                                w.push(format!("F{}", fmt_num(f)));
                            }
                            modal.f = None;
                        } else if let Some(f) = mv.feed {
                            let fs = fmt_num(f);
                            if modal.f.as_deref() != Some(fs.as_str()) {
                                w.push(format!("F{fs}"));
                                modal.f = Some(fs);
                            }
                        }
                        if let Some(s) = fx { modal.x = Some(s); }
                        if let Some(s) = fy { modal.y = Some(s); }
                        if let Some(s) = fz { modal.z = Some(s); }
                        if let Some(s) = fa { modal.a = Some(s); }
                        if let Some(s) = fb { modal.b = Some(s); }
                        if let Some(s) = fc { modal.c = Some(s); }
                        lines.push(w.join(" "));
                    }
                }
                "arc_cw" | "arc_ccw" => {
                    let code_num = if mv.kind == "arc_cw" { 2u8 } else { 3u8 };
                    let g = if code_num == 2 { "G02" } else { "G03" };
                    let px = mv.meta["local_x"].as_f64().or(mv.x);
                    let py = mv.meta["local_y"].as_f64().or(mv.y);
                    let pz = mv.meta["local_z"].as_f64().or(mv.z);
                    let ii = mv.meta["local_i"].as_f64().or(mv.i);
                    let jj = mv.meta["local_j"].as_f64().or(mv.j);
                    let fx = px.map(fmt_num);
                    let fy = py.map(fmt_num);
                    let fz = pz.map(fmt_num);
                    let x_changed = fx.as_ref().is_some_and(|s| modal.x.as_deref() != Some(s.as_str()));
                    let y_changed = fy.as_ref().is_some_and(|s| modal.y.as_deref() != Some(s.as_str()));
                    let z_changed = fz.as_ref().is_some_and(|s| modal.z.as_deref() != Some(s.as_str()));
                    let force_xy = !x_changed && !y_changed && !z_changed;
                    let mut w = vec![g.to_string()];
                    if let Some(s) = fx {
                        if x_changed || force_xy { w.push(format!("X{s}")); }
                        modal.x = Some(s);
                    }
                    if let Some(s) = fy {
                        if y_changed || force_xy { w.push(format!("Y{s}")); }
                        modal.y = Some(s);
                    }
                    if let Some(s) = fz {
                        if z_changed { w.push(format!("Z{s}")); }
                        modal.z = Some(s);
                    }
                    if let Some(i) = ii { w.push(format!("I{}", fmt_num(i))); }
                    if let Some(j) = jj { w.push(format!("J{}", fmt_num(j))); }
                    if g93_active {
                        if let Some(frn) = mv.meta["frn"].as_f64() {
                            w.push(format!("F{}", fmt_num(frn)));
                        } else if let Some(f) = mv.feed {
                            w.push(format!("F{}", fmt_num(f)));
                        }
                        modal.f = None;
                    } else if let Some(f) = mv.feed {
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
                    let px = mv.meta["local_x"].as_f64().or(mv.x).unwrap_or(0.0);
                    let py = mv.meta["local_y"].as_f64().or(mv.y).unwrap_or(0.0);
                    let pz = mv.meta["local_z"].as_f64().or(mv.z).unwrap_or(-10.0);
                    let r_pl = mv.meta["r_plane_mm"].as_f64().unwrap_or(2.0);
                    if !is_siemens && !h_active {
                        lines.push(format!("G00 X{} Y{}", fmt_num(px), fmt_num(py)));
                        lines.push(format!("G43 H{active_pocket:02} Z{}", fmt_num(r_pl + 10.0)));
                        h_active = true;
                    }
                    let feed = mv.feed.unwrap_or(300.0);
                    match mv.kind.as_str() {
                        "cycle_drill" => {
                            lines.push(format!(
                                "G99 G81 X{} Y{} Z{} R{} F{}",
                                fmt_num(px),
                                fmt_num(py),
                                fmt_num(pz),
                                fmt_num(r_pl),
                                fmt_num(feed)
                            ));
                        }
                        "cycle_peck" => {
                            let q = mv.meta["peck_mm"].as_f64().unwrap_or(3.0);
                            lines.push(format!(
                                "G99 G83 X{} Y{} Z{} R{} Q{} F{}",
                                fmt_num(px),
                                fmt_num(py),
                                fmt_num(pz),
                                fmt_num(r_pl),
                                fmt_num(q),
                                fmt_num(feed)
                            ));
                        }
                        "cycle_tap" => {
                            if !is_siemens {
                                let rpm = mv.meta["rpm"].as_f64().unwrap_or(600.0).round() as i64;
                                lines.push(format!("M29 S{rpm}"));
                            }
                            lines.push(format!(
                                "G99 G84 X{} Y{} Z{} R{} F{}",
                                fmt_num(px),
                                fmt_num(py),
                                fmt_num(pz),
                                fmt_num(r_pl),
                                fmt_num(feed)
                            ));
                        }
                        _ => {}
                    }
                    canned_active = true;
                    modal.reset();
                }
                _ => {}
            }
        }

        if canned_active {
            lines.push("G80".into());
        }
        if g93_active {
            lines.push("G94".into());
        }
        if rtcp_active {
            lines.push(if is_siemens { "TRAFOOF".into() } else { "G49".into() });
        }
        if twp_active {
            lines.push(if is_siemens { "CYCLE800()".into() } else { "G69".into() });
        }

        flush_trace(
            &mut entries,
            &lines,
            &mut cur_step_idx,
            &mut cur_step_title,
            &mut cur_step_src_line,
            &mut cur_step_start_line,
            &mut cur_step_tools,
        );

        lines.push("M09".into());
        lines.push("M05".into());
        if is_siemens {
            lines.push("SUPA G00 Z0. D0".into());
            lines.push("M30".into());
        } else {
            if h_active {
                lines.push("G49".into());
            }
            lines.push("G91 G28 Z0.".into());
            lines.push("G90".into());
            lines.push("M30".into());
            lines.push("%".into());
        }

        out_files.insert(format!("setup_{}", setup.index), lines.join("\n"));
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
