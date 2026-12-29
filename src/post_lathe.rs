//! 2-Axis CNC Lathe post-processor + exact step-to-G-code SourceMap.
//!
//! Supported dialects:
//! - `SyntecTurn` / `FanucIso`: Legacy golden-locked ISO RS274D (`G21 G40 G99 G18`, `Txxoo`,
//!   `G50`/`G96`/`G97`, 2-line `G74 R1.` / `G74 Z.. Q<microns>`, `G84`/`G80`, `G92`, `M30`).
//! - `HaasNgc`: Native Haas NGC Lathe (`O00001`, `G21 G18 G40 G80 G99`, `Txxoo`, `G50`/`G96`/`G97`,
//!   1-line `G74 Z.. K<mm> F..`, `M88`/`M89` HPC spindle-interlock, `G53` safe index, NO `G187`).
//! - `Siemens840d`: Native Siemens SINUMERIK 828D / 840D sl / ONE Turning (`%_N_..._MPF`,
//!   `;` comments only, `G18 G40 G90 G71 G95 DIAMON`, `T.. D1`, `G96 S.. M3 LIMS=..`,
//!   `CR=` arcs, explicit peck drilling, `G33` threading, `MCALL CYCLE84`, `SUPA` safe retract).

use std::collections::{BTreeMap, HashMap};

use crate::gcode_sanitize::{
    sanitize_comment_body, sanitize_lines_in_place, truncate_comment_body, wrap_comment_lines,
};
use crate::machines::{ControllerDialect, MachineProfile};
use crate::motion::{
    tooling_map_from_pockets, LathePostOptions, MotionPlan, Move, SourceMap, ThreadCycleMode,
    ToolSlot, ToolingMap, TraceEntry,
};

/// Controlled feed-per-rev used for sub-front-face flank-infeed Z shifts between threading passes.
const THREAD_Z_SHIFT_FEED_MM_REV: f64 = 0.5;

/// Emit a flank-infeed axial Z-shift between threading passes.
/// When the target Z lies behind the raw bar front face (`zp < front_z`), use controlled linear
/// feed (`G01`) rather than rapid (`G00`) so the tool never performs an axial rapid plunge inside
/// the raw stock OD envelope (Issue #34 / Lean 4 `RAPID_PLUNGE_INTO_UNCUT_STOCK`).
fn emit_thread_z_shift(lines: &mut Vec<String>, zp: f64, front_z: f64) {
    if zp < front_z - 1e-6 {
        lines.push(format!(
            "G01 Z{} F{}",
            fmt_num(zp),
            fmt_num(THREAD_Z_SHIFT_FEED_MM_REV)
        ));
    } else {
        lines.push(format!("G00 Z{}", fmt_num(zp)));
    }
}

fn fmt_num(v: f64) -> String {
    let raw = format!("{v:.3}");
    let trimmed = raw.trim_end_matches('0');
    let mut out: String = if trimmed.is_empty() || trimmed == "0." || trimmed == "-0." {
        "0.".into()
    } else {
        trimmed.to_string()
    };
    if !out.contains('.') {
        out.push('.');
    }
    out
}

fn comment(text: &str) -> String {
    let clean = sanitize_comment_body(text, ControllerDialect::SyntecTurn);
    if clean.is_empty() {
        "CLEARNC".into()
    } else {
        truncate_comment_body(&clean, 56)
    }
}

fn ref_comment(text: &str) -> String {
    let clean = sanitize_comment_body(text, ControllerDialect::SyntecTurn);
    if clean.is_empty() {
        "CLEARNC".into()
    } else {
        truncate_comment_body(&clean, 70)
    }
}

fn emit_referencing_summary(
    lines: &mut Vec<String>,
    setup: &crate::motion::SetupMotion,
    slot_map: &HashMap<String, ToolSlot>,
    dialect: ControllerDialect,
) {
    if setup.datum_comments.is_empty() {
        return;
    }
    let is_siemens = dialect == ControllerDialect::Siemens840d;
    let is_okuma = dialect == ControllerDialect::OkumaOsp;
    let push_c = |lines: &mut Vec<String>, body: &str| {
        lines.extend(wrap_comment_lines(body, dialect));
    };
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
        let slot = slot_map.get(tn).copied().unwrap_or_else(|| ToolSlot::simple(1));
        let st = slot.tool_number;
        let off = slot.h_offset();
        let tcode = if is_siemens {
            format!("T{st} D1")
        } else if is_okuma {
            format!("T{off:02}{st:02}{off:02}")
        } else {
            format!("T{st:02}{off:02}")
        };
        let ttype = mv.meta["tool_type"].as_str().unwrap_or("");
        let detail = match ttype {
            "od_turn" | "id_bore" => {
                let tip = mv.meta["eff_tip_direction"].as_i64().unwrap_or(3);
                let nr = mv.meta["nose_rad_mm"].as_f64().unwrap_or(0.0);
                if mv.meta["comp_mode"].as_str() == Some("controller") {
                    let tnrc = mv.meta["tnrc"].as_str().unwrap_or("G42");
                    format!("TIP {tip} / CTRL {tnrc}: SET R={nr:.2} T={tip}")
                } else {
                    format!("TIP {tip} / CAM G40: SET R=0")
                }
            }
            "part_off" | "od_groove" | "id_groove" | "face_groove" => {
                let re = mv.meta["ref_edge_label"].as_str().unwrap_or("FRONT EDGE");
                let bw = mv.meta["blade_width_mm"].as_f64().unwrap_or(3.0);
                format!("{re} / W={bw:.2}MM")
            }
            "twist_drill" | "center_drill" | "spot_drill" | "u_drill" | "indexable_drill" => {
                let dref = match mv.meta["depth_ref"].as_str() {
                    Some("full_dia") => "FULL DIA DEPTH",
                    Some("tip") => "TIP DEPTH",
                    _ => "STANDARD DEPTH",
                };
                format!("DRILL TIP / {dref}")
            }
            "bar_stop" => "BAR STOP".into(),
            "touch_probe" => "TOUCH PROBE".into(),
            other => {
                if other.is_empty() {
                    "TOOL".into()
                } else {
                    other.to_ascii_uppercase()
                }
            }
        };
        push_c(lines, &format!("REF {tcode} {}: {detail}", tn.to_ascii_uppercase()));
    }
}

fn siemens_prog_ident(name: &str) -> String {
    let mut out = String::new();
    let mut prev_underscore = false;
    for ch in name.to_ascii_uppercase().chars() {
        if ch.is_ascii_alphanumeric() {
            out.push(ch);
            prev_underscore = false;
        } else if !prev_underscore && !out.is_empty() {
            out.push('_');
            prev_underscore = true;
        }
        if out.len() >= 24 {
            break;
        }
    }
    let trimmed = out.trim_matches('_');
    if trimmed.is_empty() { "CLEARNC".into() } else { trimmed.to_string() }
}

fn is_hpc_coolant(c: &str) -> bool {
    matches!(
        c.to_ascii_lowercase().as_str(),
        "through_spindle" | "tsc" | "hpc" | "high_pressure"
    )
}

fn fmt_lathe_prove_banner(siemens: bool) -> String {
    const BANNER: &str =
        "=== FIRST-ARTICLE PROVING MODE: M01 ACTIVE, CHECK DTG BEFORE APPROACH ===";
    if siemens {
        format!("; {BANNER}")
    } else {
        format!("({BANNER})")
    }
}

fn fmt_lathe_prove_approach_comment(siemens: bool, dia: Option<f64>, z: Option<f64>) -> String {
    let mut coords = Vec::new();
    if let Some(d) = dia {
        coords.push(format!("X{}", fmt_num(d)));
    }
    if let Some(zv) = z {
        coords.push(format!("Z{}", fmt_num(zv)));
    }
    let target = if coords.is_empty() {
        "PART".to_string()
    } else {
        coords.join(" ")
    };
    let msg = format!(
        "PROVE CHECK: APPROACH TO {target} - VERIFY DTG & RAPID OVERRIDE 25%"
    );
    if siemens {
        format!("; {msg}")
    } else {
        format!("({msg})")
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum LatheDialectKind {
    Iso,
    Haas,
    Siemens,
    Okuma,
}

struct LatheSafeRestartCtx {
    enabled: bool,
    prove_mode: bool,
    next_n: u32,
    pending_stage_boundary: bool,
    has_active_tool: bool,
    need_prove_approach: bool,
    safe_index: Option<(f64, f64)>,
    max_rpm: i64,
    work_offset: String,
    g52_z: Option<f64>,
}

impl LatheSafeRestartCtx {
    fn for_setup(
        setup: &crate::motion::SetupMotion,
        machine: &MachineProfile,
        opts: &LathePostOptions,
        stage_boundary: bool,
    ) -> Self {
        let mut safe_index = None;
        for (idx, mv) in setup.moves.iter().enumerate() {
            if mv.kind == "tool_change" {
                if let Some(prev) = setup.moves[..idx]
                    .iter()
                    .rev()
                    .find(|m| m.kind == "rapid" && m.dia.is_some() && m.z.is_some())
                {
                    safe_index = Some((prev.dia.unwrap(), prev.z.unwrap()));
                    break;
                }
            }
        }
        if safe_index.is_none() {
            safe_index = setup
                .moves
                .iter()
                .find(|m| m.kind == "rapid" && m.dia.is_some() && m.z.is_some())
                .map(|m| (m.dia.unwrap(), m.z.unwrap()));
        }
        let mach_max = machine.kinematics.max_spindle_rpm.max(1) as f64;
        let max_rpm = setup
            .moves
            .iter()
            .filter_map(|m| m.max_rpm)
            .fold(None::<f64>, |acc, v| Some(acc.map_or(v, |a| a.max(v))))
            .unwrap_or(mach_max)
            .min(mach_max)
            .max(1.0)
            .round() as i64;
        let wo = if setup.work_offset.trim().is_empty() {
            "G54".to_string()
        } else {
            setup.work_offset.clone()
        };
        let g52_z = setup.g52_shift.and_then(|[_, _, sz]| {
            if sz.abs() > 1e-6 {
                Some(sz)
            } else {
                None
            }
        });
        Self {
            enabled: opts.safe_restart || opts.prove_mode,
            prove_mode: opts.prove_mode,
            next_n: 100,
            pending_stage_boundary: stage_boundary,
            has_active_tool: false,
            need_prove_approach: false,
            safe_index,
            max_rpm,
            work_offset: wo,
            g52_z,
        }
    }

    fn emit_header(
        &mut self,
        lines: &mut Vec<String>,
        dialect: LatheDialectKind,
        mv: &Move,
        slot: ToolSlot,
        tn: &str,
        use_g28_home: bool,
    ) {
        let n = self.next_n;
        self.next_n += 100;
        let stage_tag = if self.pending_stage_boundary {
            "STAGE BOUNDARY - "
        } else {
            ""
        };
        self.pending_stage_boundary = false;
        let st = slot.tool_number;
        let off = slot.h_offset();
        let step_lbl_raw = if mv.step_index > 0 {
            format!("STEP {} {}", mv.step_index, comment(&mv.step_title))
        } else if !mv.step_title.trim().is_empty() {
            comment(&mv.step_title)
        } else {
            "RESUME".to_string()
        };
        let step_lbl: String = if step_lbl_raw.len() > 44 {
            step_lbl_raw[..44].trim_end().to_string()
        } else {
            step_lbl_raw
        };
        let tool_lbl = match dialect {
            LatheDialectKind::Siemens => format!("T{st} {}", comment(tn)),
            LatheDialectKind::Okuma => format!("T{off:02}{st:02}{off:02} {}", comment(tn)),
            LatheDialectKind::Iso | LatheDialectKind::Haas => {
                format!("T{st:02}{off:02} {}", comment(tn))
            }
        };
        let banner = format!("SAFE RESTART N{n} - {stage_tag}{step_lbl} - TOOL {tool_lbl}");
        if dialect == LatheDialectKind::Siemens {
            lines.push(format!("; {}", ref_comment(&banner)));
        } else {
            lines.push(format!("({})", ref_comment(&banner)));
        }

        match dialect {
            LatheDialectKind::Iso => {
                lines.push(format!("N{n} G18 G21 G40 G80 G97 G99 {}", self.work_offset));
                if let Some(sz) = self.g52_z {
                    lines.push(format!("G52 Z{sz:.3}"));
                }
                lines.push(format!("G50 S{}", self.max_rpm));
                lines.push("M05".into());
                if use_g28_home {
                    lines.push("G28 U0.".into());
                    lines.push("G28 W0.".into());
                } else if let Some((sd, sz)) = self.safe_index {
                    lines.push(format!("G00 X{} Z{}", fmt_num(sd), fmt_num(sz)));
                }
                lines.push(format!("M01 (OPTIONAL STOP - SAFE RESTART N{n})"));
            }
            LatheDialectKind::Haas => {
                lines.push(format!("N{n} G18 G21 G40 G80 G97 G99 {}", self.work_offset));
                if let Some(sz) = self.g52_z {
                    lines.push(format!("G52 Z{sz:.3}"));
                }
                lines.push(format!("G50 S{}", self.max_rpm));
                lines.push("M05".into());
                lines.push("G53 G00 X0.".into());
                lines.push("G53 G00 Z0.".into());
                lines.push(format!("M01 (OPTIONAL STOP - SAFE RESTART N{n})"));
            }
            LatheDialectKind::Siemens => {
                lines.push(format!("N{n} G18 G40 G90 G71 G95 G97 DIAMON"));
                lines.push(self.work_offset.clone());
                if let Some(sz) = self.g52_z {
                    lines.push(format!("TRANS Z{sz:.3}"));
                }
                lines.push(format!("LIMS={}", self.max_rpm));
                lines.push("M05".into());
                lines.push("SUPA G00 X300. Z300. D0".into());
                lines.push(format!("M01 ; OPTIONAL STOP - SAFE RESTART N{n}"));
            }
            LatheDialectKind::Okuma => {
                lines.push(format!("N{n} G18 G40 G90 G95 G97 G140"));
                lines.push(format!("G50 S{}", self.max_rpm));
                lines.push("M05".into());
                if let Some((sd, sz)) = self.safe_index {
                    lines.push(format!("G00 X{} Z{}", fmt_num(sd), fmt_num(sz)));
                }
                lines.push(format!("M01 (OPTIONAL STOP - SAFE RESTART N{n})"));
            }
        }
    }

    fn maybe_emit_prove_approach(
        &mut self,
        lines: &mut Vec<String>,
        mv: &Move,
        siemens: bool,
    ) {
        if self.prove_mode && self.need_prove_approach {
            lines.push(fmt_lathe_prove_approach_comment(siemens, mv.dia, mv.z));
            self.need_prove_approach = false;
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Default)]
enum LatheFeedMode {
    #[default]
    PerRev,
    PerMin,
}

/// ISO modal state tracker per lathe setup.
#[derive(Default)]
struct LatheModalState {
    g_mode: Option<u8>,
    x: Option<String>,
    z: Option<String>,
    f: Option<String>,
    feed_mode: LatheFeedMode,
}

impl LatheModalState {
    fn reset(&mut self) {
        let fm = self.feed_mode;
        *self = Self::default();
        self.feed_mode = fm;
    }

    fn ensure_feed_mode(
        &mut self,
        lines: &mut Vec<String>,
        desired: Option<&str>,
        per_min_code: &str,
        per_rev_code: &str,
    ) {
        let target = match desired {
            Some("mm_min") => LatheFeedMode::PerMin,
            Some("mm_rev") => LatheFeedMode::PerRev,
            _ => return,
        };
        if self.feed_mode != target {
            lines.push(match target {
                LatheFeedMode::PerMin => per_min_code.to_string(),
                LatheFeedMode::PerRev => per_rev_code.to_string(),
            });
            self.feed_mode = target;
            self.f = None;
        }
    }

    fn restore_per_rev(&mut self, lines: &mut Vec<String>, per_rev_code: &str) {
        if self.feed_mode != LatheFeedMode::PerRev {
            lines.push(per_rev_code.to_string());
            self.feed_mode = LatheFeedMode::PerRev;
            self.f = None;
        }
    }
}

#[derive(Clone, Copy)]
enum HaasSpindleCmd {
    Css { vc: i64, max_rpm: i64, ccw: bool },
    Rpm { rpm: i64, ccw: bool },
}

#[derive(Default)]
struct HaasLatheState {
    tsc_active: bool,
    flood_active: bool,
    spindle_running: bool,
    needs_spindle_restart: bool,
    last_spindle: Option<HaasSpindleCmd>,
    skip_next_coolant: bool,
}

impl HaasLatheState {
    fn emit_spindle_start(&mut self, lines: &mut Vec<String>, cmd: HaasSpindleCmd) {
        match cmd {
            HaasSpindleCmd::Css { vc, max_rpm, ccw } => {
                let m_dir = if ccw { "M04" } else { "M03" };
                lines.push(format!("G50 S{max_rpm}"));
                lines.push(format!("G96 S{vc} {m_dir}"));
            }
            HaasSpindleCmd::Rpm { rpm, ccw } => {
                let m_dir = if ccw { "M04" } else { "M03" };
                lines.push(format!("G97 S{rpm} {m_dir}"));
            }
        }
        self.spindle_running = true;
        self.needs_spindle_restart = false;
        self.last_spindle = Some(cmd);
    }

    fn ensure_spindle_before_cut(&mut self, lines: &mut Vec<String>) {
        if self.needs_spindle_restart && !self.spindle_running {
            if let Some(cmd) = self.last_spindle {
                self.emit_spindle_start(lines, cmd);
            }
        }
    }
}

struct SiemensLatheState {
    cur_dia: Option<f64>,
    cur_z: Option<f64>,
    last_rpm: f64,
}

impl Default for SiemensLatheState {
    fn default() -> Self {
        Self {
            cur_dia: None,
            cur_z: None,
            last_rpm: 500.0,
        }
    }
}

pub fn post_lathe(
    plan: &MotionPlan,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    program_number: u32,
) -> Result<(String, SourceMap), String> {
    let tmap = tooling_map.map(tooling_map_from_pockets);
    post_lathe_with_options(
        plan,
        controller,
        tmap.as_ref(),
        program_number,
        &LathePostOptions::default(),
    )
}

fn build_station_map(
    plan: &MotionPlan,
    tooling_map: Option<&ToolingMap>,
) -> HashMap<String, ToolSlot> {
    plan.resolve_tool_slot_map(tooling_map)
}

/// Production v2 lathe post-processor emitting a single combined NC program (with `M00` chuck-flip
/// handoff between Op 1 and Op 2 setups) routed through the 4-layer machine registry.
pub fn post_lathe_with_options(
    plan: &MotionPlan,
    controller: &str,
    tooling_map: Option<&ToolingMap>,
    program_number: u32,
    opts: &LathePostOptions,
) -> Result<(String, SourceMap), String> {
    let machine = crate::machines::resolve_machine_for_flavor(controller, "lathe")?;
    let slot_map = build_station_map(plan, tooling_map);

    match machine.dialect {
        ControllerDialect::HaasNgc => {
            post_lathe_haas(plan, controller, &machine, &slot_map, program_number, opts)
        }
        ControllerDialect::Siemens840d => {
            post_lathe_siemens(plan, controller, &machine, &slot_map, opts)
        }
        ControllerDialect::OkumaOsp => {
            post_lathe_okuma(plan, controller, &machine, &slot_map, opts)
        }
        _ => post_lathe_iso(plan, controller, &machine, &slot_map, program_number, opts),
    }
}

/// Production v2 lathe post-processor emitting one standalone NC file per setup (`setup_1`, `setup_2`, ...).
pub fn post_lathe_setups(
    plan: &MotionPlan,
    controller: &str,
    tooling_map: Option<&ToolingMap>,
    program_number: u32,
    opts: &LathePostOptions,
) -> Result<(BTreeMap<String, String>, SourceMap), String> {
    let machine = crate::machines::resolve_machine_for_flavor(controller, "lathe")?;
    let slot_map = build_station_map(plan, tooling_map);
    let mut setup_nc = BTreeMap::new();
    let mut entries = Vec::new();

    if matches!(
        machine.dialect,
        ControllerDialect::HaasNgc | ControllerDialect::Siemens840d | ControllerDialect::OkumaOsp
    ) {
        for setup in &plan.setups {
            let single = MotionPlan {
                program_name: format!("{} S{}", plan.program_name, setup.index),
                flavor: plan.flavor.clone(),
                material: plan.material.clone(),
                tools_used: plan.tools_used.clone(),
                tools_declared: plan.tools_declared.clone(),
                tool_declared_slots: plan.tool_declared_slots.clone(),
                setups: vec![setup.clone()],
            };
            let (nc, smap) = post_lathe_with_options(
                &single,
                controller,
                tooling_map,
                program_number + (setup.index as u32) - 1,
                opts,
            )?;
            setup_nc.insert(format!("setup_{}", setup.index), nc);
            entries.extend(smap.entries);
        }
        return Ok((
            setup_nc,
            SourceMap {
                program_name: plan.program_name.clone(),
                controller: controller.into(),
                entries,
            },
        ));
    }

    for setup in &plan.setups {
        let any_nose_comp = setup
            .moves
            .iter()
            .any(|m| m.kind == "tool_change" && m.meta["nose_comp"].as_bool() == Some(true));
        let mut lines: Vec<String> = Vec::new();
        lines.push("%".into());
        lines.push(format!(
            "O{:04} ({} S{})",
            program_number + (setup.index as u32) - 1,
            comment(&plan.program_name),
            setup.index
        ));
        lines.push(format!("(GENERATED BY CLEARNC V1 - CONTROLLER: {})", machine.header_label()));
        if opts.prove_mode {
            lines.push(fmt_lathe_prove_banner(false));
        }
        for hook in &machine.hooks.program_header_lines {
            lines.push(hook.clone());
        }
        if any_nose_comp {
            lines.push("(G40 PATH = IMAGINARY TOOL TIP WITH NOSE RADIUS COMPENSATION)".into());
        }
        lines.push(format!("(SETUP {}: {})", setup.index, comment(&setup.title)));
        if setup.flipped {
            lines.push("(SECOND SETUP - FLIP WORKPIECE IN CHUCK)".into());
        }
        lines.push("G21 G40 G99 G18".into());
        lines.push(setup.work_offset.clone());
        emit_referencing_summary(&mut lines, setup, &slot_map, machine.dialect);
        if let Some([_, _, sz]) = setup.g52_shift {
            if sz.abs() > 1e-6 {
                lines.push(format!("G52 Z{sz:.3} (REMAINING STOCK WORK SHIFT)"));
            }
        }

        let mut cur_step: Option<(usize, String, usize, usize, Vec<String>)> = None;
        let mut modal = LatheModalState::default();
        let mut sr_ctx = LatheSafeRestartCtx::for_setup(setup, &machine, opts, false);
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
            if let Some(auto_note) = mv.meta["auto_params_summary"].as_str() {
                let body = auto_note.strip_prefix("AUTO: ").unwrap_or(auto_note).replace('%', "PCT");
                lines.push(format!("(AUTO: {})", comment(&body)));
            }
            emit_lathe_move_iso(&mut lines, mv, &slot_map, &mut modal, &machine, opts, &mut sr_ctx);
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
        if let Some([_, _, sz]) = setup.g52_shift {
            if sz.abs() > 1e-6 {
                lines.push("G52 Z0.".into());
            }
        }
        modal.restore_per_rev(&mut lines, "G99");
        if opts.use_g28_home {
            lines.push("G28 U0.".into());
            lines.push("G28 W0.".into());
        }
        lines.push("M30".into());
        lines.push("%".into());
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

/// Legacy golden-locked Syntec 22TA & Fanuc ISO lathe post-processor.
/// The line written before every lathe setup after the first: an `M00` (or the `M01` / no stop
/// the setup asked for with `pause:`) that tells the operator what to do with the part.
/// Every controller gets one; a re-chucked part must never run on without a stop.
fn inter_setup_stop(setup: &crate::motion::SetupMotion, semicolon_comments: bool) -> String {
    let action = if setup.g52_shift.is_some() {
        "CONTINUE ON REMAINING STOCK"
    } else if setup.flipped {
        "FLIP WORKPIECE"
    } else {
        "RELOAD WORKPIECE"
    };
    let text = format!("{action} FOR SETUP {}: {}", setup.index, comment(&setup.title));
    let (stop, text) = match setup.setup_pause.as_deref() {
        Some("none") => ("", text),
        Some("m01") => ("M01 ", format!("OPTIONAL STOP - {text}")),
        _ => ("M00 ", text),
    };
    if semicolon_comments {
        format!("{stop}; {text}")
    } else {
        format!("{stop}({text})")
    }
}

fn post_lathe_iso(
    plan: &MotionPlan,
    controller: &str,
    machine: &MachineProfile,
    slot_map: &HashMap<String, ToolSlot>,
    program_number: u32,
    opts: &LathePostOptions,
) -> Result<(String, SourceMap), String> {
    let any_nose_comp = plan.setups.iter().any(|s| {
        s.moves
            .iter()
            .any(|m| m.kind == "tool_change" && m.meta["nose_comp"].as_bool() == Some(true))
    });
    let mut lines: Vec<String> = Vec::new();
    let mut entries: Vec<TraceEntry> = Vec::new();

    lines.push("%".into());
    lines.push(format!("O{program_number:04} ({})", comment(&plan.program_name)));
    lines.push(format!("(GENERATED BY CLEARNC V1 - CONTROLLER: {})", machine.header_label()));
    if opts.prove_mode {
        lines.push(fmt_lathe_prove_banner(false));
    }
    for hook in &machine.hooks.program_header_lines {
        lines.push(hook.clone());
    }
    if any_nose_comp {
        lines.push("(G40 PATH = IMAGINARY TOOL TIP WITH NOSE RADIUS COMPENSATION)".into());
    }
    lines.push("G21 G40 G99 G18".into());

    let mut next_n = 100u32;
    for (s_pos, setup) in plan.setups.iter().enumerate() {
        lines.push(String::new());
        if s_pos > 0 {
            if opts.use_g28_home {
                lines.push("G28 U0.".into());
                lines.push("G28 W0.".into());
            }
            lines.push(inter_setup_stop(setup, false));
        }
        lines.push(format!("(SETUP {}: {})", setup.index, comment(&setup.title)));
        lines.push(setup.work_offset.clone());
        emit_referencing_summary(&mut lines, setup, slot_map, machine.dialect);
        if let Some([_, _, sz]) = setup.g52_shift {
            if sz.abs() > 1e-6 {
                lines.push(format!("G52 Z{sz:.3} (REMAINING STOCK WORK SHIFT)"));
            }
        }

        let mut cur_step: Option<(usize, String, usize, usize, Vec<String>)> = None;
        let mut modal = LatheModalState::default();
        let mut sr_ctx = LatheSafeRestartCtx::for_setup(setup, machine, opts, s_pos > 0);
        sr_ctx.next_n = next_n;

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
            if let Some(auto_note) = mv.meta["auto_params_summary"].as_str() {
                let body = auto_note.strip_prefix("AUTO: ").unwrap_or(auto_note).replace('%', "PCT");
                lines.push(format!("(AUTO: {})", comment(&body)));
            }
            emit_lathe_move_iso(&mut lines, mv, slot_map, &mut modal, machine, opts, &mut sr_ctx);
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
        if let Some([_, _, sz]) = setup.g52_shift {
            if sz.abs() > 1e-6 {
                lines.push("G52 Z0.".into());
            }
        }
        modal.restore_per_rev(&mut lines, "G99");
        next_n = sr_ctx.next_n;
    }

    if opts.use_g28_home {
        lines.push("G28 U0.".into());
        lines.push("G28 W0.".into());
    }
    lines.push("M30".into());
    lines.push("%".into());
    sanitize_lines_in_place(&mut lines, machine.dialect);

    Ok((
        format!("{}\n", lines.join("\n")),
        SourceMap {
            program_name: plan.program_name.clone(),
            controller: controller.into(),
            entries,
        },
    ))
}

/// Resolve whether a tailstock move should emit a manual `M00` operator stop vs programmable OEM M-code.
pub(crate) fn tailstock_is_manual(mv: &Move, machine: &MachineProfile) -> bool {
    match mv.meta["mode"].as_str() {
        Some("manual") => true,
        Some("auto") => false,
        _ => !machine.options.tailstock_mode.is_programmable(),
    }
}

/// Resolve programmable tailstock engage/retract M-codes for a machine profile and post options.
pub(crate) fn resolve_tailstock_mcodes<'a>(
    machine: &'a MachineProfile,
    opts: &'a LathePostOptions,
) -> (&'a str, &'a str) {
    let eng_opt = opts.tailstock_engage_code.trim();
    let engage = if !eng_opt.is_empty() && !eng_opt.eq_ignore_ascii_case("M21") {
        eng_opt
    } else {
        machine
            .options
            .tailstock_engage_mcode
            .as_deref()
            .filter(|s| !s.trim().is_empty())
            .unwrap_or("M21")
    };
    let ret_opt = opts.tailstock_retract_code.trim();
    let retract = if !ret_opt.is_empty() && !ret_opt.eq_ignore_ascii_case("M22") {
        ret_opt
    } else {
        machine
            .options
            .tailstock_retract_mcode
            .as_deref()
            .filter(|s| !s.trim().is_empty())
            .unwrap_or("M22")
    };
    (engage, retract)
}

fn emit_tailstock_move(
    lines: &mut Vec<String>,
    mv: &Move,
    machine: &MachineProfile,
    modal: &mut LatheModalState,
    opts: &LathePostOptions,
    per_rev_code: &str,
    siemens_comments: bool,
) {
    let act = mv.meta["action"].as_str().unwrap_or("retract");
    let is_engage = matches!(act, "engage" | "advance" | "in");
    if tailstock_is_manual(mv, machine) {
        modal.restore_per_rev(lines, per_rev_code);
        let msg = if is_engage {
            "OPERATOR: ADVANCE TAILSTOCK TO CENTER HOLE, CHECK PRESSURE, START"
        } else {
            "OPERATOR: RETRACT TAILSTOCK CLEAR OF WORKPIECE, CYCLE START"
        };
        if siemens_comments {
            lines.push(format!("M00 ; {msg}"));
        } else {
            lines.push(format!("M00 ({msg})"));
        }
        modal.reset();
        return;
    }

    let (engage_code, retract_code) = resolve_tailstock_mcodes(machine, opts);
    let (code, label) = if is_engage {
        (engage_code, "TAILSTOCK ENGAGE")
    } else {
        (retract_code, "TAILSTOCK RETRACT")
    };
    if siemens_comments {
        lines.push(format!("{code} ; {label}"));
    } else {
        lines.push(format!("{code} ({label})"));
    }

    if let Some(sec) = machine.options.tailstock_dwell_sec {
        if sec > 0.0 {
            if siemens_comments {
                lines.push(format!("G04 F{} ; TAILSTOCK PRESSURE DWELL", fmt_num(sec)));
            } else {
                lines.push(format!("G04 U{} (TAILSTOCK PRESSURE DWELL)", fmt_num(sec)));
            }
        }
    }
}

fn emit_lathe_move_iso(
    lines: &mut Vec<String>,
    mv: &Move,
    slot_map: &HashMap<String, ToolSlot>,
    modal: &mut LatheModalState,
    machine: &MachineProfile,
    opts: &LathePostOptions,
    sr_ctx: &mut LatheSafeRestartCtx,
) {
    let dialect = machine.dialect;
    match mv.kind.as_str() {
        "tool_change" => {
            modal.restore_per_rev(lines, "G99");
            let tn = mv.tool_name.as_deref().unwrap_or("TOOL");
            let slot = slot_map.get(tn).copied().unwrap_or_else(|| ToolSlot::simple(1));
            if sr_ctx.enabled {
                sr_ctx.emit_header(lines, LatheDialectKind::Iso, mv, slot, tn, opts.use_g28_home);
                modal.reset();
            } else if opts.use_g28_home {
                lines.push("G28 U0.".into());
                lines.push("G28 W0.".into());
            }
            let st = slot.tool_number;
            let off = slot.h_offset();
            lines.push(format!("T{st:02}{off:02} ({})", comment(tn)));
            modal.reset();
            sr_ctx.has_active_tool = true;
            if sr_ctx.prove_mode {
                sr_ctx.need_prove_approach = true;
            }
        }
        "spindle" => {
            if mv.spindle_dir.as_deref() == Some("stop") {
                lines.push("M05".into());
            } else {
                let m_dir = if mv.spindle_dir.as_deref() == Some("ccw") { "M04" } else { "M03" };
                if let Some(vc) = mv.surface_speed_m_min {
                    if let Some(mx) = mv.max_rpm {
                        lines.push(format!("G50 S{}", mx.round() as i64));
                    }
                    lines.push(format!("G96 S{} {m_dir}", vc.round() as i64));
                } else if let Some(rpm) = mv.spindle_rpm {
                    lines.push(format!("G97 S{} {m_dir}", rpm.round() as i64));
                }
            }
        }
        "coolant" => {
            lines.push(if mv.coolant.as_deref() == Some("off") { "M09".into() } else { "M08".into() });
        }
        "dwell" => {
            let secs = mv.meta["seconds"].as_f64().unwrap_or(0.5).max(0.0);
            if dialect == ControllerDialect::SyntecTurn {
                lines.push(format!("G04 P{}", (secs * 1000.0).round() as i64));
            } else {
                lines.push(format!("G04 X{}", fmt_num(secs)));
            }
        }
        "pause" | "operator_stop" => {
            modal.restore_per_rev(lines, "G99");
            let reason = mv.meta["reason"].as_str().unwrap_or("OPERATOR ACTION");
            lines.push(format!("M00 ({})", ref_comment(reason)));
            modal.reset();
            sr_ctx.pending_stage_boundary = true;
        }
        "optional_stop" => {
            modal.restore_per_rev(lines, "G99");
            let reason = mv.meta["reason"].as_str().unwrap_or("OPERATOR CHECK");
            lines.push(format!("M01 ({})", ref_comment(reason)));
            modal.reset();
        }
        "probe_datum_z" => {
            modal.restore_per_rev(lines, "G99");
            let ez = mv.meta["expected_z_mm"].as_f64().or(mv.z).unwrap_or(0.0);
            let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.5);
            let wo = mv.meta["work_offset"].as_str().unwrap_or("G54");
            let wo_num = mv.meta["wo_num"].as_u64().unwrap_or(54);
            if machine.id.to_ascii_lowercase().contains("linuxcnc") {
                let p_idx = wo_num.saturating_sub(53).clamp(1, 9);
                lines.push(format!(
                    "G38.2 Z{} F100. (PROBE Z SURFACE EXPECTED Z={} TOL={})",
                    fmt_num(ez - tol),
                    fmt_num(ez),
                    fmt_num(tol)
                ));
                lines.push(format!(
                    "G10 L20 P{p_idx} Z{} (SET {wo} Z0)",
                    fmt_num(ez)
                ));
            } else {
                lines.push("G65 P9832 (PROBE ON)".into());
                lines.push(format!(
                    "G65 P9811 Z{} H{} S{} (PROBE Z SURFACE TOL {}MM -> {wo})",
                    fmt_num(ez),
                    fmt_num(tol),
                    wo_num,
                    fmt_num(tol)
                ));
                lines.push("G65 P9833 (PROBE OFF)".into());
            }
            modal.reset();
        }
        "check_tool" => {
            modal.restore_per_rev(lines, "G99");
            let tn = mv.meta["tool_name"].as_str().or(mv.tool_name.as_deref()).unwrap_or("TOOL");
            let mode = mv.meta["mode"].as_str().unwrap_or("breakage");
            let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.1);
            let st = slot_map.get(tn).map(|s| s.tool_number).unwrap_or(1);
            lines.push(format!(
                "G65 P9858 T{st} H{} ({})",
                fmt_num(tol),
                ref_comment(&format!("TOOL SETTER CHECK: {tn} MODE={mode} TOL={:.3}MM", tol))
            ));
            modal.reset();
        }
        "tailstock" => {
            emit_tailstock_move(lines, mv, machine, modal, opts, "G99", false);
            sr_ctx.pending_stage_boundary = true;
        }
        "rapid" => {
            sr_ctx.maybe_emit_prove_approach(lines, mv, false);
            emit_modal_rapid(lines, mv, modal);
        }
        "linear" => {
            sr_ctx.maybe_emit_prove_approach(lines, mv, false);
            modal.ensure_feed_mode(lines, mv.feed_mode.as_deref(), "G98", "G99");
            emit_modal_linear(lines, mv, modal);
        }
        "arc_cw" | "arc_ccw" => {
            modal.ensure_feed_mode(lines, mv.feed_mode.as_deref(), "G98", "G99");
            emit_modal_arc(lines, mv, modal, false);
        }
        "cycle_drill" | "cycle_peck" => {
            modal.ensure_feed_mode(lines, mv.feed_mode.as_deref(), "G98", "G99");
            let depth = mv.meta["depth_mm"].as_f64().unwrap_or(10.0);
            let z_bottom = mv.meta["z_bottom_mm"].as_f64().unwrap_or(-depth);
            let peck = mv.meta["peck_mm"].as_f64().unwrap_or(0.0);
            let retract = mv.meta["retract_z_mm"].as_f64().unwrap_or(2.0);
            let fword = mv.feed.map(|f| format!(" F{}", fmt_num(f))).unwrap_or_default();
            if peck > 0.0 {
                lines.push("G74 R1.".into());
                lines.push(format!("G74 Z{} Q{}{}", fmt_num(z_bottom), (peck * 1000.0).round() as i64, fword));
            } else {
                lines.push(format!("G01 Z{}{}", fmt_num(z_bottom), fword));
                lines.push(format!("G00 Z{}", fmt_num(retract)));
            }
            modal.reset();
        }
        "cycle_tap" => {
            modal.restore_per_rev(lines, "G99");
            let depth = mv.meta["depth_mm"].as_f64().unwrap_or(10.0);
            let z_bottom = mv.meta["z_bottom_mm"].as_f64().unwrap_or(-depth);
            let fword = mv.feed.map(|f| format!(" F{}", fmt_num(f))).unwrap_or_default();
            if machine.options.rigid_tap_style == crate::machines::RigidTapStyle::FanucM29 {
                if let Some(rpm) = mv.spindle_rpm.filter(|&r| r > 0.0) {
                    lines.push(format!("M29 S{}", rpm.round() as i64));
                }
            }
            lines.push(format!("G84 Z{}{}", fmt_num(z_bottom), fword));
            lines.push("G80".into());
            modal.reset();
        }
        "cycle_thread" => {
            modal.restore_per_rev(lines, "G99");
            let mode = opts.thread_cycle.unwrap_or_else(|| {
                match mv.meta["cycle"].as_str().unwrap_or("g92") {
                    "g76" | "g76_two_line" => ThreadCycleMode::G76TwoLine,
                    "g76_one_line" => ThreadCycleMode::G76OneLine,
                    _ => ThreadCycleMode::G92,
                }
            });
            let major = mv.meta["major_dia_mm"].as_f64().unwrap_or(20.0);
            let minor = mv.meta["minor_dia_mm"].as_f64().unwrap_or(major - 1.84);
            let side = mv.meta["side"].as_str().unwrap_or("od");
            let final_dia = mv.meta["final_dia_mm"]
                .as_f64()
                .unwrap_or(if side == "id" { major } else { minor });
            let pitch = mv.meta["pitch_mm"].as_f64().unwrap_or(1.5);
            let z_start = mv.meta["z_start_mm"].as_f64().unwrap_or(2.0);
            let z_end = mv.meta["z_end_mm"].as_f64().unwrap_or(-20.0);
            let tdepth = mv.meta["thread_depth_mm"]
                .as_f64()
                .unwrap_or(if side == "id" { 0.5413 * pitch } else { 0.6134 * pitch });
            let first_pass = mv.meta["first_pass_mm"].as_f64().unwrap_or(0.25);
            let min_pass = mv.meta["min_pass_mm"].as_f64().unwrap_or(0.05);
            let spring = mv.meta["spring_passes"].as_u64().unwrap_or(2).clamp(1, 99);
            let chamfer = mv.meta["chamfer"].as_i64().unwrap_or(10).clamp(0, 99);
            let angle = mv.meta["infeed_angle_deg"].as_i64().unwrap_or(60).clamp(0, 80);
            let fin_allow = mv.meta["finish_allowance_mm"].as_f64().unwrap_or(0.05).max(0.0);
            let taper = mv.meta["taper_mm"].as_f64().unwrap_or(0.0);
            let pass_z_starts: Vec<f64> = mv.meta["pass_z_starts_mm"]
                .as_array()
                .map(|a| a.iter().filter_map(|v| v.as_f64()).collect())
                .unwrap_or_default();

            match mode {
                ThreadCycleMode::G76TwoLine => {
                    let p_word = format!("{spring:02}{chamfer:02}{angle:02}");
                    let q_min_um = (min_pass * 1000.0).round() as i64;
                    let p_depth_um = (tdepth * 1000.0).round() as i64;
                    let q_first_um = (first_pass * 1000.0).round() as i64;
                    lines.push(format!("G76 P{p_word} Q{q_min_um} R{}", fmt_num(fin_allow)));
                    lines.push(format!(
                        "G76 X{} Z{} R{} P{p_depth_um} Q{q_first_um} F{}",
                        fmt_num(final_dia),
                        fmt_num(z_end),
                        fmt_num(taper),
                        fmt_num(pitch)
                    ));
                }
                ThreadCycleMode::G76OneLine => {
                    lines.push(format!(
                        "G76 X{} Z{} I{} K{} D{} A{angle} F{}",
                        fmt_num(final_dia),
                        fmt_num(z_end),
                        fmt_num(taper),
                        fmt_num(tdepth),
                        fmt_num(first_pass),
                        fmt_num(pitch)
                    ));
                }
                ThreadCycleMode::G92 => {
                    let front_z = mv.meta["front_z_mm"].as_f64().unwrap_or(0.0).max(0.0);
                    let mut cur_tz = z_start;
                    if let Some(arr) = mv.meta["pass_depths_mm"].as_array() {
                        for (idx, d) in arr.iter().enumerate() {
                            if let Some(dv) = d.as_f64() {
                                if let Some(&zp) = pass_z_starts.get(idx) {
                                    if (zp - cur_tz).abs() > 1e-4 {
                                        emit_thread_z_shift(lines, zp, front_z);
                                        cur_tz = zp;
                                    }
                                }
                                let pass_dia = if side == "id" {
                                    minor + 2.0 * dv
                                } else {
                                    major - 2.0 * dv
                                };
                                if taper.abs() > 1e-6 {
                                    lines.push(format!(
                                        "G92 X{} Z{} R{} F{}",
                                        fmt_num(pass_dia),
                                        fmt_num(z_end),
                                        fmt_num(taper),
                                        fmt_num(pitch)
                                    ));
                                } else {
                                    lines.push(format!(
                                        "G92 X{} Z{} F{}",
                                        fmt_num(pass_dia),
                                        fmt_num(z_end),
                                        fmt_num(pitch)
                                    ));
                                }
                            }
                        }
                    }
                }
            }
            modal.reset();
        }
        _ => {}
    }
}

/// Native Haas NGC Lathe post-processor (ST-20 / ST-25).
fn post_lathe_haas(
    plan: &MotionPlan,
    controller: &str,
    machine: &MachineProfile,
    station_map: &HashMap<String, ToolSlot>,
    program_number: u32,
    opts: &LathePostOptions,
) -> Result<(String, SourceMap), String> {
    let mut lines: Vec<String> = Vec::new();
    let mut entries: Vec<TraceEntry> = Vec::new();

    lines.push("%".into());
    lines.push(format!("O{program_number:05} ({})", comment(&plan.program_name)));
    lines.push(format!("(GENERATED BY CLEARNC V1 - CONTROLLER: {})", machine.header_label()));
    if opts.prove_mode {
        lines.push(fmt_lathe_prove_banner(false));
    }
    for hook in &machine.hooks.program_header_lines {
        lines.push(hook.clone());
    }
    lines.push("G21 G18 G40 G80 G99".into());

    let mut haas = HaasLatheState::default();
    let tsc_on = machine.options.tsc_on_mcode.as_deref().unwrap_or("M88");
    let tsc_off = machine.options.tsc_off_mcode.as_deref().unwrap_or("M89");
    let max_machine_rpm = machine.kinematics.max_spindle_rpm as f64;

    let mut next_n = 100u32;
    for (s_pos, setup) in plan.setups.iter().enumerate() {
        lines.push(String::new());
        if s_pos > 0 {
            lines.push(inter_setup_stop(setup, false));
        }
        lines.push(format!("(SETUP {}: {})", setup.index, comment(&setup.title)));
        lines.push(setup.work_offset.clone());
        emit_referencing_summary(&mut lines, setup, station_map, machine.dialect);
        if let Some([_, _, sz]) = setup.g52_shift {
            if sz.abs() > 1e-6 {
                lines.push(format!("G52 Z{sz:.3} (REMAINING STOCK WORK SHIFT)"));
            }
        }

        let mut cur_step: Option<(usize, String, usize, usize, Vec<String>)> = None;
        let mut modal = LatheModalState::default();
        let mut sr_ctx = LatheSafeRestartCtx::for_setup(setup, machine, opts, s_pos > 0);
        sr_ctx.next_n = next_n;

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

            if let Some(auto_note) = mv.meta["auto_params_summary"].as_str() {
                let body = auto_note.strip_prefix("AUTO: ").unwrap_or(auto_note).replace('%', "PCT");
                lines.push(format!("(AUTO: {})", comment(&body)));
            }
            let next_mv = setup.moves.get(mv_idx + 1);
            emit_lathe_move_haas(
                &mut lines,
                mv,
                next_mv,
                machine,
                station_map,
                &mut modal,
                &mut haas,
                tsc_on,
                tsc_off,
                max_machine_rpm,
                opts,
                &mut sr_ctx,
            );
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
        if let Some([_, _, sz]) = setup.g52_shift {
            if sz.abs() > 1e-6 {
                lines.push("G52 Z0.".into());
            }
        }
        modal.restore_per_rev(&mut lines, "G99");
        next_n = sr_ctx.next_n;
    }

    if haas.tsc_active {
        lines.push(tsc_off.into());
    }
    lines.push("G53 G00 X0.".into());
    lines.push("G53 G00 Z0.".into());
    for hook in &machine.hooks.program_footer_lines {
        lines.push(hook.clone());
    }
    lines.push("M30".into());
    lines.push("%".into());
    sanitize_lines_in_place(&mut lines, machine.dialect);

    Ok((
        format!("{}\n", lines.join("\n")),
        SourceMap {
            program_name: plan.program_name.clone(),
            controller: controller.into(),
            entries,
        },
    ))
}

#[allow(clippy::too_many_arguments)]
fn emit_lathe_move_haas(
    lines: &mut Vec<String>,
    mv: &Move,
    next_mv: Option<&Move>,
    machine: &MachineProfile,
    station_map: &HashMap<String, ToolSlot>,
    modal: &mut LatheModalState,
    haas: &mut HaasLatheState,
    tsc_on: &str,
    tsc_off: &str,
    max_machine_rpm: f64,
    opts: &LathePostOptions,
    sr_ctx: &mut LatheSafeRestartCtx,
) {
    match mv.kind.as_str() {
        "tool_change" => {
            modal.restore_per_rev(lines, "G99");
            if haas.tsc_active {
                lines.push(tsc_off.into());
                haas.tsc_active = false;
                haas.spindle_running = false;
            }
            haas.needs_spindle_restart = false;
            let tn = mv.tool_name.as_deref().unwrap_or("TOOL");
            let slot = station_map.get(tn).copied().unwrap_or_else(|| ToolSlot::simple(1));
            if sr_ctx.enabled {
                sr_ctx.emit_header(lines, LatheDialectKind::Haas, mv, slot, tn, false);
                haas.spindle_running = false;
                modal.reset();
            }
            for hook in &machine.hooks.tool_change_prefix_lines {
                lines.push(hook.clone());
            }
            let st = slot.tool_number;
            let off = slot.h_offset();
            lines.push(format!("T{st:02}{off:02} ({})", comment(tn)));
            modal.reset();
            sr_ctx.has_active_tool = true;
            if sr_ctx.prove_mode {
                sr_ctx.need_prove_approach = true;
            }
        }
        "spindle" => {
            if mv.spindle_dir.as_deref() == Some("stop") {
                if haas.tsc_active {
                    lines.push(tsc_off.into());
                    haas.tsc_active = false;
                }
                lines.push("M05".into());
                haas.spindle_running = false;
                haas.needs_spindle_restart = false;
            } else {
                // On Haas NGC, M88 stops the spindle during HPC pump engagement.
                // When an op requests HPC coolant right after spindle start, emit M88 FIRST.
                let next_is_hpc = next_mv.is_some_and(|n| {
                    n.kind == "coolant"
                        && n.coolant.as_deref().is_some_and(is_hpc_coolant)
                });
                if next_is_hpc {
                    if !haas.tsc_active {
                        lines.push(tsc_on.into());
                        haas.tsc_active = true;
                        haas.spindle_running = false;
                    }
                    haas.skip_next_coolant = true;
                }

                let ccw = mv.spindle_dir.as_deref() == Some("ccw");
                if let Some(vc) = mv.surface_speed_m_min {
                    let max_r = mv
                        .max_rpm
                        .unwrap_or(max_machine_rpm)
                        .min(max_machine_rpm)
                        .round() as i64;
                    haas.emit_spindle_start(
                        lines,
                        HaasSpindleCmd::Css {
                            vc: vc.round() as i64,
                            max_rpm: max_r,
                            ccw,
                        },
                    );
                } else if let Some(rpm) = mv.spindle_rpm {
                    let r = rpm.min(max_machine_rpm).round() as i64;
                    haas.emit_spindle_start(lines, HaasSpindleCmd::Rpm { rpm: r, ccw });
                }
            }
        }
        "coolant" => {
            if haas.skip_next_coolant {
                haas.skip_next_coolant = false;
                return;
            }
            let c = mv.coolant.as_deref().unwrap_or("flood");
            if c == "off" {
                if haas.tsc_active {
                    lines.push(tsc_off.into());
                    haas.tsc_active = false;
                    if haas.spindle_running {
                        haas.spindle_running = false;
                        haas.needs_spindle_restart = true;
                    }
                    if haas.flood_active {
                        lines.push("M09".into());
                        haas.flood_active = false;
                    }
                } else {
                    lines.push("M09".into());
                    haas.flood_active = false;
                }
            } else if is_hpc_coolant(c) {
                if !haas.tsc_active {
                    lines.push(tsc_on.into());
                    haas.tsc_active = true;
                    if haas.spindle_running {
                        haas.spindle_running = false;
                        haas.needs_spindle_restart = true;
                    }
                }
            } else {
                if haas.tsc_active {
                    lines.push(tsc_off.into());
                    haas.tsc_active = false;
                    if haas.spindle_running {
                        haas.spindle_running = false;
                        haas.needs_spindle_restart = true;
                    }
                }
                lines.push("M08".into());
                haas.flood_active = true;
            }
        }
        "dwell" => {
            let secs = mv.meta["seconds"].as_f64().unwrap_or(0.5).max(0.0);
            lines.push(format!("G04 P{}", fmt_num(secs)));
        }
        "pause" | "operator_stop" => {
            modal.restore_per_rev(lines, "G99");
            let reason = mv.meta["reason"].as_str().unwrap_or("OPERATOR ACTION");
            lines.push(format!("M00 ({})", ref_comment(reason)));
            modal.reset();
            sr_ctx.pending_stage_boundary = true;
        }
        "optional_stop" => {
            modal.restore_per_rev(lines, "G99");
            let reason = mv.meta["reason"].as_str().unwrap_or("OPERATOR CHECK");
            lines.push(format!("M01 ({})", ref_comment(reason)));
            modal.reset();
        }
        "probe_datum_z" => {
            modal.restore_per_rev(lines, "G99");
            let ez = mv.meta["expected_z_mm"].as_f64().or(mv.z).unwrap_or(0.0);
            let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.5);
            let wo = mv.meta["work_offset"].as_str().unwrap_or("G54");
            let wo_num = mv.meta["wo_num"].as_u64().unwrap_or(54);
            lines.push("G65 P9832 (PROBE ON)".into());
            lines.push(format!(
                "G65 P9811 Z{} H{} S{} (PROBE Z SURFACE TOL {}MM -> {wo})",
                fmt_num(ez),
                fmt_num(tol),
                wo_num,
                fmt_num(tol)
            ));
            lines.push("G65 P9833 (PROBE OFF)".into());
            modal.reset();
        }
        "check_tool" => {
            modal.restore_per_rev(lines, "G99");
            let tn = mv.meta["tool_name"].as_str().or(mv.tool_name.as_deref()).unwrap_or("TOOL");
            let mode = mv.meta["mode"].as_str().unwrap_or("breakage");
            let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.1);
            let st = station_map.get(tn).map(|s| s.tool_number).unwrap_or(1);
            lines.push(format!(
                "G65 P9858 T{st} H{} ({})",
                fmt_num(tol),
                ref_comment(&format!("TOOL SETTER CHECK: {tn} MODE={mode} TOL={:.3}MM", tol))
            ));
            modal.reset();
        }
        "tailstock" => {
            emit_tailstock_move(lines, mv, machine, modal, opts, "G99", false);
            sr_ctx.pending_stage_boundary = true;
        }
        "rapid" => {
            sr_ctx.maybe_emit_prove_approach(lines, mv, false);
            emit_modal_rapid(lines, mv, modal);
        }
        "linear" => {
            sr_ctx.maybe_emit_prove_approach(lines, mv, false);
            if mv.meta["bar_stop"].as_bool() != Some(true) {
                haas.ensure_spindle_before_cut(lines);
            }
            modal.ensure_feed_mode(lines, mv.feed_mode.as_deref(), "G98", "G99");
            emit_modal_linear(lines, mv, modal);
        }
        "arc_cw" | "arc_ccw" => {
            haas.ensure_spindle_before_cut(lines);
            modal.ensure_feed_mode(lines, mv.feed_mode.as_deref(), "G98", "G99");
            emit_modal_arc(lines, mv, modal, false);
        }
        "cycle_drill" | "cycle_peck" => {
            haas.ensure_spindle_before_cut(lines);
            modal.ensure_feed_mode(lines, mv.feed_mode.as_deref(), "G98", "G99");
            let depth = mv.meta["depth_mm"].as_f64().unwrap_or(10.0);
            let z_bottom = mv.meta["z_bottom_mm"].as_f64().unwrap_or(-depth);
            let peck = mv.meta["peck_mm"].as_f64().unwrap_or(0.0);
            let retract = mv.meta["retract_z_mm"].as_f64().unwrap_or(2.0);
            let fword = mv.feed.map(|f| format!(" F{}", fmt_num(f))).unwrap_or_default();
            if peck > 0.0 {
                // Native Haas NGC 1-line G74 centerline peck drill: decimal K in mm,
                // NO Fanuc 2-line `G74 R1.`, NO micron `Q`, NO lateral `D` shift.
                lines.push(format!(
                    "G74 Z{} K{}{}",
                    fmt_num(z_bottom),
                    fmt_num(peck),
                    fword
                ));
            } else {
                lines.push(format!("G01 Z{}{}", fmt_num(z_bottom), fword));
                lines.push(format!("G00 Z{}", fmt_num(retract)));
            }
            modal.reset();
        }
        "cycle_tap" => {
            haas.ensure_spindle_before_cut(lines);
            modal.restore_per_rev(lines, "G99");
            let depth = mv.meta["depth_mm"].as_f64().unwrap_or(10.0);
            let z_bottom = mv.meta["z_bottom_mm"].as_f64().unwrap_or(-depth);
            let fword = mv.feed.map(|f| format!(" F{}", fmt_num(f))).unwrap_or_default();
            // Native Haas synchronous rigid tap (no M29)
            lines.push(format!("G84 Z{}{}", fmt_num(z_bottom), fword));
            lines.push("G80".into());
            modal.reset();
        }
        "cycle_thread" => {
            haas.ensure_spindle_before_cut(lines);
            modal.restore_per_rev(lines, "G99");
            let major = mv.meta["major_dia_mm"].as_f64().unwrap_or(20.0);
            let minor = mv.meta["minor_dia_mm"].as_f64().unwrap_or(major - 1.84);
            let side = mv.meta["side"].as_str().unwrap_or("od");
            let pitch = mv.meta["pitch_mm"].as_f64().unwrap_or(1.5);
            let z_start = mv.meta["z_start_mm"].as_f64().unwrap_or(2.0);
            let z_end = mv.meta["z_end_mm"].as_f64().unwrap_or(-20.0);
            let taper = mv.meta["taper_mm"].as_f64().unwrap_or(0.0);
            let pass_z_starts: Vec<f64> = mv.meta["pass_z_starts_mm"]
                .as_array()
                .map(|a| a.iter().filter_map(|v| v.as_f64()).collect())
                .unwrap_or_default();
            let front_z = mv.meta["front_z_mm"].as_f64().unwrap_or(0.0).max(0.0);
            let mut cur_tz = z_start;
            if let Some(arr) = mv.meta["pass_depths_mm"].as_array() {
                for (idx, d) in arr.iter().enumerate() {
                    if let Some(dv) = d.as_f64() {
                        if let Some(&zp) = pass_z_starts.get(idx) {
                            if (zp - cur_tz).abs() > 1e-4 {
                                emit_thread_z_shift(lines, zp, front_z);
                                cur_tz = zp;
                            }
                        }
                        let pass_dia = if side == "id" {
                            minor + 2.0 * dv
                        } else {
                            major - 2.0 * dv
                        };
                        if taper.abs() > 1e-6 {
                            lines.push(format!(
                                "G92 X{} Z{} R{} F{}",
                                fmt_num(pass_dia),
                                fmt_num(z_end),
                                fmt_num(taper),
                                fmt_num(pitch)
                            ));
                        } else {
                            lines.push(format!(
                                "G92 X{} Z{} F{}",
                                fmt_num(pass_dia),
                                fmt_num(z_end),
                                fmt_num(pitch)
                            ));
                        }
                    }
                }
            }
            modal.reset();
        }
        _ => {}
    }
}

/// Native Siemens SINUMERIK 828D / 840D sl / ONE Turning post-processor (`.mpf`).
fn post_lathe_siemens(
    plan: &MotionPlan,
    controller: &str,
    machine: &MachineProfile,
    station_map: &HashMap<String, ToolSlot>,
    opts: &LathePostOptions,
) -> Result<(String, SourceMap), String> {
    let mut lines: Vec<String> = Vec::new();
    let mut entries: Vec<TraceEntry> = Vec::new();

    lines.push(format!("%_N_{}_MPF", siemens_prog_ident(&plan.program_name)));
    lines.push(format!(
        "; GENERATED BY CLEARNC V1 - CONTROLLER: {}",
        machine.header_label()
    ));
    if opts.prove_mode {
        lines.push(fmt_lathe_prove_banner(true));
    }
    for hook in &machine.hooks.program_header_lines {
        lines.push(hook.clone());
    }
    lines.push("G18 G40 G90 G71 G95 DIAMON".into());

    let max_machine_rpm = machine.kinematics.max_spindle_rpm as f64;
    let mut next_n = 100u32;

    for (s_pos, setup) in plan.setups.iter().enumerate() {
        lines.push(String::new());
        if s_pos > 0 {
            lines.push(inter_setup_stop(setup, true));
        }
        lines.push(format!("; SETUP {}: {}", setup.index, comment(&setup.title)));
        lines.push(setup.work_offset.clone());
        emit_referencing_summary(&mut lines, setup, station_map, machine.dialect);
        if let Some([_, _, sz]) = setup.g52_shift {
            if sz.abs() > 1e-6 {
                lines.push(format!("TRANS Z{sz:.3} ; REMAINING STOCK WORK SHIFT"));
            }
        }

        let mut cur_step: Option<(usize, String, usize, usize, Vec<String>)> = None;
        let mut modal = LatheModalState::default();
        let mut st_state = SiemensLatheState::default();
        let mut sr_ctx = LatheSafeRestartCtx::for_setup(setup, machine, opts, s_pos > 0);
        sr_ctx.next_n = next_n;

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
            emit_lathe_move_siemens(
                &mut lines,
                mv,
                machine,
                station_map,
                &mut modal,
                &mut st_state,
                max_machine_rpm,
                opts,
                &mut sr_ctx,
            );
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
        if let Some([_, _, sz]) = setup.g52_shift {
            if sz.abs() > 1e-6 {
                lines.push("TRANS ; CANCEL WORK SHIFT".into());
            }
        }
        modal.restore_per_rev(&mut lines, "G95");
        next_n = sr_ctx.next_n;
    }

    lines.push("SUPA G00 X300. Z300. D0".into());
    for hook in &machine.hooks.program_footer_lines {
        lines.push(hook.clone());
    }
    lines.push("M30".into());
    sanitize_lines_in_place(&mut lines, machine.dialect);

    Ok((
        format!("{}\n", lines.join("\n")),
        SourceMap {
            program_name: plan.program_name.clone(),
            controller: controller.into(),
            entries,
        },
    ))
}

#[allow(clippy::too_many_arguments)]
fn emit_lathe_move_siemens(
    lines: &mut Vec<String>,
    mv: &Move,
    machine: &MachineProfile,
    station_map: &HashMap<String, ToolSlot>,
    modal: &mut LatheModalState,
    st_state: &mut SiemensLatheState,
    max_machine_rpm: f64,
    opts: &LathePostOptions,
    sr_ctx: &mut LatheSafeRestartCtx,
) {
    match mv.kind.as_str() {
        "tool_change" => {
            modal.restore_per_rev(lines, "G95");
            let tn = mv.tool_name.as_deref().unwrap_or("TOOL");
            let slot = station_map.get(tn).copied().unwrap_or_else(|| ToolSlot::simple(1));
            if sr_ctx.enabled {
                sr_ctx.emit_header(lines, LatheDialectKind::Siemens, mv, slot, tn, false);
                modal.reset();
            }
            for hook in &machine.hooks.tool_change_prefix_lines {
                lines.push(hook.clone());
            }
            let st = slot.tool_number;
            lines.push(format!("T{st} D1 ; {}", comment(tn)));
            modal.reset();
            sr_ctx.has_active_tool = true;
            if sr_ctx.prove_mode {
                sr_ctx.need_prove_approach = true;
            }
        }
        "spindle" => {
            if mv.spindle_dir.as_deref() == Some("stop") {
                lines.push("M05".into());
            } else {
                let m_dir = if mv.spindle_dir.as_deref() == Some("ccw") { "M4" } else { "M3" };
                if let Some(vc) = mv.surface_speed_m_min {
                    let max_r = mv
                        .max_rpm
                        .unwrap_or(max_machine_rpm)
                        .min(max_machine_rpm)
                        .round() as i64;
                    lines.push(format!("G96 S{} {m_dir} LIMS={}", vc.round() as i64, max_r));
                } else if let Some(rpm) = mv.spindle_rpm {
                    let r = rpm.min(max_machine_rpm);
                    st_state.last_rpm = r;
                    lines.push(format!("G97 S{} {m_dir}", r.round() as i64));
                }
            }
        }
        "coolant" => {
            let c = mv.coolant.as_deref().unwrap_or("flood");
            if c == "off" {
                lines.push("M09".into());
            } else if is_hpc_coolant(c) {
                lines.push(machine.options.tsc_on_mcode.as_deref().unwrap_or("M08").into());
            } else {
                lines.push("M08".into());
            }
        }
        "dwell" => {
            let secs = mv.meta["seconds"].as_f64().unwrap_or(0.5).max(0.0);
            lines.push(format!("G04 F{}", fmt_num(secs)));
        }
        "pause" | "operator_stop" => {
            modal.restore_per_rev(lines, "G95");
            let reason = mv.meta["reason"].as_str().unwrap_or("OPERATOR ACTION");
            lines.push(format!("M00 ; {}", ref_comment(reason)));
            modal.reset();
            sr_ctx.pending_stage_boundary = true;
        }
        "optional_stop" => {
            modal.restore_per_rev(lines, "G95");
            let reason = mv.meta["reason"].as_str().unwrap_or("OPERATOR CHECK");
            lines.push(format!("M01 ; {}", ref_comment(reason)));
            modal.reset();
        }
        "probe_datum_z" => {
            modal.restore_per_rev(lines, "G95");
            let ez = mv.meta["expected_z_mm"].as_f64().or(mv.z).unwrap_or(0.0);
            let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.5);
            let wo = mv.meta["work_offset"].as_str().unwrap_or("G54");
            let wo_num = mv.meta["wo_num"].as_u64().unwrap_or(54);
            let wo_idx = wo_num.saturating_sub(53).clamp(1, 9);
            lines.push(format!(
                "; PROBE Z SURFACE EXPECTED Z={} TOL={}MM -> {wo}",
                fmt_num(ez),
                fmt_num(tol)
            ));
            lines.push(format!(
                "CYCLE978(100, {wo_idx}, , 1, {}, {}, 5., 3, 1, , 0, 0)",
                fmt_num(ez),
                fmt_num(tol)
            ));
            modal.reset();
        }
        "check_tool" => {
            modal.restore_per_rev(lines, "G95");
            let tn = mv.meta["tool_name"].as_str().or(mv.tool_name.as_deref()).unwrap_or("TOOL");
            let mode = mv.meta["mode"].as_str().unwrap_or("breakage");
            let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.1);
            let st = station_map.get(tn).map(|s| s.tool_number).unwrap_or(1);
            lines.push(format!(
                "; {}",
                ref_comment(&format!("TOOL SETTER CHECK: {tn} MODE={mode} TOL={:.3}MM", tol))
            ));
            lines.push(format!("CYCLE982(1, {st}, 1, {}, 5., 0)", fmt_num(tol)));
            modal.reset();
        }
        "tailstock" => {
            emit_tailstock_move(lines, mv, machine, modal, opts, "G95", true);
            sr_ctx.pending_stage_boundary = true;
        }
        "rapid" => {
            sr_ctx.maybe_emit_prove_approach(lines, mv, true);
            if let Some(d) = mv.dia {
                st_state.cur_dia = Some(d);
            }
            if let Some(z) = mv.z {
                st_state.cur_z = Some(z);
            }
            emit_modal_rapid(lines, mv, modal);
        }
        "linear" => {
            sr_ctx.maybe_emit_prove_approach(lines, mv, true);
            modal.ensure_feed_mode(lines, mv.feed_mode.as_deref(), "G94", "G95");
            if let Some(d) = mv.dia {
                st_state.cur_dia = Some(d);
            }
            if let Some(z) = mv.z {
                st_state.cur_z = Some(z);
            }
            emit_modal_linear(lines, mv, modal);
        }
        "arc_cw" | "arc_ccw" => {
            modal.ensure_feed_mode(lines, mv.feed_mode.as_deref(), "G94", "G95");
            if let Some(d) = mv.dia {
                st_state.cur_dia = Some(d);
            }
            if let Some(z) = mv.z {
                st_state.cur_z = Some(z);
            }
            emit_modal_arc(lines, mv, modal, true);
        }
        "cycle_drill" | "cycle_peck" => {
            modal.ensure_feed_mode(lines, mv.feed_mode.as_deref(), "G94", "G95");
            let depth = mv.meta["depth_mm"].as_f64().unwrap_or(10.0);
            let z_start = mv.meta["z_start_mm"].as_f64().unwrap_or(0.0);
            let z_bottom = mv.meta["z_bottom_mm"].as_f64().unwrap_or(-depth);
            let peck = mv.meta["peck_mm"].as_f64().unwrap_or(0.0);
            let retract = mv.meta["retract_z_mm"].as_f64().unwrap_or(2.0);
            let fword = mv.feed.map(|f| format!(" F{}", fmt_num(f))).unwrap_or_default();
            if peck > 0.0 {
                // Deterministic explicit peck strokes (portable across 828D / 840D sl / ONE)
                let mut z_cur = 0.0f64;
                let clearance = 1.0f64;
                let mut first = true;
                while z_cur < depth - 1e-6 {
                    let z_next = (z_cur + peck).min(depth);
                    if !first {
                        let z_app = z_start - (z_cur - clearance).max(0.0);
                        lines.push(format!("G00 Z{}", fmt_num(z_app)));
                    }
                    if first {
                        lines.push(format!("G01 Z{}{}", fmt_num(z_start - z_next), fword));
                        first = false;
                    } else {
                        lines.push(format!("G01 Z{}", fmt_num(z_start - z_next)));
                    }
                    lines.push(format!("G00 Z{}", fmt_num(retract)));
                    z_cur = z_next;
                }
            } else {
                lines.push(format!("G01 Z{}{}", fmt_num(z_bottom), fword));
                lines.push(format!("G00 Z{}", fmt_num(retract)));
            }
            st_state.cur_z = Some(retract);
            modal.reset();
        }
        "cycle_tap" => {
            modal.restore_per_rev(lines, "G95");
            let depth = mv.meta["depth_mm"].as_f64().unwrap_or(10.0);
            let z_start = mv.meta["z_start_mm"].as_f64().unwrap_or(0.0);
            let z_bottom = mv.meta["z_bottom_mm"].as_f64().unwrap_or(-depth);
            let retract = mv.meta["retract_z_mm"].as_f64().unwrap_or(2.0);
            let pitch = mv.feed.unwrap_or(1.25);
            let rpm = st_state.last_rpm.max(100.0);
            lines.push(format!(
                "MCALL CYCLE84({}, {}, {}, {}, , 0., 3, , {}, 0., {}, {})",
                fmt_num(retract.max(z_start + 5.0)),
                fmt_num(z_start),
                fmt_num((retract - z_start).max(2.0)),
                fmt_num(z_bottom),
                fmt_num(pitch),
                fmt_num(rpm),
                fmt_num(rpm),
            ));
            lines.push("G00 X0.".into());
            lines.push("MCALL".into());
            st_state.cur_z = Some(retract);
            modal.reset();
        }
        "cycle_thread" => {
            modal.restore_per_rev(lines, "G95");
            let major = mv.meta["major_dia_mm"].as_f64().unwrap_or(20.0);
            let minor = mv.meta["minor_dia_mm"].as_f64().unwrap_or(major - 1.84);
            let side = mv.meta["side"].as_str().unwrap_or("od");
            let pitch = mv.meta["pitch_mm"].as_f64().unwrap_or(1.5);
            let z_end = mv.meta["z_end_mm"].as_f64().unwrap_or(-20.0);
            let z_start = mv.meta["z_start_mm"].as_f64().or(st_state.cur_z).unwrap_or(2.0);
            let taper = mv.meta["taper_mm"].as_f64().unwrap_or(0.0);
            let clear_dia = st_state.cur_dia.unwrap_or(major + 4.0).max(major + 2.0);
            let pass_z_starts: Vec<f64> = mv.meta["pass_z_starts_mm"]
                .as_array()
                .map(|a| a.iter().filter_map(|v| v.as_f64()).collect())
                .unwrap_or_default();
            let front_z = mv.meta["front_z_mm"].as_f64().unwrap_or(0.0).max(0.0);
            let mut cur_tz = z_start;
            if let Some(arr) = mv.meta["pass_depths_mm"].as_array() {
                for (idx, d) in arr.iter().enumerate() {
                    if let Some(dv) = d.as_f64() {
                        let zp = pass_z_starts.get(idx).copied().unwrap_or(z_start);
                        if (zp - cur_tz).abs() > 1e-4 {
                            emit_thread_z_shift(lines, zp, front_z);
                        }
                        let pass_dia = if side == "id" {
                            minor + 2.0 * dv
                        } else {
                            major - 2.0 * dv
                        };
                        if taper.abs() > 1e-6 {
                            let start_pass_dia = (pass_dia + 2.0 * taper).max(0.2);
                            lines.push(format!("G00 X{}", fmt_num(start_pass_dia)));
                            lines.push(format!("G33 X{} Z{} K{}", fmt_num(pass_dia), fmt_num(z_end), fmt_num(pitch)));
                        } else {
                            lines.push(format!("G00 X{}", fmt_num(pass_dia)));
                            lines.push(format!("G33 Z{} K{}", fmt_num(z_end), fmt_num(pitch)));
                        }
                        lines.push(format!("G00 X{}", fmt_num(clear_dia)));
                        lines.push(format!("G00 Z{}", fmt_num(z_start)));
                        cur_tz = z_start;
                    }
                }
            }
            st_state.cur_dia = Some(clear_dia);
            st_state.cur_z = Some(z_start);
            modal.reset();
        }
        _ => {}
    }
}

/// Native Okuma OSP-P300L / OSP-P500L Turning post-processor (`.min`).
///
/// Emits `$<PROG>.MIN%` envelope, `G140`, `G18 G40 G90 G95`, 6-digit `Tttxxoo` tool calls,
/// `G50`/`G96`/`G97`, explicit deterministic turning/boring/grooving/drilling passes,
/// Okuma `G71` compound threading (NOT Fanuc roughing!), flood `M08`/`M09` (NO `M51`!),
/// and `M02` program end (no trailing `%`).
fn post_lathe_okuma(
    plan: &MotionPlan,
    controller: &str,
    machine: &MachineProfile,
    station_map: &HashMap<String, ToolSlot>,
    opts: &LathePostOptions,
) -> Result<(String, SourceMap), String> {
    let mut lines: Vec<String> = Vec::new();
    let mut entries: Vec<TraceEntry> = Vec::new();

    lines.push(format!("${}.MIN%", siemens_prog_ident(&plan.program_name)));
    lines.push(format!(
        "(GENERATED BY CLEARNC V1 - CONTROLLER: {})",
        machine.header_label()
    ));
    if opts.prove_mode {
        lines.push(fmt_lathe_prove_banner(false));
    }
    for hook in &machine.hooks.program_header_lines {
        lines.push(hook.clone());
    }
    lines.push("G140".into());
    lines.push("G18 G40 G90 G95".into());

    let max_machine_rpm = machine.kinematics.max_spindle_rpm as f64;
    let mut next_n = 100u32;

    for (s_pos, setup) in plan.setups.iter().enumerate() {
        lines.push(String::new());
        if s_pos > 0 {
            lines.push(inter_setup_stop(setup, false));
        }
        lines.push(format!("(SETUP {}: {})", setup.index, comment(&setup.title)));
        emit_referencing_summary(&mut lines, setup, station_map, machine.dialect);
        if let Some([_, _, sz]) = setup.g52_shift {
            if sz.abs() > 1e-6 {
                lines.push(format!(
                    "(REMAINING STOCK WORK SHIFT: Z{sz:.3}MM - APPLY VIA VZOFZ)"
                ));
            }
        }

        let mut cur_step: Option<(usize, String, usize, usize, Vec<String>)> = None;
        let mut modal = LatheModalState::default();
        let mut sr_ctx = LatheSafeRestartCtx::for_setup(setup, machine, opts, s_pos > 0);
        sr_ctx.next_n = next_n;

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
            if let Some(auto_note) = mv.meta["auto_params_summary"].as_str() {
                let body = auto_note.strip_prefix("AUTO: ").unwrap_or(auto_note).replace('%', "PCT");
                lines.push(format!("(AUTO: {})", comment(&body)));
            }
            emit_lathe_move_okuma(
                &mut lines,
                mv,
                machine,
                station_map,
                &mut modal,
                max_machine_rpm,
                opts,
                &mut sr_ctx,
            );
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
        modal.restore_per_rev(&mut lines, "G95");
        next_n = sr_ctx.next_n;
    }

    for hook in &machine.hooks.program_footer_lines {
        lines.push(hook.clone());
    }
    lines.push("M02".into());
    sanitize_lines_in_place(&mut lines, machine.dialect);

    Ok((
        format!("{}\n", lines.join("\n")),
        SourceMap {
            program_name: plan.program_name.clone(),
            controller: controller.into(),
            entries,
        },
    ))
}

fn emit_lathe_move_okuma(
    lines: &mut Vec<String>,
    mv: &Move,
    machine: &MachineProfile,
    station_map: &HashMap<String, ToolSlot>,
    modal: &mut LatheModalState,
    max_machine_rpm: f64,
    opts: &LathePostOptions,
    sr_ctx: &mut LatheSafeRestartCtx,
) {
    match mv.kind.as_str() {
        "tool_change" => {
            modal.restore_per_rev(lines, "G95");
            let tn = mv.tool_name.as_deref().unwrap_or("TOOL");
            let slot = station_map.get(tn).copied().unwrap_or_else(|| ToolSlot::simple(1));
            if sr_ctx.enabled {
                sr_ctx.emit_header(lines, LatheDialectKind::Okuma, mv, slot, tn, false);
                modal.reset();
            }
            for hook in &machine.hooks.tool_change_prefix_lines {
                lines.push(hook.clone());
            }
            let st = slot.tool_number;
            let off = slot.h_offset();
            // Native 6-digit Okuma OSP-L tool word: T<TNRC><Station><Offset>
            lines.push(format!("T{off:02}{st:02}{off:02} ({})", comment(tn)));
            modal.reset();
            sr_ctx.has_active_tool = true;
            if sr_ctx.prove_mode {
                sr_ctx.need_prove_approach = true;
            }
        }
        "spindle" => {
            if mv.spindle_dir.as_deref() == Some("stop") {
                lines.push("M05".into());
            } else {
                let m_dir = if mv.spindle_dir.as_deref() == Some("ccw") { "M04" } else { "M03" };
                if let Some(vc) = mv.surface_speed_m_min {
                    let max_r = mv
                        .max_rpm
                        .unwrap_or(max_machine_rpm)
                        .min(max_machine_rpm)
                        .round() as i64;
                    lines.push(format!("G50 S{max_r}"));
                    lines.push(format!("G96 S{} {m_dir}", vc.round() as i64));
                } else if let Some(rpm) = mv.spindle_rpm {
                    let r = rpm.min(max_machine_rpm).round() as i64;
                    lines.push(format!("G97 S{r} {m_dir}"));
                }
            }
        }
        "coolant" => {
            // On Okuma OSP-L, never emit mill TSC M51 (M51 is air blower/aux on OSP-L).
            lines.push(if mv.coolant.as_deref() == Some("off") {
                "M09".into()
            } else {
                "M08".into()
            });
        }
        "dwell" => {
            let secs = mv.meta["seconds"].as_f64().unwrap_or(0.5).max(0.0);
            lines.push(format!("G04 F{}", fmt_num(secs)));
        }
        "pause" | "operator_stop" => {
            modal.restore_per_rev(lines, "G95");
            let reason = mv.meta["reason"].as_str().unwrap_or("OPERATOR ACTION");
            lines.push(format!("M00 ({})", ref_comment(reason)));
            modal.reset();
            sr_ctx.pending_stage_boundary = true;
        }
        "optional_stop" => {
            modal.restore_per_rev(lines, "G95");
            let reason = mv.meta["reason"].as_str().unwrap_or("OPERATOR CHECK");
            lines.push(format!("M01 ({})", ref_comment(reason)));
            modal.reset();
        }
        "probe_datum_z" => {
            modal.restore_per_rev(lines, "G95");
            let ez = mv.meta["expected_z_mm"].as_f64().or(mv.z).unwrap_or(0.0);
            let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.5);
            lines.push(format!(
                "(PROBE Z SURFACE EXPECTED Z={} TOL={}MM)",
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
        "check_tool" => {
            modal.restore_per_rev(lines, "G95");
            let tn = mv.meta["tool_name"].as_str().or(mv.tool_name.as_deref()).unwrap_or("TOOL");
            let mode = mv.meta["mode"].as_str().unwrap_or("breakage");
            let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.1);
            let st = station_map.get(tn).map(|s| s.tool_number).unwrap_or(1);
            lines.push(format!(
                "({})",
                ref_comment(&format!("TOOL SETTER CHECK: {tn} MODE={mode} TOL={:.3}MM", tol))
            ));
            lines.push(format!("CALL OO30 PT={st} PMOD=1 PTOL={}", fmt_num(tol)));
            modal.reset();
        }
        "tailstock" => {
            emit_tailstock_move(lines, mv, machine, modal, opts, "G95", false);
            sr_ctx.pending_stage_boundary = true;
        }
        "rapid" => {
            sr_ctx.maybe_emit_prove_approach(lines, mv, false);
            emit_modal_rapid(lines, mv, modal);
        }
        "linear" => {
            sr_ctx.maybe_emit_prove_approach(lines, mv, false);
            modal.ensure_feed_mode(lines, mv.feed_mode.as_deref(), "G94", "G95");
            emit_modal_linear(lines, mv, modal);
        }
        "arc_cw" | "arc_ccw" => {
            modal.ensure_feed_mode(lines, mv.feed_mode.as_deref(), "G94", "G95");
            emit_modal_arc(lines, mv, modal, false);
        }
        "cycle_drill" | "cycle_peck" => {
            modal.ensure_feed_mode(lines, mv.feed_mode.as_deref(), "G94", "G95");
            let depth = mv.meta["depth_mm"].as_f64().unwrap_or(10.0);
            let z_start = mv.meta["z_start_mm"].as_f64().unwrap_or(0.0);
            let z_bottom = mv.meta["z_bottom_mm"].as_f64().unwrap_or(-depth);
            let peck = mv.meta["peck_mm"].as_f64().unwrap_or(0.0);
            let retract = mv.meta["retract_z_mm"].as_f64().unwrap_or(2.0);
            let fword = mv.feed.map(|f| format!(" F{}", fmt_num(f))).unwrap_or_default();
            if peck > 0.0 {
                // Explicit deterministic peck drilling passes (portable across OSP-P300L/P500L)
                let mut z_cur = 0.0f64;
                let clearance = 1.0f64;
                let mut first = true;
                while z_cur < depth - 1e-6 {
                    let z_next = (z_cur + peck).min(depth);
                    if !first {
                        let z_app = z_start - (z_cur - clearance).max(0.0);
                        lines.push(format!("G00 Z{}", fmt_num(z_app)));
                    }
                    if first {
                        lines.push(format!("G01 Z{}{}", fmt_num(z_start - z_next), fword));
                        first = false;
                    } else {
                        lines.push(format!("G01 Z{}", fmt_num(z_start - z_next)));
                    }
                    lines.push(format!("G00 Z{}", fmt_num(retract)));
                    z_cur = z_next;
                }
            } else {
                lines.push(format!("G01 Z{}{}", fmt_num(z_bottom), fword));
                lines.push(format!("G00 Z{}", fmt_num(retract)));
            }
            modal.reset();
        }
        "cycle_tap" => {
            modal.restore_per_rev(lines, "G95");
            let depth = mv.meta["depth_mm"].as_f64().unwrap_or(10.0);
            let z_bottom = mv.meta["z_bottom_mm"].as_f64().unwrap_or(-depth);
            let fword = mv.feed.map(|f| format!(" F{}", fmt_num(f))).unwrap_or_default();
            lines.push(format!("G84 Z{}{}", fmt_num(z_bottom), fword));
            lines.push("G80".into());
            modal.reset();
        }
        "cycle_thread" => {
            modal.restore_per_rev(lines, "G95");
            // Okuma OSP-L native G71 compound longitudinal threading cycle (NOT Fanuc roughing!).
            // `X` = final thread diameter, `Z` = end Z, `B` = infeed angle (60 deg / 0 deg),
            // `D` = first cut depth (diameter), `U` = finish allow (diameter),
            // `H` = thread height (diameter = 2 * radial depth), `F` = lead/pitch,
            // `M32`/`M31`/`M33` + `M73` = flank / radial / zigzag infeed pattern.
            let major = mv.meta["major_dia_mm"].as_f64().unwrap_or(20.0);
            let pitch = mv.meta["pitch_mm"].as_f64().unwrap_or(1.5);
            let z_end = mv.meta["z_end_mm"].as_f64().unwrap_or(-20.0);
            let taper = mv.meta["taper_mm"].as_f64().unwrap_or(0.0);
            let infeed_angle = mv.meta["infeed_angle_deg"].as_i64().unwrap_or(60).clamp(0, 80);
            let infeed_mode = mv.meta["infeed"].as_str().unwrap_or("flank_29deg");
            let infeed_m = match infeed_mode {
                "radial" if infeed_angle == 0 => "M31",
                "alternating" => "M33",
                _ => "M32",
            };
            let depths: Vec<f64> = mv.meta["pass_depths_mm"]
                .as_array()
                .map(|arr| arr.iter().filter_map(|v| v.as_f64()).collect())
                .unwrap_or_default();
            let total_rad_depth = depths.last().copied().unwrap_or(0.6134 * pitch);
            let first_rad_cut = depths.first().copied().unwrap_or(0.25).min(total_rad_depth);
            let final_dia = mv.meta["final_dia_mm"]
                .as_f64()
                .unwrap_or(major - 2.0 * total_rad_depth);
            let h_dia = (2.0 * total_rad_depth).max(0.1);
            let d_dia = (2.0 * first_rad_cut).max(0.05);
            let u_allow = 0.05f64.min(h_dia * 0.2);
            if taper.abs() > 1e-6 {
                lines.push(format!(
                    "G71 X{} Z{} I{} B{infeed_angle}. D{} U{} H{} F{} {infeed_m} M73",
                    fmt_num(final_dia),
                    fmt_num(z_end),
                    fmt_num(taper),
                    fmt_num(d_dia),
                    fmt_num(u_allow),
                    fmt_num(h_dia),
                    fmt_num(pitch),
                ));
            } else {
                lines.push(format!(
                    "G71 X{} Z{} B{infeed_angle}. D{} U{} H{} F{} {infeed_m} M73",
                    fmt_num(final_dia),
                    fmt_num(z_end),
                    fmt_num(d_dia),
                    fmt_num(u_allow),
                    fmt_num(h_dia),
                    fmt_num(pitch),
                ));
            }
            modal.reset();
        }
        _ => {}
    }
}

fn emit_modal_rapid(lines: &mut Vec<String>, mv: &Move, modal: &mut LatheModalState) {
    let fx = mv.dia.map(fmt_num);
    let fz = mv.z.map(fmt_num);
    let mut axis_words: Vec<String> = Vec::new();
    if let Some(ref s) = fx {
        if modal.x.as_deref() != Some(s.as_str()) {
            axis_words.push(format!("X{s}"));
        }
    }
    if let Some(ref s) = fz {
        if modal.z.as_deref() != Some(s.as_str()) {
            axis_words.push(format!("Z{s}"));
        }
    }
    if !axis_words.is_empty() {
        let mut w: Vec<String> = Vec::new();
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

fn emit_modal_linear(lines: &mut Vec<String>, mv: &Move, modal: &mut LatheModalState) {
    let tnrc = mv
        .meta
        .get("tnrc")
        .and_then(|v| v.as_str())
        .filter(|s| matches!(*s, "G41" | "G42" | "G40"));
    let fx = mv.dia.map(fmt_num);
    let fz = mv.z.map(fmt_num);
    let mut axis_words: Vec<String> = Vec::new();
    if let Some(ref s) = fx {
        if modal.x.as_deref() != Some(s.as_str()) {
            axis_words.push(format!("X{s}"));
        }
    }
    if let Some(ref s) = fz {
        if modal.z.as_deref() != Some(s.as_str()) {
            axis_words.push(format!("Z{s}"));
        }
    }
    if tnrc.is_some() || !axis_words.is_empty() {
        let mut w: Vec<String> = Vec::new();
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

fn emit_modal_arc(lines: &mut Vec<String>, mv: &Move, modal: &mut LatheModalState, siemens_cr: bool) {
    let code_num = if mv.kind == "arc_cw" { 2u8 } else { 3u8 };
    let code = if code_num == 2 { "G02" } else { "G03" };
    let fx = mv.dia.map(fmt_num);
    let fz = mv.z.map(fmt_num);
    let x_changed = fx.as_ref().is_some_and(|s| modal.x.as_deref() != Some(s.as_str()));
    let z_changed = fz.as_ref().is_some_and(|s| modal.z.as_deref() != Some(s.as_str()));
    let force_xz = !x_changed && !z_changed;
    let mut w = vec![code.to_string()];
    if let Some(s) = fx {
        if x_changed || force_xz { w.push(format!("X{s}")); }
        modal.x = Some(s);
    }
    if let Some(s) = fz {
        if z_changed || force_xz { w.push(format!("Z{s}")); }
        modal.z = Some(s);
    }
    if let Some(r) = mv.r {
        if siemens_cr {
            w.push(format!("CR={}", fmt_num(r)));
        } else {
            w.push(format!("R{}", fmt_num(r)));
        }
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
