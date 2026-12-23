//! 5-Axis Milling Post-Processors for ClearNC (`mill_5axis`):
//! - `fanuc_5axis` / Fanuc 31i-B5 (`G68.2` + `G53.1` + `G69`, `G43.4 H..` + `G49`, `M11`/`M10`, `G93`/`G94`, optional `G05.1 Q1`/`Q0` & `trunnion_bc`/asymmetric AC remapping)
//! - `mitsubishi_m80_5axis`: Mitsubishi M80 5-Axis (`G68.2` + `G53.1` + `G69`, `G43.4 H..`, `G52 X0. Y0. Z0.`)
//! - `siemens_840d` / DMG MORI / Hermle: Siemens SINUMERIK 840D (`CYCLE800(...)` tilted work plane, `TRAORI`/`TRAFOOF`, `G93`/`G94`)
//! - `haas_umc750` / `haas_umc500`: Haas NGC 5-Axis (`G254`/`G255` DWO with origin baked into coordinates — strictly NO `G52`, `G234 H..` TCPC, `M10`–`M13` brakes, `G187`, `M88`/`M89` spindle interlock, native `G84`, `G53 G00 Z0.`)
//! - `okuma_mu5000v`: Okuma OSP-P300MA / P500 5-Axis (`$...MIN%`, `G15 H`, `G56 H`/`G53`, `CALL OO88`, `G169`/`G170`, `G131`/`G130`, `G71 Z..`+`G284`, `G30 P1`, `M51`, `M02`)

use std::collections::{BTreeMap, HashMap};

use crate::compiler_mill5::{g68_2_euler_zxz, work_plane_basis};
use crate::gcode_sanitize::{
    sanitize_comment_body, sanitize_lines_in_place, truncate_comment_body, wrap_comment_lines,
};
use crate::machines::{ControllerDialect, MachineProfile, RigidTapStyle};
use crate::motion::{
    tooling_map_from_pockets, MotionPlan, SourceMap, ToolSlot, ToolingMap, TraceEntry,
};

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

/// Sanitize comment text into strictly controller-safe uppercase 7-bit ASCII
/// with zero nested parens, zero macro brackets `[ ]`, and zero unsafe symbols.
fn comment(s: &str) -> String {
    let clean = sanitize_comment_body(s, ControllerDialect::MitsubishiM80);
    if clean.is_empty() {
        "CLEARNC".into()
    } else {
        truncate_comment_body(&clean, 70)
    }
}

fn okuma_wcs_h(wo: &str) -> u32 {
    let up = wo.trim().to_ascii_uppercase();
    if let Some(rest) = up.strip_prefix("G54.1") {
        if let Some(p_idx) = rest.find('P') {
            if let Ok(n) = rest[p_idx + 1..].trim().parse::<u32>() {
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

fn okuma_prog_filename(program_name: &str, setup_idx: usize) -> String {
    let mut base: String = program_name
        .chars()
        .filter(|c| c.is_ascii_alphanumeric())
        .map(|c| c.to_ascii_uppercase())
        .take(12)
        .collect();
    if base.is_empty() || base.as_bytes()[0].is_ascii_digit() {
        base.insert(0, 'P');
    }
    format!("${base}_S{setup_idx}.MIN%")
}

#[inline]
fn round3(v: f64) -> f64 {
    let r = (v * 1000.0).round() / 1000.0;
    if r == 0.0 { 0.0 } else { r }
}

#[inline]
fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn best_c_in_limits(c_raw: f64, prev_c: Option<f64>, c_lim: [f64; 2]) -> f64 {
    crate::surf3d_opt::shortest_rotary_angle_in_limits(c_raw, prev_c.unwrap_or(0.0), c_lim)
}

fn effective_c_limits(mv: &crate::motion::Move, machine: &MachineProfile) -> [f64; 2] {
    let mach_lim = if machine.kinematics.archetype == "trunnion_ab" {
        machine.kinematics.b_limits_deg.unwrap_or([-360.0, 360.0])
    } else {
        machine.kinematics.c_limits_deg.unwrap_or([-360.0, 360.0])
    };
    if let Some(arr) = mv.meta["c_limits_deg"].as_array() {
        if arr.len() == 2 {
            if let (Some(lo), Some(hi)) = (arr[0].as_f64(), arr[1].as_f64()) {
                return crate::surf3d_opt::intersect_rotary_limits(mach_lim, [lo, hi]);
            }
        }
    }
    mach_lim
}

/// Solved machine rotary angles `(a_deg, b_deg, c_deg)` and exact in-plane 2D rotation
/// `(cos_t, sin_t)` mapping ClearNC work-plane local coordinates `(lx, ly, lz)` into the
/// machine's solved basis `(u_m, v_m, w_m)` with `w_m == w_wp`.
#[derive(Debug, Clone, Copy)]
pub(crate) struct SolvedRotaryPlane {
    pub a_deg: f64,
    pub b_deg: f64,
    pub c_deg: f64,
    pub cos_t: f64,
    pub sin_t: f64,
    pub basis: ([f64; 3], [f64; 3], [f64; 3]),
}

/// Solve equivalent machine rotary angles `(a_m, b_m, c_m)` within `machine.kinematics` limits
/// such that `work_plane_basis(a_m, b_m, c_m).2 == work_plane_basis(a_deg, b_deg, c_deg).2`,
/// along with the exact in-plane rotation `(cos_t, sin_t)` preserving global geometry to `< 1e-12 mm`.
///
/// **Golden Lock Contract:** Callers MUST gate this strictly behind
/// `machine.kinematics.archetype == "trunnion_bc" || machine.kinematics.archetype == "trunnion_ab" || machine.options.remap_rotary_to_limits`
/// so legacy `trunnion_ac` machines remain 100% byte-for-byte identical.
#[cfg(test)]
pub(crate) fn solve_rotary_for_machine(
    machine: &MachineProfile,
    a_deg: f64,
    b_deg: f64,
    c_deg: f64,
    prev_c: Option<f64>,
) -> SolvedRotaryPlane {
    let c_lim = if machine.kinematics.archetype == "trunnion_ab" {
        machine.kinematics.b_limits_deg.unwrap_or([-360.0, 360.0])
    } else {
        machine.kinematics.c_limits_deg.unwrap_or([-360.0, 360.0])
    };
    solve_rotary_for_machine_with_c_limits(machine, a_deg, b_deg, c_deg, prev_c, c_lim)
}

pub(crate) fn solve_rotary_for_machine_with_c_limits(
    machine: &MachineProfile,
    a_deg: f64,
    b_deg: f64,
    c_deg: f64,
    prev_c: Option<f64>,
    c_lim: [f64; 2],
) -> SolvedRotaryPlane {
    let (u_wp, _v_wp, w_wp) = work_plane_basis(a_deg, b_deg, c_deg);

    let (a_raw, b_raw, c_raw) = match machine.kinematics.archetype.as_str() {
        "trunnion_bc" | "head_table_bc" => {
            let b_lim = machine.kinematics.b_limits_deg.unwrap_or([-120.0, 120.0]);
            if a_deg.abs() <= 1e-4
                && b_deg >= b_lim[0] - 1e-4
                && b_deg <= b_lim[1] + 1e-4
                && c_deg >= c_lim[0] - 1e-4
                && c_deg <= c_lim[1] + 1e-4
                && prev_c.is_none()
            {
                (0.0, b_deg, c_deg)
            } else if w_wp[2] >= 1.0 - 1e-9 {
                (0.0, 0.0, 0.0)
            } else if w_wp[2] <= -1.0 + 1e-9 {
                let bm = if 180.0 <= b_lim[1] + 1e-4 { 180.0 } else { -180.0 };
                (0.0, bm, 0.0)
            } else {
                let b_pos = w_wp[2].clamp(-1.0, 1.0).acos().to_degrees();
                let c_pos = best_c_in_limits(w_wp[1].atan2(w_wp[0]).to_degrees(), prev_c, c_lim);
                let b_neg = -b_pos;
                let c_neg = best_c_in_limits(c_pos + 180.0, prev_c, c_lim);
                let pos_ok = b_pos >= b_lim[0] - 1e-4 && b_pos <= b_lim[1] + 1e-4;
                let neg_ok = b_neg >= b_lim[0] - 1e-4 && b_neg <= b_lim[1] + 1e-4;
                if pos_ok && neg_ok {
                    // Prefer positive B (standard BC trunnion solution), unless original was already negative B
                    if a_deg.abs() <= 1e-4 && b_deg < -1e-4 {
                        (0.0, b_neg, c_neg)
                    } else {
                        (0.0, b_pos, c_pos)
                    }
                } else if pos_ok {
                    (0.0, b_pos, c_pos)
                } else if neg_ok {
                    (0.0, b_neg, c_neg)
                } else {
                    (0.0, b_pos.clamp(b_lim[0], b_lim[1]), c_pos)
                }
            }
        }
        _ => {
            // trunnion_ac (and default)
            let a_lim = machine.kinematics.a_limits_deg.unwrap_or([-120.0, 120.0]);
            if b_deg.abs() <= 1e-4
                && a_deg >= a_lim[0] - 1e-4
                && a_deg <= a_lim[1] + 1e-4
                && c_deg >= c_lim[0] - 1e-4
                && c_deg <= c_lim[1] + 1e-4
                && prev_c.is_none()
            {
                (a_deg, 0.0, c_deg)
            } else if w_wp[2] >= 1.0 - 1e-9 {
                (0.0, 0.0, 0.0)
            } else if w_wp[2] <= -1.0 + 1e-9 {
                let am = if -180.0 >= a_lim[0] - 1e-4 { -180.0 } else { 180.0 };
                (am, 0.0, 0.0)
            } else {
                let a_pos = w_wp[2].clamp(-1.0, 1.0).acos().to_degrees();
                let c_pos = best_c_in_limits(w_wp[0].atan2(-w_wp[1]).to_degrees(), prev_c, c_lim);
                let a_neg = -a_pos;
                let c_neg = best_c_in_limits(c_pos + 180.0, prev_c, c_lim);
                let pos_ok = a_pos >= a_lim[0] - 1e-4 && a_pos <= a_lim[1] + 1e-4;
                let neg_ok = a_neg >= a_lim[0] - 1e-4 && a_neg <= a_lim[1] + 1e-4;
                if pos_ok && neg_ok {
                    if a_deg < -1e-4 {
                        (a_neg, 0.0, c_neg)
                    } else {
                        (a_pos, 0.0, c_pos)
                    }
                } else if neg_ok {
                    (a_neg, 0.0, c_neg)
                } else if pos_ok {
                    (a_pos, 0.0, c_pos)
                } else {
                    (a_neg.clamp(a_lim[0], a_lim[1]), 0.0, c_neg)
                }
            }
        }
    };

    // Round solved angles to 3 decimal places (matching posted G-code precision) before building basis_m.
    let a_m = round3(a_raw);
    let b_m = round3(b_raw);
    let c_m = round3(c_raw);
    let basis = work_plane_basis(a_m, b_m, c_m);
    let cos_t = dot3(u_wp, basis.0);
    let sin_t = dot3(u_wp, basis.1);

    SolvedRotaryPlane {
        a_deg: a_m,
        b_deg: b_m,
        c_deg: c_m,
        cos_t,
        sin_t,
        basis,
    }
}

/// Active work-plane coordinate transform from ClearNC local frame `(lx, ly, lz)`
/// into the posted machine work-plane frame (in-plane rotation + optional Haas DWO baked origin shift).
#[derive(Debug, Clone, Copy)]
struct ActivePlaneTransform {
    active: bool,
    cos_t: f64,
    sin_t: f64,
    dx: f64,
    dy: f64,
    dz: f64,
}

impl ActivePlaneTransform {
    const fn identity() -> Self {
        Self {
            active: false,
            cos_t: 1.0,
            sin_t: 0.0,
            dx: 0.0,
            dy: 0.0,
            dz: 0.0,
        }
    }

    #[inline]
    fn is_nontrivial(&self) -> bool {
        self.active
            && ((self.cos_t - 1.0).abs() > 1e-9
                || self.sin_t.abs() > 1e-9
                || self.dx.abs() > 1e-9
                || self.dy.abs() > 1e-9
                || self.dz.abs() > 1e-9)
    }

    #[inline]
    fn map_xyz(&self, px: Option<f64>, py: Option<f64>, pz: Option<f64>) -> (Option<f64>, Option<f64>, Option<f64>) {
        if !self.is_nontrivial() {
            return (px, py, pz);
        }
        let lx = px.unwrap_or(0.0);
        let ly = py.unwrap_or(0.0);
        let mx = lx * self.cos_t - ly * self.sin_t + self.dx;
        let my = lx * self.sin_t + ly * self.cos_t + self.dy;
        let mz = pz.map(|z| z + self.dz);
        (Some(mx), Some(my), mz)
    }

    #[inline]
    fn map_ij(&self, pi: Option<f64>, pj: Option<f64>) -> (Option<f64>, Option<f64>) {
        if !self.active || ((self.cos_t - 1.0).abs() <= 1e-9 && self.sin_t.abs() <= 1e-9) {
            return (pi, pj);
        }
        if pi.is_none() && pj.is_none() {
            return (None, None);
        }
        let li = pi.unwrap_or(0.0);
        let lj = pj.unwrap_or(0.0);
        (
            Some(li * self.cos_t - lj * self.sin_t),
            Some(li * self.sin_t + lj * self.cos_t),
        )
    }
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

fn fmt_mill5_prove_banner(is_siemens: bool) -> String {
    const BANNER: &str =
        "=== FIRST-ARTICLE PROVING MODE: M01 ACTIVE, CHECK DTG BEFORE Z APPROACH ===";
    if is_siemens {
        format!("; {BANNER}")
    } else {
        format!("({BANNER})")
    }
}

fn fmt_mill5_prove_z_check(is_siemens: bool, z_target_mm: f64) -> String {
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

#[allow(clippy::too_many_arguments)]
fn emit_mill5_safe_restart_header(
    lines: &mut Vec<String>,
    n_block: &mut u32,
    step_index: usize,
    step_title: &str,
    tool_name: &str,
    pk: usize,
    wo: &str,
    wcs_h: u32,
    is_siemens: bool,
    is_haas: bool,
    is_okuma: bool,
    is_m80: bool,
    is_trunnion_bc: bool,
    is_trunnion_ab: bool,
    unclamp_b: &str,
    clamp_b: &str,
    unclamp_c: Option<&str>,
    clamp_c: Option<&str>,
) {
    let rot_zero = if is_trunnion_bc {
        "G00 B0. C0."
    } else if is_trunnion_ab {
        "G00 A0. B0."
    } else {
        "G00 A0. C0."
    };
    let (haas_ax1, haas_ax2) = if is_trunnion_ab {
        ("A-AXIS", "B-AXIS")
    } else {
        ("B-AXIS", "C-AXIS")
    };
    let n = *n_block;
    *n_block += 100;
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
    let tool_lbl = if is_siemens || is_okuma {
        format!("T{pk} {}", comment(tool_name))
    } else {
        format!("T{pk:02} {}", comment(tool_name))
    };
    let banner = format!("SAFE RESTART N{n} - {step_lbl} - TOOL {tool_lbl}");
    if is_siemens {
        lines.push(format!("; {banner}"));
        lines.push(format!("N{n} G17 G40 G90 G71 G94"));
        lines.push(wo.to_string());
        lines.push("TRAFOOF".into());
        lines.push("CYCLE800()".into());
        lines.push("M05".into());
        lines.push("SUPA G00 Z0. D0".into());
        lines.push(rot_zero.into());
        lines.push(format!("M01 ; OPTIONAL STOP - SAFE RESTART N{n}"));
    } else if is_haas {
        lines.push(format!("({banner})"));
        lines.push(format!("N{n} G17 G21 G40 G49 G80 G90 G94"));
        lines.push("G255 (CANCEL HAAS DWO)".into());
        lines.push(wo.to_string());
        lines.push("M05".into());
        lines.push("G53 G00 Z0.".into());
        lines.push(format!("{unclamp_b} (UNCLAMP {haas_ax1} BRAKE)"));
        if let Some(uc) = unclamp_c {
            lines.push(format!("{uc} (UNCLAMP {haas_ax2} BRAKE)"));
        }
        lines.push(rot_zero.into());
        lines.push(format!("{clamp_b} (CLAMP {haas_ax1} BRAKE)"));
        if let Some(cc) = clamp_c {
            lines.push(format!("{cc} (CLAMP {haas_ax2} BRAKE)"));
        }
        lines.push(format!("M01 (OPTIONAL STOP - SAFE RESTART N{n})"));
    } else if is_okuma {
        lines.push(format!("({banner})"));
        lines.push(format!("N{n} G17 G40 G80 G90 G94"));
        lines.push(format!("G15 H{wcs_h}"));
        lines.push("G170 (CANCEL OKUMA 5-AXIS TCP)".into());
        lines.push("G53 (CANCEL TOOL LENGTH OFFSET)".into());
        lines.push("CALL OO88 (CANCEL 3D COORDINATE CONVERSION)".into());
        lines.push("M05".into());
        lines.push("G30 P1".into());
        lines.push(rot_zero.into());
        lines.push(format!("M01 (OPTIONAL STOP - SAFE RESTART N{n})"));
    } else {
        lines.push(format!("({banner})"));
        lines.push(format!("N{n} G17 G21 G40 G49 G80 G90 G94"));
        lines.push("G69 (CANCEL TILTED WORK PLANE)".into());
        if is_m80 {
            lines.push("G52 X0. Y0. Z0.".into());
        }
        lines.push(wo.to_string());
        lines.push("M05".into());
        lines.push("G91 G28 Z0.".into());
        lines.push("G90".into());
        lines.push(format!("{unclamp_b} (UNCLAMP ROTARY BRAKES)"));
        lines.push(rot_zero.into());
        lines.push(format!("{clamp_b} (CLAMP ROTARY BRAKES)"));
        lines.push(format!("M01 (OPTIONAL STOP - SAFE RESTART N{n})"));
    }
}

pub fn post_mill5(
    plan: &MotionPlan,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    program_number: u32,
) -> Result<(BTreeMap<String, String>, SourceMap), String> {
    let tmap = tooling_map.map(tooling_map_from_pockets);
    post_mill5_with_tooling_map(plan, controller, tmap.as_ref(), program_number)
}

pub fn post_mill5_with_tooling_map(
    plan: &MotionPlan,
    controller: &str,
    tooling_map: Option<&ToolingMap>,
    program_number: u32,
) -> Result<(BTreeMap<String, String>, SourceMap), String> {
    post_mill5_with_options(
        plan,
        controller,
        tooling_map,
        program_number,
        &crate::motion::Mill5PostOptions::default(),
    )
}

pub fn post_mill5_with_options(
    plan: &MotionPlan,
    controller: &str,
    tooling_map: Option<&ToolingMap>,
    program_number: u32,
    opts: &crate::motion::Mill5PostOptions,
) -> Result<(BTreeMap<String, String>, SourceMap), String> {
    let machine = crate::machines::resolve_machine_for_flavor(controller, "mill_5axis")?;
    let is_siemens = machine.dialect == ControllerDialect::Siemens840d;
    let is_haas = machine.dialect == ControllerDialect::HaasNgc;
    let is_okuma = machine.dialect == ControllerDialect::OkumaOsp;
    let is_m80 = machine.options.emit_g52_reset;
    let is_trunnion_bc = machine.kinematics.archetype == "trunnion_bc";
    let is_trunnion_ab = machine.kinematics.archetype == "trunnion_ab";
    let use_rotary_solver = is_trunnion_bc || is_trunnion_ab || machine.options.remap_rotary_to_limits;
    let rot_zero_cmd = if is_trunnion_bc {
        "G00 B0. C0."
    } else if is_trunnion_ab {
        "G00 A0. B0."
    } else {
        "G00 A0. C0."
    };
    let (haas_ax1, haas_ax2) = if is_trunnion_ab {
        ("A-AXIS", "B-AXIS")
    } else {
        ("B-AXIS", "C-AXIS")
    };
    let tsc_on = machine.options.tsc_on_mcode.as_deref();
    let tsc_off = machine.options.tsc_off_mcode.as_deref();
    let air_on = machine.options.air_on_mcode.as_deref();
    let air_off = machine.options.air_off_mcode.as_deref();
    let prestage_next = machine.options.prestage_next_tool;
    let unclamp_b = machine
        .options
        .rotary_unclamp_mcode
        .as_deref()
        .unwrap_or("M11");
    let clamp_b = machine
        .options
        .rotary_clamp_mcode
        .as_deref()
        .unwrap_or("M10");
    let unclamp_c = machine.options.c_axis_unclamp_mcode.as_deref();
    let clamp_c = machine.options.c_axis_clamp_mcode.as_deref();

    let slot_map: HashMap<String, ToolSlot> = plan.resolve_tool_slot_map(tooling_map);
    let pocket_map: HashMap<String, usize> = slot_map
        .iter()
        .map(|(t, slot)| (t.clone(), slot.tool_number))
        .collect();

    let emit_safe_restart = opts.safe_restart || opts.prove_mode;
    let emit_tape_percent = machine.dialect.resolve_include_tape_percent(opts.include_tape_percent);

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
        let wcs_h = okuma_wcs_h(&wo);

        if is_siemens {
            lines.push(format!("; CLEARNC 5-AXIS {} - {}", comment(&plan.program_name), comment(&setup.title)));
            lines.push(format!("; CONTROLLER: {} | MATERIAL: {}", comment(&machine.header_label()), comment(&plan.material)));
            if opts.prove_mode {
                lines.push(fmt_mill5_prove_banner(true));
            }
            for note in &setup.datum_comments {
                lines.extend(wrap_comment_lines(note, machine.dialect));
            }
            crate::post_mill3::emit_mill_tool_referencing_summary(&mut lines, setup, &slot_map, true);
            for hook in &machine.hooks.program_header_lines {
                lines.push(hook.clone());
            }
            lines.push(format!("G17 G40 G90 G71 G94 {wo}"));
            lines.push("TRAFOOF".into());
            lines.push("CYCLE800()".into());
        } else if is_haas {
            if emit_tape_percent {
                lines.push("%".into());
            }
            lines.push(format!(
                "O{prog_no:05} ({} - {})",
                comment(&plan.program_name),
                comment(&setup.title)
            ));
            lines.push(format!(
                "(CLEARNC 5-AXIS / CONTROLLER: {} / MATERIAL: {})",
                comment(&machine.header_label()),
                comment(&plan.material)
            ));
            if opts.prove_mode {
                lines.push(fmt_mill5_prove_banner(false));
            }
            for note in &setup.datum_comments {
                lines.extend(wrap_comment_lines(note, machine.dialect));
            }
            crate::post_mill3::emit_mill_tool_referencing_summary(&mut lines, setup, &slot_map, false);
            for hook in &machine.hooks.program_header_lines {
                lines.push(hook.clone());
            }
            lines.push("G17 G21 G40 G49 G80 G90 G94".into());
            lines.push("G255 (CANCEL HAAS DWO)".into());
            lines.push("G187 (RESET HAAS SMOOTHING)".into());
            lines.push("G53 G00 Z0.".into());
            lines.push(wo.clone());
        } else if is_okuma {
            lines.push(okuma_prog_filename(&plan.program_name, setup.index));
            lines.push(format!(
                "O{prog_no:04} ({} - {})",
                comment(&plan.program_name),
                comment(&setup.title)
            ));
            lines.push(format!(
                "(CLEARNC 5-AXIS / CONTROLLER: {} / MATERIAL: {})",
                comment(&machine.header_label()),
                comment(&plan.material)
            ));
            if opts.prove_mode {
                lines.push(fmt_mill5_prove_banner(false));
            }
            for note in &setup.datum_comments {
                lines.extend(wrap_comment_lines(note, machine.dialect));
            }
            crate::post_mill3::emit_mill_tool_referencing_summary(&mut lines, setup, &slot_map, false);
            for hook in &machine.hooks.program_header_lines {
                lines.push(hook.clone());
            }
            lines.push("G17 G40 G80 G90 G94".into());
            lines.push(format!("G15 H{wcs_h} (OKUMA WORK COORDINATE SYSTEM {wcs_h})"));
            lines.push("G130 (ENSURE SUPER-NURBS OFF)".into());
            lines.push("G170 (ENSURE 5-AXIS TCP OFF)".into());
            lines.push("G53 (CANCEL TOOL LENGTH OFFSET)".into());
            lines.push("CALL OO88 (CANCEL 3D COORDINATE CONVERSION)".into());
            lines.push("G30 P1".into());
        } else {
            if emit_tape_percent {
                lines.push("%".into());
            }
            lines.push(format!(
                "O{prog_no:04} ({} - {})",
                comment(&plan.program_name),
                comment(&setup.title)
            ));
            lines.push(format!(
                "(CLEARNC 5-AXIS / CONTROLLER: {} / MATERIAL: {})",
                comment(&machine.header_label()),
                comment(&plan.material)
            ));
            if opts.prove_mode {
                lines.push(fmt_mill5_prove_banner(false));
            }
            for note in &setup.datum_comments {
                lines.extend(wrap_comment_lines(note, machine.dialect));
            }
            crate::post_mill3::emit_mill_tool_referencing_summary(&mut lines, setup, &slot_map, false);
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
        let mut active_slot = ToolSlot::simple(1);
        let mut h_active = false;
        let mut twp_active = false;
        let mut rtcp_active = false;
        let mut g93_active = false;
        let mut canned_active = false;
        let mut smoothing_active: Option<crate::cycle_opt::SmoothingCommands> = None;
        let mut tsc_active = false;
        let mut air_active = false;
        let mut mist_active = false;
        let mut active_rpm: i64 = 6000;
        let mut active_spindle_dir: &'static str = "M03";
        let mut spindle_running = false;
        let mut active_xform = ActivePlaneTransform::identity();
        let mut cur_c_deg: Option<f64> = Some(0.0);
        let mut rtcp_prev_c: Option<f64> = None;
        let mut rtcp_c_lim: [f64; 2] = machine.kinematics.c_limits_deg.unwrap_or([-360.0, 360.0]);
        let mut modal = Mill5ModalState::default();
        let mut next_restart_n: u32 = 100;
        let mut need_prove_z_check = false;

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

        let cancel_smoothing =
            |lines: &mut Vec<String>,
             smoothing_active: &mut Option<crate::cycle_opt::SmoothingCommands>| {
                if let Some(prev_sm) = smoothing_active.take() {
                    lines.push(prev_sm.off_cmd);
                }
            };
        let sync_smoothing =
            |lines: &mut Vec<String>,
             smoothing_active: &mut Option<crate::cycle_opt::SmoothingCommands>,
             mv: &crate::motion::Move| {
                let desired_sm = crate::cycle_opt::desired_smoothing_for_move(mv, &machine);
                match (&*smoothing_active, desired_sm) {
                    (Some(_), None) => {
                        if let Some(prev_sm) = smoothing_active.take() {
                            lines.push(prev_sm.off_cmd);
                        }
                    }
                    (None, Some(cmd)) => {
                        lines.push(cmd.on_cmd.clone());
                        *smoothing_active = Some(cmd);
                    }
                    (Some(cur), Some(cmd)) if cur.on_cmd != cmd.on_cmd => {
                        lines.push(cmd.on_cmd.clone());
                        *smoothing_active = Some(cmd);
                    }
                    _ => {}
                }
            };

        for (mv_idx, mv) in setup.moves.iter().enumerate() {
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

            if let Some(auto_note) = mv.meta["auto_params_summary"].as_str() {
                let body = auto_note.strip_prefix("AUTO: ").unwrap_or(auto_note).replace('%', "PCT");
                if is_siemens {
                    lines.push(format!("; AUTO: {}", comment(&body)));
                } else {
                    lines.push(format!("(AUTO: {})", comment(&body)));
                }
            }

            match mv.kind.as_str() {
                "tool_change" => {
                    let tn = mv.tool_name.as_deref().unwrap_or("tool");
                    let slot = slot_map.get(tn).copied().unwrap_or_else(|| ToolSlot::simple(1));
                    let pk = slot.tool_number;
                    active_pocket = pk;
                    active_slot = slot;
                    cancel_smoothing(&mut lines, &mut smoothing_active);
                    if g93_active {
                        lines.push("G94".into());
                        g93_active = false;
                    }
                    if rtcp_active {
                        if is_okuma {
                            lines.push("G170 (CANCEL OKUMA 5-AXIS TCP)".into());
                            lines.push("G53 (CANCEL TOOL LENGTH OFFSET)".into());
                        } else {
                            lines.push(if is_siemens { "TRAFOOF".into() } else { "G49".into() });
                        }
                        rtcp_active = false;
                        h_active = false;
                    }
                    if twp_active {
                        if is_haas {
                            if h_active {
                                lines.push("G49".into());
                                h_active = false;
                            }
                            lines.push("G255 (CANCEL HAAS DWO)".into());
                        } else if is_okuma {
                            if h_active {
                                lines.push("G53 (CANCEL TOOL LENGTH OFFSET)".into());
                                h_active = false;
                            }
                            lines.push("CALL OO88 (CANCEL 3D COORDINATE CONVERSION)".into());
                        } else {
                            lines.push(if is_siemens { "CYCLE800()".into() } else { "G69".into() });
                        }
                        twp_active = false;
                        active_xform = ActivePlaneTransform::identity();
                    }
                    if is_siemens {
                        if air_active {
                            if let Some(off) = air_off {
                                if off != "M09" {
                                    lines.push(format!("{off} ; AIR BLAST OFF"));
                                }
                            }
                            air_active = false;
                        }
                        mist_active = false;
                        if emit_safe_restart {
                            emit_mill5_safe_restart_header(
                                &mut lines,
                                &mut next_restart_n,
                                mv.step_index,
                                &mv.step_title,
                                tn,
                                pk,
                                &wo,
                                wcs_h,
                                true,
                                false,
                                false,
                                is_m80,
                                is_trunnion_bc,
                                is_trunnion_ab,
                                unclamp_b,
                                clamp_b,
                                unclamp_c,
                                clamp_c,
                            );
                            spindle_running = false;
                            cur_c_deg = Some(0.0);
                            rtcp_prev_c = None;
                        } else {
                            lines.push("SUPA G00 Z0. D0".into());
                        }
                        lines.push(format!("T{pk} M06 ; {}", comment(tn)));
                        lines.push("D1".into());
                        h_active = true;
                    } else if is_haas {
                        if h_active {
                            lines.push("G49".into());
                            h_active = false;
                        }
                        if tsc_active {
                            if let Some(off) = tsc_off {
                                lines.push(format!("{off} (THROUGH-SPINDLE COOLANT OFF)"));
                            }
                            tsc_active = false;
                        }
                        if air_active {
                            if let Some(off) = air_off {
                                if off != "M09" {
                                    lines.push(format!("{off} (AIR BLAST OFF)"));
                                }
                            }
                            air_active = false;
                        }
                        mist_active = false;
                        if emit_safe_restart {
                            emit_mill5_safe_restart_header(
                                &mut lines,
                                &mut next_restart_n,
                                mv.step_index,
                                &mv.step_title,
                                tn,
                                pk,
                                &wo,
                                wcs_h,
                                false,
                                true,
                                false,
                                is_m80,
                                is_trunnion_bc,
                                is_trunnion_ab,
                                unclamp_b,
                                clamp_b,
                                unclamp_c,
                                clamp_c,
                            );
                            cur_c_deg = Some(0.0);
                            rtcp_prev_c = None;
                        }
                        for hook in &machine.hooks.tool_change_prefix_lines {
                            lines.push(hook.clone());
                        }
                        if !emit_safe_restart {
                            lines.push("G53 G00 Z0.".into());
                        }
                        lines.push(format!("T{pk:02} M06 ({})", comment(tn)));
                        spindle_running = false;
                        if prestage_next {
                            if let Some(next_pk) = setup.moves[mv_idx + 1..]
                                .iter()
                                .find(|m| m.kind == "tool_change")
                                .and_then(|m| m.tool_name.as_deref())
                                .and_then(|n| pocket_map.get(n).copied())
                                .filter(|&npk| npk != pk)
                            {
                                lines.push(format!("T{next_pk:02} (PRE-STAGE NEXT {} TOOL)", machine.kinematics.taper));
                            }
                        }
                        lines.push(wo.clone());
                    } else if is_okuma {
                        if h_active {
                            lines.push("G53 (CANCEL TOOL LENGTH OFFSET)".into());
                            h_active = false;
                        }
                        if air_active {
                            if let Some(off) = air_off {
                                if off != "M09" {
                                    lines.push(format!("{off} (AIR BLAST OFF)"));
                                }
                            }
                            air_active = false;
                        }
                        mist_active = false;
                        if emit_safe_restart {
                            emit_mill5_safe_restart_header(
                                &mut lines,
                                &mut next_restart_n,
                                mv.step_index,
                                &mv.step_title,
                                tn,
                                pk,
                                &wo,
                                wcs_h,
                                false,
                                false,
                                true,
                                is_m80,
                                is_trunnion_bc,
                                is_trunnion_ab,
                                unclamp_b,
                                clamp_b,
                                unclamp_c,
                                clamp_c,
                            );
                            spindle_running = false;
                            cur_c_deg = Some(0.0);
                            rtcp_prev_c = None;
                        }
                        for hook in &machine.hooks.tool_change_prefix_lines {
                            lines.push(hook.clone());
                        }
                        if !emit_safe_restart {
                            lines.push("G30 P1".into());
                        }
                        lines.push(format!("T{pk} M06 ({})", comment(tn)));
                        if prestage_next {
                            if let Some(next_pk) = setup.moves[mv_idx + 1..]
                                .iter()
                                .find(|m| m.kind == "tool_change")
                                .and_then(|m| m.tool_name.as_deref())
                                .and_then(|n| pocket_map.get(n).copied())
                                .filter(|&npk| npk != pk)
                            {
                                lines.push(format!("T{next_pk} (PRE-STAGE NEXT {} TOOL)", machine.kinematics.taper));
                            }
                        }
                        lines.push(format!("G15 H{wcs_h}"));
                    } else {
                        if h_active {
                            lines.push("G49".into());
                            h_active = false;
                        }
                        if air_active {
                            if let Some(off) = air_off {
                                if off != "M09" {
                                    lines.push(format!("{off} (AIR BLAST OFF)"));
                                }
                            }
                            air_active = false;
                        }
                        mist_active = false;
                        if emit_safe_restart {
                            emit_mill5_safe_restart_header(
                                &mut lines,
                                &mut next_restart_n,
                                mv.step_index,
                                &mv.step_title,
                                tn,
                                pk,
                                &wo,
                                wcs_h,
                                false,
                                false,
                                false,
                                is_m80,
                                is_trunnion_bc,
                                is_trunnion_ab,
                                unclamp_b,
                                clamp_b,
                                unclamp_c,
                                clamp_c,
                            );
                            spindle_running = false;
                            cur_c_deg = Some(0.0);
                            rtcp_prev_c = None;
                        }
                        for hook in &machine.hooks.tool_change_prefix_lines {
                            lines.push(hook.clone());
                        }
                        if !emit_safe_restart {
                            lines.push("G91 G28 Z0.".into());
                            lines.push("G90".into());
                        }
                        lines.push(format!("T{pk:02} M06 ({})", comment(tn)));
                        if prestage_next {
                            if let Some(next_pk) = setup.moves[mv_idx + 1..]
                                .iter()
                                .find(|m| m.kind == "tool_change")
                                .and_then(|m| m.tool_name.as_deref())
                                .and_then(|n| pocket_map.get(n).copied())
                                .filter(|&npk| npk != pk)
                            {
                                lines.push(format!("T{next_pk:02} (PRE-STAGE NEXT {} TOOL)", machine.kinematics.taper));
                            }
                        }
                        lines.push(wo.clone());
                    }
                    if opts.prove_mode {
                        need_prove_z_check = true;
                    }
                    modal.reset();
                }
                "spindle" => {
                    if mv.spindle_dir.as_deref() == Some("stop") {
                        lines.push("M05".into());
                        spindle_running = false;
                        continue;
                    }
                    let rpm = mv.spindle_rpm.unwrap_or(6000.0).round() as i64;
                    let m = if mv.spindle_dir.as_deref() == Some("ccw") { "M04" } else { "M03" };
                    active_rpm = rpm;
                    active_spindle_dir = m;
                    // On Haas NGC, M88 stops the spindle; if the immediately following move enables TSC (M88),
                    // defer S.. M03 until right after M88 so spindle start always follows M88 cleanly.
                    let next_is_haas_tsc = is_haas
                        && tsc_on == Some("M88")
                        && setup.moves.get(mv_idx + 1).is_some_and(|nxt| {
                            nxt.kind == "coolant"
                                && matches!(nxt.coolant.as_deref(), Some("through_spindle" | "tsc"))
                        });
                    if !next_is_haas_tsc {
                        lines.push(format!("S{rpm} {m}"));
                        spindle_running = true;
                    }
                }
                "coolant" => {
                    let c = mv.coolant.as_deref().unwrap_or("flood");
                    if c == "off" {
                        lines.push("M09".into());
                        mist_active = false;
                        if tsc_active {
                            if let Some(off) = tsc_off {
                                if off != "M09" {
                                    lines.push(format!("{off} (THROUGH-SPINDLE COOLANT OFF)"));
                                    if is_haas && off == "M89" {
                                        spindle_running = false;
                                    }
                                }
                            }
                            tsc_active = false;
                        }
                        if air_active {
                            if let Some(off) = air_off {
                                if off != "M09" {
                                    lines.push(format!("{off} (AIR BLAST OFF)"));
                                }
                            }
                            air_active = false;
                        }
                    } else if is_okuma && c == "tsc_low" {
                        lines.push("M50 (THROUGH-SPINDLE COOLANT LOW ON)".into());
                        tsc_active = true;
                    } else if matches!(c, "through_spindle" | "tsc") && tsc_on.is_some() {
                        if air_active {
                            if let Some(off) = air_off {
                                if off != "M09" {
                                    lines.push(format!("{off} (AIR BLAST OFF)"));
                                } else {
                                    lines.push("M09".into());
                                }
                            } else {
                                lines.push("M09".into());
                            }
                            air_active = false;
                        }
                        if mist_active {
                            lines.push("M09".into());
                            mist_active = false;
                        }
                        let on_code = tsc_on.unwrap();
                        lines.push(format!("{on_code} (THROUGH-SPINDLE COOLANT ON)"));
                        tsc_active = true;
                        if is_haas && on_code == "M88" {
                            // M88 stops spindle on Haas NGC — always start/restart spindle immediately after M88.
                            lines.push(format!("S{active_rpm} {active_spindle_dir}"));
                            spindle_running = true;
                        }
                    } else if c == "air" {
                        if tsc_active {
                            if let Some(off) = tsc_off {
                                if off != "M09" {
                                    lines.push(format!("{off} (THROUGH-SPINDLE COOLANT OFF)"));
                                    if is_haas && off == "M89" {
                                        spindle_running = false;
                                    }
                                } else {
                                    lines.push("M09".into());
                                }
                            } else {
                                lines.push("M09".into());
                            }
                            tsc_active = false;
                        }
                        if mist_active {
                            lines.push("M09".into());
                            mist_active = false;
                        }
                        let on_code = air_on.unwrap_or("M07");
                        if is_siemens {
                            lines.push(format!("{on_code} ; AIR BLAST ON"));
                        } else {
                            lines.push(format!("{on_code} (AIR BLAST ON)"));
                        }
                        air_active = true;
                    } else if c == "mist" {
                        if tsc_active {
                            if let Some(off) = tsc_off {
                                if off != "M09" {
                                    lines.push(format!("{off} (THROUGH-SPINDLE COOLANT OFF)"));
                                    if is_haas && off == "M89" {
                                        spindle_running = false;
                                    }
                                } else {
                                    lines.push("M09".into());
                                }
                            } else {
                                lines.push("M09".into());
                            }
                            tsc_active = false;
                        }
                        if air_active {
                            if let Some(off) = air_off {
                                if off != "M09" {
                                    lines.push(format!("{off} (AIR BLAST OFF)"));
                                } else {
                                    lines.push("M09".into());
                                }
                            } else {
                                lines.push("M09".into());
                            }
                            air_active = false;
                        }
                        if is_siemens {
                            lines.push("M07 ; MIST COOLANT ON".into());
                        } else {
                            lines.push("M07 (MIST COOLANT ON)".into());
                        }
                        mist_active = true;
                    } else {
                        if tsc_active {
                            if let Some(off) = tsc_off {
                                if off != "M09" {
                                    lines.push(format!("{off} (THROUGH-SPINDLE COOLANT OFF)"));
                                    if is_haas && off == "M89" {
                                        spindle_running = false;
                                    }
                                }
                            }
                            tsc_active = false;
                        }
                        if air_active {
                            if let Some(off) = air_off {
                                if off != "M09" {
                                    lines.push(format!("{off} (AIR BLAST OFF)"));
                                }
                            }
                            air_active = false;
                        }
                        mist_active = false;
                        lines.push("M08".into());
                    }
                }
                "work_plane_on" => {
                    let wname = mv.meta["name"].as_str().unwrap_or("PLANE");
                    let ox = mv.meta["origin"][0].as_f64().unwrap_or(0.0);
                    let oy = mv.meta["origin"][1].as_f64().unwrap_or(0.0);
                    let oz = mv.meta["origin"][2].as_f64().unwrap_or(0.0);
                    let a = mv.meta["tilt_a_deg"].as_f64().unwrap_or(0.0);
                    let b = mv.meta["tilt_b_deg"].as_f64().unwrap_or(0.0);
                    let c = mv.meta["rotate_c_deg"].as_f64().unwrap_or(0.0);

                    cancel_smoothing(&mut lines, &mut smoothing_active);

                    let c_lim = effective_c_limits(mv, &machine);
                    let (a_m, b_m, c_m, cos_t, sin_t, basis_m) = if use_rotary_solver {
                        let solved = solve_rotary_for_machine_with_c_limits(
                            &machine, a, b, c, cur_c_deg, c_lim,
                        );
                        (
                            solved.a_deg,
                            solved.b_deg,
                            solved.c_deg,
                            solved.cos_t,
                            solved.sin_t,
                            solved.basis,
                        )
                    } else {
                        let c_opt = round3(crate::surf3d_opt::shortest_rotary_angle_in_limits(
                            c,
                            cur_c_deg.unwrap_or(0.0),
                            c_lim,
                        ));
                        (a, b, c_opt, 1.0, 0.0, work_plane_basis(a, b, c_opt))
                    };
                    cur_c_deg = Some(c_m);

                    if is_siemens {
                        lines.push("SUPA G00 Z0.".into());
                        lines.push(format!(
                            "; WORK PLANE {} A={} B={} C={}",
                            comment(wname),
                            fmt_num(a_m),
                            fmt_num(b_m),
                            fmt_num(c_m)
                        ));
                        // _MODE 27: axis by axis, rotating about Z, then the new Y, then the new X,
                        // which is ClearNC's R = Rz(C) * Ry(B) * Rx(A) with the angles in C, B, A order.
                        lines.push(format!(
                            "CYCLE800(1,\"\",0,27,{},{},{},{},{},{},0,0,0,1)",
                            fmt_num(ox),
                            fmt_num(oy),
                            fmt_num(oz),
                            fmt_num(c_m),
                            fmt_num(b_m),
                            fmt_num(a_m)
                        ));
                        active_xform = ActivePlaneTransform {
                            active: use_rotary_solver,
                            cos_t,
                            sin_t,
                            dx: 0.0,
                            dy: 0.0,
                            dz: 0.0,
                        };
                    } else if is_haas {
                        // CRITICAL: On Haas NGC, NEVER emit G52 while G254 DWO is active!
                        // Bake (dx, dy, dz) = (O_wp · u_m, O_wp · v_m, O_wp · w_m) directly into
                        // posted (X, Y, Z, R) coordinates under G254.
                        if h_active {
                            lines.push("G49".into());
                            h_active = false;
                        }
                        if twp_active {
                            lines.push("G255 (CANCEL HAAS DWO)".into());
                        }
                        lines.push("G53 G00 Z0.".into());
                        lines.push(format!("{unclamp_b} (UNCLAMP {haas_ax1} BRAKE)"));
                        if let Some(uc) = unclamp_c {
                            lines.push(format!("{uc} (UNCLAMP {haas_ax2} BRAKE)"));
                        }
                        if is_trunnion_bc {
                            lines.push(format!(
                                "(WORK PLANE: {} B={} C={})",
                                comment(wname),
                                fmt_num(b_m),
                                fmt_num(c_m)
                            ));
                            lines.push(format!(
                                "G00 G90 {wo} B{} C{}",
                                fmt_num(b_m),
                                fmt_num(c_m)
                            ));
                        } else if is_trunnion_ab {
                            lines.push(format!(
                                "(WORK PLANE: {} A={} B={})",
                                comment(wname),
                                fmt_num(a_m),
                                fmt_num(c_m)
                            ));
                            lines.push(format!(
                                "G00 G90 {wo} A{} B{}",
                                fmt_num(a_m),
                                fmt_num(c_m)
                            ));
                        } else {
                            lines.push(format!(
                                "(WORK PLANE: {} A={} C={})",
                                comment(wname),
                                fmt_num(a_m),
                                fmt_num(c_m)
                            ));
                            lines.push(format!(
                                "G00 G90 {wo} A{} C{}",
                                fmt_num(a_m),
                                fmt_num(c_m)
                            ));
                        }
                        lines.push(format!("{clamp_b} (CLAMP {haas_ax1} BRAKE)"));
                        if let Some(cc) = clamp_c {
                            lines.push(format!("{cc} (CLAMP {haas_ax2} BRAKE)"));
                        }
                        lines.push("G254 (ENABLE HAAS DWO)".into());
                        let orig = [ox, oy, oz];
                        active_xform = ActivePlaneTransform {
                            active: true,
                            cos_t,
                            sin_t,
                            dx: dot3(orig, basis_m.0),
                            dy: dot3(orig, basis_m.1),
                            dz: dot3(orig, basis_m.2),
                        };
                    } else if is_okuma {
                        if rtcp_active {
                            lines.push("G170 (CANCEL OKUMA 5-AXIS TCP)".into());
                            rtcp_active = false;
                        }
                        if h_active {
                            lines.push("G53 (CANCEL TOOL LENGTH OFFSET)".into());
                            h_active = false;
                        }
                        lines.push("G30 P1".into());
                        lines.push(format!(
                            "(WORK PLANE: {} A={} B={} C={})",
                            comment(wname),
                            fmt_num(a_m),
                            fmt_num(b_m),
                            fmt_num(c_m)
                        ));
                        lines.push(format!(
                            "CALL OO88 PX={} PY={} PZ={} PH={wcs_h} PA={} PB={} PC={}",
                            fmt_num(ox),
                            fmt_num(oy),
                            fmt_num(oz),
                            fmt_num(a_m),
                            fmt_num(b_m),
                            fmt_num(c_m)
                        ));
                        active_xform = ActivePlaneTransform {
                            active: use_rotary_solver,
                            cos_t,
                            sin_t,
                            dx: 0.0,
                            dy: 0.0,
                            dz: 0.0,
                        };
                    } else {
                        lines.push("G91 G28 Z0.".into());
                        lines.push("G90".into());
                        lines.push(format!("{unclamp_b} (UNCLAMP ROTARY BRAKES)"));
                        lines.push(format!(
                            "(WORK PLANE: {} A={} B={} C={})",
                            comment(wname),
                            fmt_num(a_m),
                            fmt_num(b_m),
                            fmt_num(c_m)
                        ));
                        let (ei, ej, ek) = g68_2_euler_zxz(a_m, b_m, c_m);
                        lines.push(format!(
                            "G68.2 X{} Y{} Z{} I{} J{} K{}",
                            fmt_num(ox),
                            fmt_num(oy),
                            fmt_num(oz),
                            fmt_num(ei),
                            fmt_num(ej),
                            fmt_num(ek)
                        ));
                        lines.push("G53.1 (ALIGN TOOL AXIS TO WORK PLANE)".into());
                        lines.push(format!("{clamp_b} (CLAMP ROTARY BRAKES)"));
                        active_xform = ActivePlaneTransform {
                            active: use_rotary_solver,
                            cos_t,
                            sin_t,
                            dx: 0.0,
                            dy: 0.0,
                            dz: 0.0,
                        };
                    }
                    twp_active = true;
                    modal.reset();
                }
                "work_plane_off" => {
                    if twp_active {
                        cancel_smoothing(&mut lines, &mut smoothing_active);
                        // When switching directly to another tilted work plane with the same tool
                        // (no tool change / RTCP / setup end in between), skip redundant rotary
                        // return-to-zero (`A0. C0.` / `B0. C0.`) while STILL enforcing full safe
                        // machine Z-home retract & TWP cancellation so the next `work_plane_on`
                        // indexes along the shortest angular rotary delta!
                        let next_is_wp_on = setup
                            .moves
                            .get(mv_idx + 1)
                            .is_some_and(|nxt| nxt.kind == "work_plane_on");
                        if is_siemens {
                            lines.push("SUPA G00 Z0.".into());
                            lines.push("CYCLE800()".into());
                            if !next_is_wp_on {
                                cur_c_deg = Some(0.0);
                            }
                        } else if is_haas {
                            // Ensure the tool has retracted to safe local clearance along the
                            // active tilted tool axis BEFORE cancelling G49 / G255 (Haas forbids
                            // G53 machine-home while G254 DWO is still active, so we retract in
                            // local plane Z first, cancel G49/G255, then command G53 G00 Z0.).
                            let safe_local_z = mv.meta["retract_z"].as_f64().unwrap_or(30.0).max(20.0);
                            let mapped_safe_z = active_xform
                                .map_xyz(None, None, Some(safe_local_z))
                                .2
                                .unwrap_or(safe_local_z);
                            let cur_modal_z = modal
                                .z
                                .as_deref()
                                .and_then(|s| s.parse::<f64>().ok())
                                .unwrap_or(f64::NEG_INFINITY);
                            if h_active && cur_modal_z < mapped_safe_z - 1e-3 {
                                let fz = fmt_num(mapped_safe_z);
                                lines.push(format!("G00 Z{fz}"));
                                modal.g_mode = Some(0);
                                modal.z = Some(fz);
                            }
                            if h_active {
                                lines.push("G49".into());
                                h_active = false;
                            }
                            lines.push("G255 (CANCEL HAAS DWO)".into());
                            lines.push("G53 G00 Z0.".into());
                            if !next_is_wp_on {
                                lines.push(format!("{unclamp_b} (UNCLAMP {haas_ax1} BRAKE)"));
                                if let Some(uc) = unclamp_c {
                                    lines.push(format!("{uc} (UNCLAMP {haas_ax2} BRAKE)"));
                                }
                                lines.push(rot_zero_cmd.into());
                                lines.push(format!("{clamp_b} (CLAMP {haas_ax1} BRAKE)"));
                                if let Some(cc) = clamp_c {
                                    lines.push(format!("{cc} (CLAMP {haas_ax2} BRAKE)"));
                                }
                                cur_c_deg = Some(0.0);
                            }
                        } else if is_okuma {
                            if h_active {
                                lines.push("G53 (CANCEL TOOL LENGTH OFFSET)".into());
                                h_active = false;
                            }
                            lines.push("G30 P1".into());
                            lines.push("CALL OO88 (CANCEL 3D COORDINATE CONVERSION)".into());
                            if !next_is_wp_on {
                                lines.push(rot_zero_cmd.into());
                                cur_c_deg = Some(0.0);
                            }
                        } else {
                            lines.push("G91 G28 Z0.".into());
                            lines.push("G90".into());
                            if next_is_wp_on {
                                lines.push("G69 (CANCEL TILTED WORK PLANE)".into());
                            } else {
                                lines.push(unclamp_b.into());
                                lines.push("G69 (CANCEL TILTED WORK PLANE)".into());
                                lines.push(rot_zero_cmd.into());
                                lines.push(clamp_b.into());
                                cur_c_deg = Some(0.0);
                            }
                        }
                        twp_active = false;
                        active_xform = ActivePlaneTransform::identity();
                        modal.reset();
                    }
                }
                "rtcp_on" => {
                    cancel_smoothing(&mut lines, &mut smoothing_active);
                    active_xform = ActivePlaneTransform::identity();
                    rtcp_prev_c = Some(0.0);
                    rtcp_c_lim = effective_c_limits(mv, &machine);
                    cur_c_deg = Some(0.0);
                    if mv.meta["length_ref"].as_str() == Some("ball_center") {
                        if is_siemens {
                            lines.push("; BALL CENTER LENGTH REF (+R) - TOUCH OFF AT BALL CENTER".into());
                        } else {
                            lines.push("(BALL CENTER LENGTH REF +R - TOUCH OFF AT BALL CENTER)".into());
                        }
                    }
                    if is_siemens {
                        lines.push("SUPA G00 Z0.".into());
                        lines.push("TRAORI(1) ; ENABLE 5-AXIS RTCP".into());
                    } else if is_haas {
                        if h_active {
                            lines.push("G49".into());
                        }
                        if twp_active {
                            lines.push("G255 (CANCEL HAAS DWO)".into());
                            twp_active = false;
                        }
                        lines.push("G53 G00 Z0.".into());
                        lines.push(format!("{unclamp_b} (UNCLAMP {haas_ax1} FOR TCPC)"));
                        if let Some(uc) = unclamp_c {
                            lines.push(format!("{uc} (UNCLAMP {haas_ax2} FOR TCPC)"));
                        }
                        lines.push(rot_zero_cmd.into());
                        lines.push(format!("G234 H{active_pocket:02} (ENABLE HAAS TCPC)"));
                        h_active = true;
                    } else if is_okuma {
                        if h_active {
                            lines.push("G53 (CANCEL TOOL LENGTH OFFSET)".into());
                        }
                        if twp_active {
                            lines.push("CALL OO88 (CANCEL 3D COORDINATE CONVERSION)".into());
                            twp_active = false;
                        }
                        lines.push("G30 P1".into());
                        lines.push(rot_zero_cmd.into());
                        lines.push(format!("G169 H{active_pocket} (ENABLE OKUMA 5-AXIS TCP)"));
                        h_active = true;
                    } else {
                        lines.push("G91 G28 Z0.".into());
                        lines.push("G90".into());
                        lines.push(format!("{unclamp_b} (UNCLAMP ROTARY FOR SIMULTANEOUS 5-AXIS)"));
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
                    cancel_smoothing(&mut lines, &mut smoothing_active);
                    if g93_active {
                        lines.push("G94 (RESTORE MM/MIN FEED)".into());
                        g93_active = false;
                    }
                    if rtcp_active {
                        if is_siemens {
                            lines.push("TRAFOOF ; CANCEL 5-AXIS RTCP".into());
                            lines.push("SUPA G00 Z0.".into());
                        } else if is_haas {
                            lines.push("G49 (CANCEL HAAS TCPC)".into());
                            lines.push("G53 G00 Z0.".into());
                            lines.push(rot_zero_cmd.into());
                            lines.push(format!("{clamp_b} (CLAMP {haas_ax1} BRAKE)"));
                            if let Some(cc) = clamp_c {
                                lines.push(format!("{cc} (CLAMP {haas_ax2} BRAKE)"));
                            }
                            h_active = false;
                        } else if is_okuma {
                            lines.push("G170 (CANCEL OKUMA 5-AXIS TCP)".into());
                            lines.push("G53 (CANCEL TOOL LENGTH OFFSET)".into());
                            lines.push("G30 P1".into());
                            lines.push(rot_zero_cmd.into());
                            h_active = false;
                        } else {
                            lines.push("G49 (CANCEL 5-AXIS RTCP)".into());
                            lines.push("G91 G28 Z0.".into());
                            lines.push("G90".into());
                            lines.push(rot_zero_cmd.into());
                            lines.push(format!("{clamp_b} (CLAMP ROTARY BRAKES)"));
                            h_active = false;
                        }
                        rtcp_active = false;
                    }
                    rtcp_prev_c = None;
                    cur_c_deg = Some(0.0);
                    modal.reset();
                }
                "rapid" => {
                    let (px, py, pz) = if rtcp_active {
                        (mv.x, mv.y, mv.z)
                    } else {
                        let raw_x = mv.meta["local_x"].as_f64().or(mv.x);
                        let raw_y = mv.meta["local_y"].as_f64().or(mv.y);
                        let raw_z = mv.meta["local_z"].as_f64().or(mv.z);
                        active_xform.map_xyz(raw_x, raw_y, raw_z)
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
                                if opts.prove_mode && need_prove_z_check {
                                    lines.push(fmt_mill5_prove_z_check(false, z));
                                    need_prove_z_check = false;
                                }
                                if is_okuma {
                                    lines.push(format!("G56 H{active_pocket} Z{fz}"));
                                } else {
                                    lines.push(format!("G43 H{active_pocket:02} Z{fz}"));
                                }
                            } else {
                                if opts.prove_mode && need_prove_z_check {
                                    lines.push(fmt_mill5_prove_z_check(false, z));
                                    need_prove_z_check = false;
                                }
                                if is_okuma {
                                    lines.push(format!("G00 G56 H{active_pocket} Z{fz}"));
                                } else {
                                    lines.push(format!("G00 G43 H{active_pocket:02} Z{fz}"));
                                }
                            }
                            modal.g_mode = Some(0);
                            if let Some(s) = fx { modal.x = Some(s); }
                            if let Some(s) = fy { modal.y = Some(s); }
                            modal.z = Some(fz);
                            h_active = true;
                            continue;
                        }
                    }
                    if opts.prove_mode && need_prove_z_check {
                        if let Some(z) = pz {
                            lines.push(fmt_mill5_prove_z_check(is_siemens, z));
                            need_prove_z_check = false;
                        }
                    }
                    let fx = px.map(fmt_num);
                    let fy = py.map(fmt_num);
                    let fz = pz.map(fmt_num);
                    let (fa, fb, fc) = if rtcp_active {
                        if use_rotary_solver {
                            let solved = solve_rotary_for_machine_with_c_limits(
                                &machine,
                                mv.a.unwrap_or(0.0),
                                mv.b.unwrap_or(0.0),
                                mv.c.unwrap_or(0.0),
                                rtcp_prev_c,
                                rtcp_c_lim,
                            );
                            rtcp_prev_c = Some(solved.c_deg);
                            if is_trunnion_bc {
                                (None, Some(fmt_num(solved.b_deg)), Some(fmt_num(solved.c_deg)))
                            } else if is_trunnion_ab {
                                (Some(fmt_num(solved.a_deg)), Some(fmt_num(solved.c_deg)), None)
                            } else {
                                (Some(fmt_num(solved.a_deg)), None, Some(fmt_num(solved.c_deg)))
                            }
                        } else {
                            let fa = mv.a.filter(|&a| a.abs() > 1e-4 || mv.b.map_or(true, |b| b.abs() <= 1e-4) || modal.a.is_some())
                                .map(fmt_num);
                            let fb = mv.b.filter(|&b| b.abs() > 1e-4 || modal.b.is_some())
                                .map(fmt_num);
                            let fc = mv.c.map(|c_raw| {
                                let c_opt = round3(crate::surf3d_opt::shortest_rotary_angle_in_limits(
                                    c_raw,
                                    rtcp_prev_c.unwrap_or(0.0),
                                    rtcp_c_lim,
                                ));
                                rtcp_prev_c = Some(c_opt);
                                fmt_num(c_opt)
                            });
                            (fa, fb, fc)
                        }
                    } else {
                        (None, None, None)
                    };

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
                    if is_haas && !spindle_running {
                        lines.push(format!("S{active_rpm} {active_spindle_dir}"));
                        spindle_running = true;
                    }
                    sync_smoothing(&mut lines, &mut smoothing_active, mv);
                    let (px, py, pz) = if rtcp_active {
                        (mv.x, mv.y, mv.z)
                    } else {
                        let raw_x = mv.meta["local_x"].as_f64().or(mv.x);
                        let raw_y = mv.meta["local_y"].as_f64().or(mv.y);
                        let raw_z = mv.meta["local_z"].as_f64().or(mv.z);
                        active_xform.map_xyz(raw_x, raw_y, raw_z)
                    };
                    if opts.prove_mode && need_prove_z_check {
                        if let Some(z) = pz {
                            lines.push(fmt_mill5_prove_z_check(is_siemens, z));
                            need_prove_z_check = false;
                        }
                    }
                    let fx = px.map(fmt_num);
                    let fy = py.map(fmt_num);
                    let fz = pz.map(fmt_num);
                    let (fa, fb, fc) = if rtcp_active {
                        if use_rotary_solver {
                            let solved = solve_rotary_for_machine_with_c_limits(
                                &machine,
                                mv.a.unwrap_or(0.0),
                                mv.b.unwrap_or(0.0),
                                mv.c.unwrap_or(0.0),
                                rtcp_prev_c,
                                rtcp_c_lim,
                            );
                            rtcp_prev_c = Some(solved.c_deg);
                            if is_trunnion_bc {
                                (None, Some(fmt_num(solved.b_deg)), Some(fmt_num(solved.c_deg)))
                            } else if is_trunnion_ab {
                                (Some(fmt_num(solved.a_deg)), Some(fmt_num(solved.c_deg)), None)
                            } else {
                                (Some(fmt_num(solved.a_deg)), None, Some(fmt_num(solved.c_deg)))
                            }
                        } else {
                            let fa = mv.a.filter(|&a| a.abs() > 1e-4 || mv.b.map_or(true, |b| b.abs() <= 1e-4) || modal.a.is_some())
                                .map(fmt_num);
                            let fb = mv.b.filter(|&b| b.abs() > 1e-4 || modal.b.is_some())
                                .map(fmt_num);
                            let fc = mv.c.map(|c_raw| {
                                let c_opt = round3(crate::surf3d_opt::shortest_rotary_angle_in_limits(
                                    c_raw,
                                    rtcp_prev_c.unwrap_or(0.0),
                                    rtcp_c_lim,
                                ));
                                rtcp_prev_c = Some(c_opt);
                                fmt_num(c_opt)
                            });
                            (fa, fb, fc)
                        }
                    } else {
                        (None, None, None)
                    };

                    let crc_cmd = mv.meta["crc"].as_str();
                    let force_crc_xy = crc_cmd.is_some();
                    let mut axis_words: Vec<String> = Vec::new();
                    if let Some(ref s) = fx {
                        if force_crc_xy || modal.x.as_deref() != Some(s.as_str()) { axis_words.push(format!("X{s}")); }
                    }
                    if let Some(ref s) = fy {
                        if force_crc_xy || modal.y.as_deref() != Some(s.as_str()) { axis_words.push(format!("Y{s}")); }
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
                    if !axis_words.is_empty() || crc_cmd.is_some() {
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
                            if crc_cmd.is_some() || modal.f.as_deref() != Some(fs.as_str()) {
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
                    if is_haas && !spindle_running {
                        lines.push(format!("S{active_rpm} {active_spindle_dir}"));
                        spindle_running = true;
                    }
                    sync_smoothing(&mut lines, &mut smoothing_active, mv);
                    let code_num = if mv.kind == "arc_cw" { 2u8 } else { 3u8 };
                    let g = if code_num == 2 { "G02" } else { "G03" };
                    let raw_x = mv.meta["local_x"].as_f64().or(mv.x);
                    let raw_y = mv.meta["local_y"].as_f64().or(mv.y);
                    let raw_z = mv.meta["local_z"].as_f64().or(mv.z);
                    let (px, py, pz) = active_xform.map_xyz(raw_x, raw_y, raw_z);
                    let raw_i = mv.meta["local_i"].as_f64().or(mv.i);
                    let raw_j = mv.meta["local_j"].as_f64().or(mv.j);
                    let (ii, jj) = active_xform.map_ij(raw_i, raw_j);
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
                    cancel_smoothing(&mut lines, &mut smoothing_active);
                    if is_haas && !spindle_running {
                        lines.push(format!("S{active_rpm} {active_spindle_dir}"));
                        spindle_running = true;
                    }
                    let raw_x = mv.meta["local_x"].as_f64().or(mv.x).unwrap_or(0.0);
                    let raw_y = mv.meta["local_y"].as_f64().or(mv.y).unwrap_or(0.0);
                    let raw_z = mv.meta["local_z"].as_f64().or(mv.z).unwrap_or(-10.0);
                    let (px_opt, py_opt, pz_opt) = active_xform.map_xyz(Some(raw_x), Some(raw_y), Some(raw_z));
                    let px = px_opt.unwrap_or(raw_x);
                    let py = py_opt.unwrap_or(raw_y);
                    let pz = pz_opt.unwrap_or(raw_z);
                    let r_pl = mv.meta["r_plane_mm"].as_f64().unwrap_or(2.0) + active_xform.dz;
                    if !is_siemens && !h_active {
                        lines.push(format!("G00 X{} Y{}", fmt_num(px), fmt_num(py)));
                        if opts.prove_mode && need_prove_z_check {
                            lines.push(fmt_mill5_prove_z_check(false, r_pl + 10.0));
                            need_prove_z_check = false;
                        }
                        if is_okuma {
                            lines.push(format!("G56 H{active_pocket} Z{}", fmt_num(r_pl + 10.0)));
                        } else {
                            lines.push(format!("G43 H{active_pocket:02} Z{}", fmt_num(r_pl + 10.0)));
                        }
                        h_active = true;
                    } else if opts.prove_mode && need_prove_z_check {
                        lines.push(fmt_mill5_prove_z_check(is_siemens, r_pl + 10.0));
                        need_prove_z_check = false;
                    }
                    if is_siemens && machine.options.emit_siemens_native_cycles {
                        // Native SINUMERIK: position over the hole, then call CYCLE81/83/84 once there.
                        // It drills in the active CYCLE800 plane and returns to RTP, so no G80 follows.
                        if let Some((call, req_feed, _)) =
                            crate::post_mill3::siemens_drill_cycle(mv, pz, active_rpm)
                        {
                            let (sx, sy) = (fmt_num(px), fmt_num(py));
                            if modal.x.as_deref() != Some(sx.as_str())
                                || modal.y.as_deref() != Some(sy.as_str())
                            {
                                lines.push(format!("G00 X{sx} Y{sy}"));
                            }
                            // The cycle feeds at the modal F (CYCLE84 feeds by its pitch instead).
                            let kept_f = match req_feed.map(fmt_num) {
                                Some(fs) => {
                                    if g93_active || modal.f.as_deref() != Some(fs.as_str()) {
                                        lines.push(format!("F{fs}"));
                                    }
                                    Some(fs)
                                }
                                None => modal.f.clone(),
                            };
                            lines.push(call);
                            modal.reset();
                            modal.f = kept_f;
                            continue;
                        }
                    }
                    if is_okuma && !canned_active {
                        lines.push(format!("G71 Z{}", fmt_num(r_pl + 10.0)));
                    }
                    let feed = mv.feed.unwrap_or(300.0);
                    match mv.kind.as_str() {
                        "cycle_drill" => {
                            if is_okuma {
                                lines.push(format!(
                                    "G81 X{} Y{} Z{} R{} F{} M53",
                                    fmt_num(px),
                                    fmt_num(py),
                                    fmt_num(pz),
                                    fmt_num(r_pl),
                                    fmt_num(feed)
                                ));
                            } else {
                                lines.push(format!(
                                    "G99 G81 X{} Y{} Z{} R{} F{}",
                                    fmt_num(px),
                                    fmt_num(py),
                                    fmt_num(pz),
                                    fmt_num(r_pl),
                                    fmt_num(feed)
                                ));
                            }
                        }
                        "cycle_peck" => {
                            let q = mv.meta["peck_mm"].as_f64().unwrap_or(3.0);
                            if is_okuma {
                                lines.push(format!(
                                    "G83 X{} Y{} Z{} R{} Q{} F{} M53",
                                    fmt_num(px),
                                    fmt_num(py),
                                    fmt_num(pz),
                                    fmt_num(r_pl),
                                    fmt_num(q),
                                    fmt_num(feed)
                                ));
                            } else {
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
                        }
                        "cycle_tap" => {
                            let rpm = mv
                                .spindle_rpm
                                .or_else(|| mv.meta["rpm"].as_f64())
                                .map(|v| v.round() as i64)
                                .unwrap_or(active_rpm);
                            let pitch = mv.meta["pitch_mm"]
                                .as_f64()
                                .unwrap_or_else(|| feed / (rpm.max(1) as f64));
                            let peck = mv.meta["peck_mm"].as_f64().unwrap_or(0.0);
                            let q_word = if peck > 0.0 {
                                format!(" Q{}", fmt_num(peck))
                            } else {
                                String::new()
                            };
                            if is_okuma || machine.options.rigid_tap_style == RigidTapStyle::OkumaG284 {
                                lines.push(format!(
                                    "G284 X{} Y{} Z{} R{} F{} M53",
                                    fmt_num(px),
                                    fmt_num(py),
                                    fmt_num(pz),
                                    fmt_num(r_pl),
                                    fmt_num(feed)
                                ));
                            } else {
                                match machine.options.rigid_tap_style {
                                    RigidTapStyle::MitsubishiCommaR1 => {
                                        lines.push(format!(
                                            "G99 G84 X{} Y{} Z{} R{}{q_word} F{} ,R1 S{rpm} ,S{rpm}",
                                            fmt_num(px),
                                            fmt_num(py),
                                            fmt_num(pz),
                                            fmt_num(r_pl),
                                            fmt_num(pitch)
                                        ));
                                    }
                                    RigidTapStyle::BrotherG77 => {
                                        lines.push(format!(
                                            "G99 G77 X{} Y{} Z{} R{} I{}{q_word} S{rpm}",
                                            fmt_num(px),
                                            fmt_num(py),
                                            fmt_num(pz),
                                            fmt_num(r_pl),
                                            fmt_num(pitch)
                                        ));
                                    }
                                    RigidTapStyle::SiemensCycle84 => {
                                        if let Some((call, _, _)) =
                                            crate::post_mill3::siemens_drill_cycle(mv, pz, active_rpm)
                                        {
                                            lines.push(format!("G00 X{} Y{}", fmt_num(px), fmt_num(py)));
                                            lines.push(call);
                                            modal.reset();
                                            continue;
                                        }
                                        lines.push(format!(
                                            "G99 G84 X{} Y{} Z{} R{}{q_word} F{}",
                                            fmt_num(px),
                                            fmt_num(py),
                                            fmt_num(pz),
                                            fmt_num(r_pl),
                                            fmt_num(feed)
                                        ));
                                    }
                                    RigidTapStyle::HaasDirectG84 => {
                                        lines.push(format!(
                                            "G99 G84 X{} Y{} Z{} R{}{q_word} F{}",
                                            fmt_num(px),
                                            fmt_num(py),
                                            fmt_num(pz),
                                            fmt_num(r_pl),
                                            fmt_num(feed)
                                        ));
                                    }
                                    RigidTapStyle::FanucM29 | RigidTapStyle::OkumaG284 => {
                                        if !is_siemens {
                                            lines.push(format!("M29 S{rpm}"));
                                        }
                                        lines.push(format!(
                                            "G99 G84 X{} Y{} Z{} R{}{q_word} F{}",
                                            fmt_num(px),
                                            fmt_num(py),
                                            fmt_num(pz),
                                            fmt_num(r_pl),
                                            fmt_num(feed)
                                        ));
                                    }
                                }
                            }
                        }
                        _ => {}
                    }
                    canned_active = true;
                    modal.reset();
                }
                "check_tool" => {
                    cancel_smoothing(&mut lines, &mut smoothing_active);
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
                    if is_siemens {
                        lines.push("SUPA G00 Z0. D0".into());
                        lines.push(format!("CYCLE982(1,{pk},1,{}) ; {}", fmt_num(tol), comment(&note)));
                        lines.push("D1".into());
                        h_active = true;
                    } else if is_okuma {
                        lines.push("G30 P1".into());
                        lines.push(format!("CALL OO30 PT={pk} PH={h_num} ({})", comment(&note)));
                    } else if is_haas {
                        lines.push("G53 G00 Z0.".into());
                        lines.push(format!("G65 P9858 T{pk} H{h_num} ({})", comment(&note)));
                    } else {
                        lines.push("G91 G28 Z0.".into());
                        lines.push("G90".into());
                        lines.push(format!("G65 P9858 T{pk} H{h_num} ({})", comment(&note)));
                    }
                    modal.reset();
                }
                "optional_stop" => {
                    cancel_smoothing(&mut lines, &mut smoothing_active);
                    let reason = mv.meta["reason"].as_str().unwrap_or("OPERATOR TOOL CHECK");
                    if is_siemens {
                        lines.push("SUPA G00 Z0. D0".into());
                        lines.push(format!("M01 ; {}", comment(reason)));
                        lines.push("D1".into());
                        h_active = true;
                    } else if is_okuma {
                        lines.push("G30 P1".into());
                        lines.push(format!("M01 ({})", comment(reason)));
                    } else if is_haas {
                        lines.push("G53 G00 Z0.".into());
                        lines.push(format!("M01 ({})", comment(reason)));
                    } else {
                        lines.push("G91 G28 Z0.".into());
                        lines.push("G90".into());
                        lines.push(format!("M01 ({})", comment(reason)));
                    }
                    modal.reset();
                }
                "pause" => {
                    cancel_smoothing(&mut lines, &mut smoothing_active);
                    if air_active {
                        if let Some(off) = air_off {
                            if off != "M09" {
                                lines.push(if is_siemens {
                                    format!("{off} ; AIR BLAST OFF")
                                } else {
                                    format!("{off} (AIR BLAST OFF)")
                                });
                            }
                        }
                        air_active = false;
                    }
                    let reason = mv.meta["reason"].as_str().unwrap_or("OPERATOR VERIFICATION");
                    if is_siemens {
                        lines.push(format!("M00 ; {}", comment(reason)));
                    } else {
                        lines.push(format!("M00 ({})", comment(reason)));
                    }
                    modal.reset();
                }
                "probe" => {
                    cancel_smoothing(&mut lines, &mut smoothing_active);
                    let cycle = mv.meta["probe_cycle"].as_str().unwrap_or("surface_z");
                    let wo_num = mv.meta["work_offset_num"].as_u64().unwrap_or(54);
                    let tol = mv.meta["tol_mm"].as_f64().unwrap_or(0.1);
                    let raw_x = mv.meta["local_x"].as_f64().or(mv.x);
                    let raw_y = mv.meta["local_y"].as_f64().or(mv.y);
                    let raw_z = mv.meta["local_z"].as_f64().or(mv.z);
                    let (px, py, pz) = active_xform.map_xyz(raw_x, raw_y, raw_z);
                    if is_siemens {
                        match cycle {
                            "on" => lines.push("; PROBE ON (TILTED PLANE)".into()),
                            "protected" => {
                                lines.push(format!(
                                    "; PROTECTED PROBE MOVE X{} Y{} Z{}",
                                    fmt_num(px.unwrap_or(0.0)),
                                    fmt_num(py.unwrap_or(0.0)),
                                    fmt_num(pz.unwrap_or(10.0))
                                ));
                            }
                            "bore" | "boss" => {
                                let dia = mv.meta["dia_mm"].as_f64().unwrap_or(20.0);
                                lines.push(format!(
                                    "CYCLE977(101,10001,,1,{},,,{},{}) ; TILTED {} PROBE",
                                    fmt_num(dia),
                                    fmt_num(tol),
                                    wo_num.saturating_sub(53).clamp(1, 6),
                                    cycle.to_ascii_uppercase()
                                ));
                            }
                            "surface_z" => {
                                let z_surf = mv.meta["z_surface_mm"].as_f64().unwrap_or(0.0);
                                lines.push(format!(
                                    "CYCLE978(100,10001,,1,{},{},3,{}) ; TILTED SURFACE Z PROBE",
                                    fmt_num(z_surf),
                                    fmt_num(tol),
                                    wo_num.saturating_sub(53).clamp(1, 6)
                                ));
                            }
                            "off" => lines.push("; PROBE OFF".into()),
                            _ => {}
                        }
                    } else if is_okuma {
                        match cycle {
                            "on" => lines.push("(OKUMA TOUCH PROBE ON)".into()),
                            "protected" => {
                                lines.push(format!(
                                    "(PROTECTED PROBE MOVE X{} Y{} Z{})",
                                    fmt_num(px.unwrap_or(0.0)),
                                    fmt_num(py.unwrap_or(0.0)),
                                    fmt_num(pz.unwrap_or(10.0))
                                ));
                            }
                            "bore" | "boss" => {
                                let dia = mv.meta["dia_mm"].as_f64().unwrap_or(20.0);
                                lines.push(format!(
                                    "CALL OO10 PMOD=1 PDIA={} PTOL={} PH={wcs_h} (TILTED {} PROBE)",
                                    fmt_num(dia),
                                    fmt_num(tol),
                                    cycle.to_ascii_uppercase()
                                ));
                            }
                            "surface_z" => {
                                let z_surf = mv.meta["z_surface_mm"].as_f64().unwrap_or(0.0);
                                lines.push(format!(
                                    "CALL OO10 PMOD=3 PZ={} PTOL={} PH={wcs_h} (TILTED SURFACE Z PROBE)",
                                    fmt_num(z_surf),
                                    fmt_num(tol)
                                ));
                            }
                            "off" => lines.push("(OKUMA TOUCH PROBE OFF)".into()),
                            _ => {}
                        }
                    } else {
                        match cycle {
                            "on" => lines.push("G65 P9832 (RENISHAW PROBE ON)".into()),
                            "protected" => {
                                let mut w = vec!["G65".to_string(), "P9810".to_string()];
                                if let Some(x) = px { w.push(format!("X{}", fmt_num(x))); }
                                if let Some(y) = py { w.push(format!("Y{}", fmt_num(y))); }
                                if let Some(z) = pz { w.push(format!("Z{}", fmt_num(z))); }
                                w.push(format!("F{}", fmt_num(mv.feed.unwrap_or(3000.0))));
                                lines.push(w.join(" "));
                            }
                            "bore" | "boss" => {
                                let dia = mv.meta["dia_mm"].as_f64().unwrap_or(20.0);
                                lines.push(format!(
                                    "G65 P9814 D{} H{} S{} (TILTED {} PROBE)",
                                    fmt_num(dia),
                                    fmt_num(tol),
                                    wo_num,
                                    cycle.to_ascii_uppercase()
                                ));
                            }
                            "rect_web" | "rect_pocket" => {
                                let dia = mv.meta["dia_mm"].as_f64().unwrap_or(40.0);
                                lines.push(format!(
                                    "G65 P9812 X{} H{} S{} (TILTED {} PROBE)",
                                    fmt_num(dia),
                                    fmt_num(tol),
                                    wo_num,
                                    cycle.to_ascii_uppercase()
                                ));
                            }
                            "surface_z" => {
                                let z_surf = mv.meta["z_surface_mm"].as_f64().unwrap_or(0.0);
                                lines.push(format!(
                                    "G65 P9811 Z{} H{} S{} (TILTED SURFACE Z PROBE)",
                                    fmt_num(z_surf),
                                    fmt_num(tol),
                                    wo_num
                                ));
                            }
                            "off" => lines.push("G65 P9833 (RENISHAW PROBE OFF)".into()),
                            _ => {}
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
        cancel_smoothing(&mut lines, &mut smoothing_active);
        if g93_active {
            lines.push("G94".into());
        }
        if rtcp_active {
            if is_okuma {
                lines.push("G170 (CANCEL OKUMA 5-AXIS TCP)".into());
                lines.push("G53 (CANCEL TOOL LENGTH OFFSET)".into());
            } else {
                lines.push(if is_siemens { "TRAFOOF".into() } else { "G49".into() });
            }
            h_active = false;
        }
        if twp_active {
            if is_haas {
                if h_active {
                    lines.push("G49".into());
                    h_active = false;
                }
                lines.push("G255 (CANCEL HAAS DWO)".into());
            } else if is_okuma {
                if h_active {
                    lines.push("G53 (CANCEL TOOL LENGTH OFFSET)".into());
                    h_active = false;
                }
                lines.push("CALL OO88 (CANCEL 3D COORDINATE CONVERSION)".into());
            } else {
                lines.push(if is_siemens { "CYCLE800()".into() } else { "G69".into() });
            }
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
        if is_haas && tsc_active {
            if let Some(off) = tsc_off {
                lines.push(format!("{off} (THROUGH-SPINDLE COOLANT OFF)"));
            }
        }
        if air_active {
            if let Some(off) = air_off {
                if off != "M09" {
                    lines.push(format!("{off} (AIR BLAST OFF)"));
                }
            }
        }
        if is_haas {
            lines.push("G49".into());
            lines.push("G255 (CANCEL HAAS DWO)".into());
            lines.push("M05".into());
            lines.push("G53 G00 Z0.".into());
            lines.push(format!("{unclamp_b} (UNCLAMP {haas_ax1} BRAKE)"));
            if let Some(uc) = unclamp_c {
                lines.push(format!("{uc} (UNCLAMP {haas_ax2} BRAKE)"));
            }
            lines.push(rot_zero_cmd.into());
            lines.push(format!("{clamp_b} (CLAMP {haas_ax1} BRAKE)"));
            if let Some(cc) = clamp_c {
                lines.push(format!("{cc} (CLAMP {haas_ax2} BRAKE)"));
            }
            lines.push("G53 G00 Y0.".into());
            for hook in &machine.hooks.program_footer_lines {
                lines.push(hook.clone());
            }
            lines.push("M30".into());
            if emit_tape_percent {
                lines.push("%".into());
            }
        } else if is_okuma {
            lines.push("M05".into());
            lines.push("G53 (CANCEL TOOL LENGTH OFFSET)".into());
            lines.push("G30 P1".into());
            lines.push(rot_zero_cmd.into());
            for hook in &machine.hooks.program_footer_lines {
                lines.push(hook.clone());
            }
            lines.push("M02".into());
            lines.push("%".into());
        } else if is_siemens {
            lines.push("M05".into());
            lines.push("SUPA G00 Z0. D0".into());
            for hook in &machine.hooks.program_footer_lines {
                lines.push(hook.clone());
            }
            lines.push("M30".into());
        } else {
            lines.push("M05".into());
            if h_active {
                lines.push("G49".into());
            }
            lines.push("G91 G28 Z0.".into());
            lines.push("G90".into());
            for hook in &machine.hooks.program_footer_lines {
                lines.push(hook.clone());
            }
            lines.push("M30".into());
            if emit_tape_percent {
                lines.push("%".into());
            }
        }

        sanitize_lines_in_place(&mut lines, machine.dialect);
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::machines::resolve_machine;

    #[test]
    fn solve_rotary_trunnion_bc_and_asymmetric_ac_preserve_global_geometry() {
        let umc750 = resolve_machine("haas_umc750").expect("haas_umc750 registered");
        let umc750ss = resolve_machine("haas_umc750ss").expect("haas_umc750ss registered");
        let umc500ss = resolve_machine("haas_umc500ss").expect("haas_umc500ss registered");
        let tr160_2 = resolve_machine("haas_vf_tr160_2").expect("haas_vf_tr160_2 registered");
        let d200z = resolve_machine("makino_d200z").expect("makino_d200z registered");
        let mx520 = resolve_machine("matsuura_mx520").expect("matsuura_mx520 registered");

        let planes = [
            (90.0, 0.0, 0.0, [0.0, -38.0, -24.0]),
            (90.0, 0.0, 90.0, [45.0, 0.0, -24.0]),
            (90.0, 0.0, -90.0, [-45.0, 0.0, -24.0]),
            (-35.0, 0.0, 0.0, [0.0, 38.0, 0.0]),
            (0.0, 45.0, 180.0, [-58.0, 0.0, 0.0]),
        ];

        for machine in [&umc750, &umc750ss, &umc500ss, &tr160_2, &d200z, &mx520] {
            let is_ab = machine.kinematics.archetype == "trunnion_ab";
            for &(a, b, c, orig) in &planes {
                let (u_wp, v_wp, w_wp) = work_plane_basis(a, b, c);
                let solved = solve_rotary_for_machine(machine, a, b, c, None);
                let (u_m, v_m, w_m) = solved.basis;

                // Tool axis must match identically
                for k in 0..3 {
                    assert!(
                        (w_m[k] - w_wp[k]).abs() < 1e-5,
                        "{} plane ({a},{b},{c}) axis mismatch: w_m={:?}, w_wp={:?}",
                        machine.id, w_m, w_wp
                    );
                }

                // Rotary limits must be respected
                if let Some([lo, hi]) = machine.kinematics.a_limits_deg {
                    assert!(solved.a_deg >= lo - 1e-4 && solved.a_deg <= hi + 1e-4, "{} A={}", machine.id, solved.a_deg);
                } else {
                    assert!(solved.a_deg.abs() < 1e-4, "{} A={}", machine.id, solved.a_deg);
                }
                if is_ab {
                    // For trunnion_ab, solved.c_deg is posted as B (platter rotation about Z)
                    assert!(solved.b_deg.abs() < 1e-4, "{} internal B-tilt={}", machine.id, solved.b_deg);
                    let [lo, hi] = machine.kinematics.b_limits_deg.expect("trunnion_ab b_limits_deg");
                    assert!(solved.c_deg >= lo - 1e-4 && solved.c_deg <= hi + 1e-4, "{} B(platter)={}", machine.id, solved.c_deg);
                } else {
                    if let Some([lo, hi]) = machine.kinematics.b_limits_deg {
                        assert!(solved.b_deg >= lo - 1e-4 && solved.b_deg <= hi + 1e-4, "{} B={}", machine.id, solved.b_deg);
                    } else {
                        assert!(solved.b_deg.abs() < 1e-4, "{} B={}", machine.id, solved.b_deg);
                    }
                    if let Some([lo, hi]) = machine.kinematics.c_limits_deg {
                        assert!(solved.c_deg >= lo - 1e-4 && solved.c_deg <= hi + 1e-4, "{} C={}", machine.id, solved.c_deg);
                    }
                }

                // Exact 3D point equivalence (both standard origin and Haas baked-origin DWO)
                let (lx, ly, lz) = (17.5, -11.25, -7.0);
                let p_ref = [
                    orig[0] + lx * u_wp[0] + ly * v_wp[0] + lz * w_wp[0],
                    orig[1] + lx * u_wp[1] + ly * v_wp[1] + lz * w_wp[1],
                    orig[2] + lx * u_wp[2] + ly * v_wp[2] + lz * w_wp[2],
                ];
                let dx = dot3(orig, u_m);
                let dy = dot3(orig, v_m);
                let dz = dot3(orig, w_m);
                let mx = lx * solved.cos_t - ly * solved.sin_t + dx;
                let my = lx * solved.sin_t + ly * solved.cos_t + dy;
                let mz = lz + dz;
                let p_dwo = [
                    mx * u_m[0] + my * v_m[0] + mz * w_m[0],
                    mx * u_m[1] + my * v_m[1] + mz * w_m[1],
                    mx * u_m[2] + my * v_m[2] + mz * w_m[2],
                ];
                let err = ((p_ref[0] - p_dwo[0]).powi(2)
                    + (p_ref[1] - p_dwo[1]).powi(2)
                    + (p_ref[2] - p_dwo[2]).powi(2))
                .sqrt();
                assert!(err < 1e-5, "{} plane ({a},{b},{c}) DWO geom error {err}", machine.id);
            }
        }
    }
}
