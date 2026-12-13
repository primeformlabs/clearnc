//! Native Helical Thread Milling engine for ClearNC.
//!
//! Provides ISO Metric and Unified Inch (UNC/UNF) thread geometry parsing,
//! single-point & multi-form helical G02/G03 toolpath synthesis with exact
//! inverse-radius concave/convex feedrate scaling, tangential lead-in/lead-out
//! with G41/G42/G40 cutter radius compensation, multi-pass radial infeed +
//! spring pass, static safety validation, and process-health physics helpers.

use std::collections::HashMap;

use serde_json::json;

use crate::diagnostics::{DiagnosticLocation, ValidationReport};
use crate::expander::{EvalVal, ExpandedOp, ExpandedProgram};
use crate::motion::Move;
use crate::units::Dimension;
use crate::validator::{parse_iso_metric, resolve_mill_comp_mode, resolve_op_points, MillCompMode};

/// Thread placement side relative to the feature axis.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThreadSide {
    Inside,
    Outside,
}

impl ThreadSide {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Inside => "inside",
            Self::Outside => "outside",
        }
    }
}

/// Thread helix handedness.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThreadHand {
    Right,
    Left,
}

impl ThreadHand {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Right => "right",
            Self::Left => "left",
        }
    }
}

/// Milling cut direction (climb vs conventional).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThreadCutDirection {
    Climb,
    Conventional,
}

impl ThreadCutDirection {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Climb => "climb",
            Self::Conventional => "conventional",
        }
    }
}

/// Complete ISO 68-1 / ASME B1.1 thread geometry derived from a designation string.
#[derive(Debug, Clone, PartialEq)]
pub struct ThreadMillSpec {
    pub designation: String,
    pub major_dia_mm: f64,
    pub pitch_mm: f64,
    pub pitch_dia_mm: f64,
    pub minor_dia_internal_mm: f64,
    pub minor_dia_external_mm: f64,
    pub radial_depth_internal_mm: f64,
    pub radial_depth_external_mm: f64,
    pub pilot_min_mm: f64,
    pub pilot_max_mm: f64,
}

/// Resolved helical kinematics for a `(side, hand, direction)` combination under M03 (CW spindle).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ThreadKinematics {
    /// True for CCW (`G03`), false for CW (`G02`) on the main helical turns.
    pub is_ccw: bool,
    /// True when Z advances upward (`+Z`, bottom-up); false when Z advances downward (`-Z`, top-down).
    pub bottom_up: bool,
    /// Cutter radius compensation code (`"G41"` for climb, `"G42"` for conventional).
    pub crc_code: &'static str,
    /// ClearNC `Move.kind` for the main helical orbit (`"arc_ccw"` or `"arc_cw"`).
    pub main_arc_kind: &'static str,
    /// ClearNC `Move.kind` for the tangential lead-in / lead-out arcs.
    pub lead_arc_kind: &'static str,
}

/// Summary of thread-milling cutting engagement for Process Health physics.
#[derive(Debug, Clone, Copy)]
pub struct ThreadMillPhysics {
    pub ap_mm: f64,
    pub ae_mm: f64,
    pub effective_neck_dia_mm: f64,
    pub centerline_feed_scale: f64,
    pub passes: usize,
    pub turns_per_pass: usize,
    pub teeth: usize,
}

fn r2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

fn r3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

fn q_val(val: Option<&EvalVal>, dims: &[Dimension]) -> Option<f64> {
    let q = val?.as_qty()?;
    if dims.is_empty() || dims.contains(&q.dimension) {
        Some(q.value)
    } else {
        None
    }
}

/// Standard ISO metric coarse pitch lookup for shorthand designations like `"M8"` or `"M10"`.
fn iso_metric_coarse_pitch(dia_mm: f64) -> Option<f64> {
    const TABLE: &[(f64, f64)] = &[
        (2.0, 0.4),
        (2.5, 0.45),
        (3.0, 0.5),
        (3.5, 0.6),
        (4.0, 0.7),
        (5.0, 0.8),
        (6.0, 1.0),
        (7.0, 1.0),
        (8.0, 1.25),
        (10.0, 1.5),
        (12.0, 1.75),
        (14.0, 2.0),
        (16.0, 2.0),
        (18.0, 2.5),
        (20.0, 2.5),
        (22.0, 2.5),
        (24.0, 3.0),
        (27.0, 3.0),
        (30.0, 3.5),
        (33.0, 3.5),
        (36.0, 4.0),
        (42.0, 4.5),
        (48.0, 5.0),
    ];
    TABLE
        .iter()
        .find(|&&(d, _)| (d - dia_mm).abs() < 0.02)
        .map(|&(_, p)| p)
}

fn build_spec(designation: &str, major_dia_mm: f64, pitch_mm: f64) -> Option<ThreadMillSpec> {
    if !(major_dia_mm > 0.5 && pitch_mm > 0.05 && pitch_mm < major_dia_mm * 0.5) {
        return None;
    }
    // 60-degree ISO 68-1 / ASME B1.1 fundamental triangle height H = (sqrt(3)/2) * P
    let h = 0.866_025_403_784 * pitch_mm;
    let pitch_dia_mm = major_dia_mm - 0.75 * h;
    let minor_dia_internal_mm = major_dia_mm - 1.25 * h; // D - 1.082532 * P
    let minor_dia_external_mm = major_dia_mm - (17.0 / 12.0) * h; // D - 1.226869 * P
    let radial_depth_internal_mm = 0.625 * h; // 0.541266 * P
    let radial_depth_external_mm = (17.0 / 24.0) * h; // 0.613435 * P
    let td1 = (0.25 * pitch_mm.powf(0.7)).max(0.15);
    Some(ThreadMillSpec {
        designation: designation.trim().to_string(),
        major_dia_mm,
        pitch_mm,
        pitch_dia_mm,
        minor_dia_internal_mm,
        minor_dia_external_mm,
        radial_depth_internal_mm,
        radial_depth_external_mm,
        pilot_min_mm: minor_dia_internal_mm - 0.05,
        pilot_max_mm: minor_dia_internal_mm + td1 + 0.05,
    })
}

/// Parse Unified Inch thread designations such as `"1/4-20 UNC"`, `"3/8-16"`, `"#10-32 UNF"`,
/// `"10-24"`, or `"0.500-13 UNC"`.
fn parse_unified_inch(spec: &str) -> Option<(f64, f64)> {
    let s = spec.trim();
    // Take first whitespace-delimited token (e.g. "1/4-20" from "1/4-20 UNC-2B")
    let core = s.split_whitespace().next()?;
    let (dia_part_raw, tpi_part_raw) = core.split_once('-')?;
    let tpi_digits: String = tpi_part_raw
        .chars()
        .take_while(|c| c.is_ascii_digit() || *c == '.')
        .collect();
    let tpi = tpi_digits.parse::<f64>().ok()?;
    if tpi <= 0.0 {
        return None;
    }

    let dia_part = dia_part_raw.trim();
    let major_in = if let Some(num_str) = dia_part.strip_prefix('#') {
        let n = num_str.parse::<i32>().ok()?;
        if !(0..=12).contains(&n) {
            return None;
        }
        0.060 + 0.013 * (n as f64)
    } else if let Some((num_s, den_s)) = dia_part.split_once('/') {
        let num = num_s.parse::<f64>().ok()?;
        let den = den_s.parse::<f64>().ok()?;
        if num <= 0.0 || den <= 0.0 {
            return None;
        }
        num / den
    } else if let Ok(v) = dia_part.parse::<f64>() {
        // Numbered screw sizes 0..=12 written without '#' (e.g. "10-32", "8-32", "6-32")
        // vs decimal inch ("0.25-20", "1-8", "1.25-7").
        if v >= 2.0 && v <= 12.0 && (v - v.round()).abs() < 1e-6 && !dia_part.contains('.') {
            0.060 + 0.013 * v
        } else if v > 0.0 {
            v
        } else {
            return None;
        }
    } else {
        return None;
    };

    Some((major_in * 25.4, 25.4 / tpi))
}

/// Parse ISO Metric (`"M8x1.25"`, `"M10x1.5-6H"`, `"M8"`) or Unified Inch (`"1/4-20 UNC"`,
/// `"#10-32 UNF"`, `"3/8-16"`) thread specifications into exact millimeter thread geometry.
pub fn parse_thread_mill_spec(spec: &str) -> Option<ThreadMillSpec> {
    let trimmed = spec.trim();
    if trimmed.is_empty() {
        return None;
    }

    // 1. Direct ISO metric `"M<D>x<P>"` (also strips optional trailing tolerance class like `-6H` / ` 6g`)
    let core = trimmed.split_whitespace().next().unwrap_or(trimmed);
    let iso_head = core.split('-').next().unwrap_or(core);
    if let Some((d, p)) = parse_iso_metric(iso_head) {
        return build_spec(trimmed, d, p);
    }

    // 2. ISO metric coarse shorthand `"M8"`, `"M10"`, etc.
    if let Some(rest) = iso_head.strip_prefix('M').or_else(|| iso_head.strip_prefix('m')) {
        if let Ok(d) = rest.parse::<f64>() {
            if let Some(p) = iso_metric_coarse_pitch(d) {
                return build_spec(trimmed, d, p);
            }
        }
    }

    // 3. Unified Inch (UNC / UNF / UN)
    if let Some((d_mm, p_mm)) = parse_unified_inch(trimmed) {
        return build_spec(trimmed, d_mm, p_mm);
    }

    None
}

/// Resolve thread spec string from operation `spec` field or fallback tool `spec` field.
pub fn resolve_thread_spec<'a>(
    op: &'a ExpandedOp,
    tool: &'a HashMap<String, EvalVal>,
) -> Option<&'a str> {
    op.fields
        .get("spec")
        .and_then(EvalVal::as_str)
        .or_else(|| tool.get("spec").and_then(EvalVal::as_str))
}

pub fn parse_thread_side(val: Option<&EvalVal>) -> Result<ThreadSide, String> {
    let Some(v) = val else {
        return Ok(ThreadSide::Inside);
    };
    let raw = v.as_str().ok_or_else(|| "<non-string>".to_string())?;
    match raw.trim().to_ascii_lowercase().as_str() {
        "inside" | "id" | "internal" => Ok(ThreadSide::Inside),
        "outside" | "od" | "external" => Ok(ThreadSide::Outside),
        _ => Err(raw.to_string()),
    }
}

pub fn parse_thread_hand(val: Option<&EvalVal>) -> Result<ThreadHand, String> {
    let Some(v) = val else {
        return Ok(ThreadHand::Right);
    };
    let raw = v.as_str().ok_or_else(|| "<non-string>".to_string())?;
    match raw.trim().to_ascii_lowercase().as_str() {
        "right" | "rh" => Ok(ThreadHand::Right),
        "left" | "lh" => Ok(ThreadHand::Left),
        _ => Err(raw.to_string()),
    }
}

pub fn parse_thread_direction(val: Option<&EvalVal>) -> Result<ThreadCutDirection, String> {
    let Some(v) = val else {
        return Ok(ThreadCutDirection::Climb);
    };
    let raw = v.as_str().ok_or_else(|| "<non-string>".to_string())?;
    match raw.trim().to_ascii_lowercase().as_str() {
        "climb" => Ok(ThreadCutDirection::Climb),
        "conventional" | "conv" => Ok(ThreadCutDirection::Conventional),
        _ => Err(raw.to_string()),
    }
}

/// Resolve effective number of cutting teeth along the axial body of a thread mill.
/// `teeth: 1` = single-point; `teeth: N` (N > 1) = multi-form.
/// If `teeth` is omitted and `flute_len >= 1.5 * pitch`, infers multi-form teeth count from `flute_len / pitch`.
pub fn resolve_effective_teeth(tool: &HashMap<String, EvalVal>, pitch_mm: f64) -> usize {
    if let Some(t) = q_val(tool.get("teeth"), &[Dimension::Count]) {
        return (t.round() as usize).max(1);
    }
    if let Some(fl) = q_val(tool.get("flute_len"), &[Dimension::Length]) {
        if pitch_mm > 0.05 && fl >= pitch_mm * 1.5 {
            return ((fl / pitch_mm).floor() as usize).max(1);
        }
    }
    1
}

/// Material-aware default radial pass count when `passes:` is omitted.
/// Stainless steel defaults to 2 radial passes; Titanium defaults to 3; others default to 1.
pub fn resolve_default_passes(material: &str) -> usize {
    let m = material.to_ascii_lowercase();
    if m.contains("titanium") || m.contains("ti-6al") || m.contains("ti6al") || m.contains("inconel") {
        3
    } else if m.contains("stainless")
        || m.contains("304")
        || m.contains("316")
        || m.contains("17-4")
        || m.contains("sus")
    {
        2
    } else {
        1
    }
}

pub fn resolve_passes(op: &ExpandedOp, material: &str) -> usize {
    if let Some(p) = q_val(op.fields.get("passes"), &[Dimension::Count]) {
        (p.round() as usize).clamp(1, 10)
    } else {
        resolve_default_passes(material)
    }
}

/// Compute cumulative radial depth fractions for multi-pass thread milling plus optional spring pass.
/// Returns `Vec<(cumulative_fraction, is_spring_pass)>`.
pub fn radial_pass_schedule(passes: usize, spring_pass: bool) -> Vec<(f64, bool)> {
    let n = passes.clamp(1, 10);
    let mut out: Vec<(f64, bool)> = match n {
        1 => vec![(1.0, false)],
        2 => vec![(0.65, false), (1.0, false)],
        3 => vec![(0.50, false), (0.80, false), (1.0, false)],
        _ => (1..=n)
            .map(|k| {
                let frac = if k == n {
                    1.0
                } else {
                    ((k as f64) / (n as f64)).sqrt()
                };
                (frac, false)
            })
            .collect(),
    };
    if spring_pass {
        out.push((1.0, true));
    }
    out
}

/// Exact number of full 360-degree helical turns required to thread `depth_mm` at `pitch_mm`
/// with an axial tooth count of `teeth`.
/// - Single-point (`teeth == 1`): `ceil(depth / pitch)`
/// - Full multi-form (`teeth * pitch >= depth`): `1`
/// - Partial multi-form: `ceil(depth / pitch) - (teeth - 1)` (>= 1)
pub fn effective_helical_turns(depth_mm: f64, pitch_mm: f64, teeth: usize) -> usize {
    if pitch_mm <= 1e-6 || depth_mm <= 1e-6 {
        return 1;
    }
    let total_pitches = (depth_mm / pitch_mm).ceil().max(1.0) as usize;
    total_pitches.saturating_sub(teeth.saturating_sub(1)).max(1)
}

/// Derive exact G02/G03 orbit direction, bottom-up vs top-down Z travel, and G41/G42 CRC code
/// from `(side, hand, direction)` for a CW (`M03`) spindle.
pub fn thread_kinematics(
    side: ThreadSide,
    hand: ThreadHand,
    direction: ThreadCutDirection,
) -> ThreadKinematics {
    // Under CW spindle (M03):
    // - Internal climb = CCW (G03), Internal conventional = CW (G02)
    // - External climb = CW (G02), External conventional = CCW (G03)
    let is_ccw = (side == ThreadSide::Inside) == (direction == ThreadCutDirection::Climb);
    // Right-hand screw advances +Z on CCW orbit and -Z on CW orbit; Left-hand is opposite.
    let bottom_up = is_ccw ^ (hand == ThreadHand::Left);
    let crc_code = match direction {
        ThreadCutDirection::Climb => "G41",
        ThreadCutDirection::Conventional => "G42",
    };
    let main_arc_kind = if is_ccw { "arc_ccw" } else { "arc_cw" };
    // Internal semicircle curves the same way as the bore; external tangent lead arc curves outside the boss.
    let lead_arc_kind = match side {
        ThreadSide::Inside => main_arc_kind,
        ThreadSide::Outside => {
            if is_ccw {
                "arc_cw"
            } else {
                "arc_ccw"
            }
        }
    };
    ThreadKinematics {
        is_ccw,
        bottom_up,
        crc_code,
        main_arc_kind,
        lead_arc_kind,
    }
}

/// Compute centerline feedrate scaling factor for concave (internal) or convex (external) helical milling.
///
/// For internal threads in `cam` or `wear` mode, the cutter center orbits at `R_orbit = R_cut - R_tool`,
/// so centerline feed MUST be scaled down by `R_orbit / R_cut` to keep peripheral tooth chip load exact.
/// In `controller` comp mode, the controller applies the compensation and scales the programmed contour feed.
pub(crate) fn centerline_feed_scale(
    side: ThreadSide,
    r_cut: f64,
    r_tool: f64,
    comp_mode: MillCompMode,
) -> f64 {
    if comp_mode == MillCompMode::Controller {
        return 1.0;
    }
    match side {
        ThreadSide::Inside => {
            let r_orbit = (r_cut - r_tool).max(0.05);
            (r_orbit / r_cut.max(0.1)).clamp(0.08, 1.0)
        }
        ThreadSide::Outside => {
            let r_orbit = r_cut + r_tool;
            (r_orbit / r_cut.max(0.1)).clamp(1.0, 1.5)
        }
    }
}

/// Compute Process Health surface-speed window `(vc_min, vc_max)` in m/min for coated/solid carbide thread mills.
pub fn thread_mill_vc_window(mechanics_name: &str, is_tsc: bool) -> (f64, f64) {
    match mechanics_name {
        "Aluminum Alloy" => (120.0, 350.0),
        "Stainless Steel" => {
            if is_tsc {
                (50.0, 110.0)
            } else {
                (40.0, 90.0)
            }
        }
        "Titanium Alloy (Ti-6Al-4V)" => (25.0, 55.0),
        "Alloy Steel" => (55.0, 125.0),
        "Cast Iron" => (65.0, 145.0),
        "Brass / Copper Alloy" => (110.0, 280.0),
        "Engineering Polymer (Acetal/Delrin)" => (100.0, 280.0),
        _ => (70.0, 150.0), // Mild / Carbon Steel
    }
}

/// Compute Process Health optimal peripheral chip-load window `(fz_min, fz_max)` in mm/tooth for thread mills.
pub fn thread_mill_fz_window(mechanics_name: &str, tdia_mm: f64) -> (f64, f64) {
    let scale = (tdia_mm.max(2.0) / 8.0).clamp(0.65, 1.45);
    let (lo, hi) = match mechanics_name {
        "Aluminum Alloy" | "Brass / Copper Alloy" | "Engineering Polymer (Acetal/Delrin)" => {
            (0.018, 0.075)
        }
        "Stainless Steel" => (0.012, 0.045),
        "Titanium Alloy (Ti-6Al-4V)" => (0.010, 0.035),
        "Alloy Steel" => (0.014, 0.050),
        _ => (0.015, 0.058), // Mild Steel / Cast Iron
    };
    (
        (lo * scale).clamp(0.008, 0.05),
        (hi * scale).clamp(0.025, 0.12),
    )
}

/// Compute Process Health cutting engagement & deflection parameters for a `thread_mill` operation.
pub fn evaluate_thread_mill_physics(
    op: &ExpandedOp,
    tool: Option<&HashMap<String, EvalVal>>,
    material: &str,
) -> ThreadMillPhysics {
    let empty = HashMap::new();
    let tf = tool.unwrap_or(&empty);
    let tdia = q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter])
        .unwrap_or(6.0)
        .max(1.0);
    let spec_opt = resolve_thread_spec(op, tf).and_then(parse_thread_mill_spec);
    let side = parse_thread_side(op.fields.get("side")).unwrap_or(ThreadSide::Inside);
    let comp_mode = resolve_mill_comp_mode(op, tf);
    let pitch = spec_opt
        .as_ref()
        .map(|s| s.pitch_mm)
        .or_else(|| q_val(tf.get("pitch"), &[Dimension::Length]))
        .unwrap_or(1.25);
    let z_top = q_val(op.fields.get("z_top"), &[Dimension::Length]).unwrap_or(0.0);
    let depth = q_val(op.fields.get("depth"), &[Dimension::Length])
        .or_else(|| q_val(op.fields.get("z_bottom"), &[Dimension::Length]).map(|zb| (z_top - zb).abs()))
        .unwrap_or(10.0)
        .max(pitch);
    let teeth = resolve_effective_teeth(tf, pitch);
    let passes = resolve_passes(op, material);
    let schedule = radial_pass_schedule(passes, false);
    let max_pass_delta = schedule
        .iter()
        .scan(0.0_f64, |prev, &(frac, _)| {
            let d = (frac - *prev).max(0.0);
            *prev = frac;
            Some(d)
        })
        .fold(0.0_f64, f64::max)
        .max(0.2);

    let total_rad_depth = match (&spec_opt, side) {
        (Some(s), ThreadSide::Inside) => s.radial_depth_internal_mm,
        (Some(s), ThreadSide::Outside) => s.radial_depth_external_mm,
        (None, ThreadSide::Inside) => 0.5413 * pitch,
        (None, ThreadSide::Outside) => 0.6134 * pitch,
    };
    let ae_mm = (total_rad_depth * max_pass_delta).max(0.15);
    let ap_mm = ((teeth as f64) * pitch).min(depth).max(pitch);
    let r_cut = spec_opt
        .as_ref()
        .map(|s| match side {
            ThreadSide::Inside => s.major_dia_mm * 0.5,
            ThreadSide::Outside => s.minor_dia_external_mm * 0.5,
        })
        .unwrap_or(tdia * 0.75);
    let feed_scale = centerline_feed_scale(side, r_cut, tdia * 0.5, comp_mode);
    let neck_dia = q_val(tf.get("neck_dia"), &[Dimension::Length, Dimension::Diameter])
        .unwrap_or(tdia * 0.72)
        .clamp(1.0, tdia);
    let turns = effective_helical_turns(depth, pitch, teeth);

    ThreadMillPhysics {
        ap_mm,
        ae_mm,
        effective_neck_dia_mm: neck_dia,
        centerline_feed_scale: feed_scale,
        passes,
        turns_per_pass: turns,
        teeth,
    }
}

/// Compile a `thread_mill` operation into exact helical G02/G03 motion plan moves.
#[allow(clippy::too_many_arguments)]
pub fn compile_thread_mill_op(
    moves: &mut Vec<Move>,
    base: &Move,
    op: &ExpandedOp,
    prog: &ExpandedProgram,
    tool: &HashMap<String, EvalVal>,
    retract_z: f64,
    clearance_z: f64,
    periph_feed: f64,
) {
    let pts = resolve_op_points(op, prog);
    compile_thread_mill_op_with_points(
        moves,
        base,
        op,
        prog,
        tool,
        &pts,
        None,
        retract_z,
        clearance_z,
        periph_feed,
    );
}

/// Compile a `thread_mill` operation with pre-ordered hole coordinates and optional
/// clamp/boss clearance context for smart low-plane hopping between internal threaded holes.
#[allow(clippy::too_many_arguments)]
pub fn compile_thread_mill_op_with_points(
    moves: &mut Vec<Move>,
    base: &Move,
    op: &ExpandedOp,
    prog: &ExpandedProgram,
    tool: &HashMap<String, EvalVal>,
    pts: &[(f64, f64)],
    clearance_ctx: Option<&crate::hole_opt::HoleClearanceContext>,
    retract_z: f64,
    clearance_z: f64,
    periph_feed: f64,
) {
    if pts.is_empty() {
        return;
    }

    let Some(spec_str) = resolve_thread_spec(op, tool) else {
        return;
    };
    let Some(spec) = parse_thread_mill_spec(spec_str) else {
        return;
    };

    let side = parse_thread_side(op.fields.get("side")).unwrap_or(ThreadSide::Inside);
    let hand = parse_thread_hand(op.fields.get("hand")).unwrap_or(ThreadHand::Right);
    let direction = parse_thread_direction(op.fields.get("direction")).unwrap_or(ThreadCutDirection::Climb);
    let comp_mode = resolve_mill_comp_mode(op, tool);
    let passes = resolve_passes(op, &prog.material);
    let spring_pass = op
        .fields
        .get("spring_pass")
        .and_then(EvalVal::as_bool)
        .unwrap_or(false);

    let z_top = q_val(op.fields.get("z_top"), &[Dimension::Length]).unwrap_or(0.0);
    let depth = q_val(op.fields.get("depth"), &[Dimension::Length])
        .or_else(|| q_val(op.fields.get("z_bottom"), &[Dimension::Length]).map(|zb| (z_top - zb).abs()))
        .unwrap_or(10.0)
        .max(spec.pitch_mm);
    let z_bot = z_top - depth;

    let tool_dia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter])
        .unwrap_or((spec.minor_dia_internal_mm * 0.75).max(2.0));
    let r_tool = r3(tool_dia * 0.5);
    let pitch = spec.pitch_mm;
    let teeth = resolve_effective_teeth(tool, pitch);
    let turns = effective_helical_turns(depth, pitch, teeth);
    let kin = thread_kinematics(side, hand, direction);
    let schedule = radial_pass_schedule(passes, spring_pass);
    let s_ccw = if kin.is_ccw { 1.0 } else { -1.0 };

    // Z trajectory: exact lead-in ramp of pitch/4, `turns` full 360° helical turns, lead-out ramp of pitch/4.
    // Guarantees lowest Z never drops below z_bot = z_top - depth for both bottom-up and top-down paths!
    let dz_lead = pitch * 0.25;
    let (z_entry, z_helix_start, z_helix_end, z_exit, z_step_sign) = if kin.bottom_up {
        let ze = z_bot;
        let zhs = ze + dz_lead;
        let zhe = zhs + (turns as f64) * pitch;
        let zx = zhe + dz_lead;
        (r3(ze), r3(zhs), r3(zhe), r3(zx), 1.0_f64)
    } else {
        let zx = z_bot;
        let zhe = zx + dz_lead;
        let zhs = zhe + (turns as f64) * pitch;
        let ze = zhs + dz_lead;
        (r3(ze), r3(zhs), r3(zhe), r3(zx), -1.0_f64)
    };
    let z_approach = r3((z_top + clearance_z).max(z_entry + 0.5).max(z_exit + 0.5));
    let approach_feed = (periph_feed * 2.0).clamp(300.0, 1200.0).round();

    let mut at_retract_z = true;
    moves.push(Move {
        kind: "rapid".into(),
        z: Some(retract_z),
        ..base.clone()
    });

    for (hole_idx, &(px_raw, py_raw)) in pts.iter().enumerate() {
        let cx = r3(px_raw);
        let cy = r3(py_raw);
        let mut emitted_cad = false;

        match side {
            ThreadSide::Inside => {
                // Rapid to hole center at current safe Z (retract_z or unobstructed z_approach),
                // then descend to z_approach if currently above it.
                moves.push(Move {
                    kind: "rapid".into(),
                    x: Some(cx),
                    y: Some(cy),
                    ..base.clone()
                });
                if at_retract_z {
                    moves.push(Move {
                        kind: "rapid".into(),
                        z: Some(z_approach),
                        ..base.clone()
                    });
                    at_retract_z = false;
                }

                for (pass_idx, &(rad_frac, is_spring)) in schedule.iter().enumerate() {
                    let r_cut = spec.minor_dia_internal_mm * 0.5
                        + rad_frac * spec.radial_depth_internal_mm;
                    let r_orbit_raw = (r_cut - r_tool).max(0.10);
                    let r_half = r3(0.5 * r_orbit_raw).max(0.05);
                    let r_orbit = r3(2.0 * r_half);

                    let feed_scale = centerline_feed_scale(side, r_cut, r_tool, comp_mode);
                    let cut_feed = r2((periph_feed * feed_scale).max(10.0));
                    let lead_feed = r2((cut_feed * 0.85).max(10.0));

                    let d_comp = if comp_mode == MillCompMode::Controller {
                        r_tool
                    } else {
                        0.0
                    };
                    let r_lead_prog = r3(r_half + d_comp);
                    let r_main_prog = r3(r_orbit + d_comp);

                    let acx = r3(cx + r_half);
                    let p_arc_start = (r3(acx - r_lead_prog), cy);
                    let p_engage = (r3(acx + r_lead_prog), cy);

                    // 1 & 2. Position, activate G41/G42 tangentially, and descend to z_entry
                    let mut descend_meta = json!({
                        "thread_mill": {
                            "spec": spec.designation,
                            "side": "inside",
                            "hand": hand.as_str(),
                            "direction": direction.as_str(),
                            "pitch_mm": r3(pitch),
                            "major_dia_mm": r3(spec.major_dia_mm),
                            "minor_dia_mm": r3(spec.minor_dia_internal_mm),
                            "pass": pass_idx + 1,
                            "spring_pass": is_spring,
                            "teeth": teeth,
                            "turns": turns,
                            "feed_scale": r3(feed_scale),
                        }
                    });
                    if !emitted_cad {
                        emitted_cad = true;
                        descend_meta["cad_event"] = json!({
                            "kind": "hole",
                            "x": r2(cx),
                            "y": r2(cy),
                            "z_top": r2(z_top),
                            "depth": r2(depth),
                            "dia": r2(spec.major_dia_mm),
                            "hole_kind": "thread_mill",
                            "tip_angle_deg": 180.0,
                        });
                    }

                    if comp_mode == MillCompMode::Controller {
                        // In controller CRC mode (D = R_tool), activate G41/G42 in open air at z_approach
                        // along a 100% tangent linear move parallel to (0, -s_ccw) of length > R_tool.
                        // This places the compensated tool center at exact (cx, cy) with zero 90-deg
                        // interference corner before descending straight down the pilot hole center.
                        let d_lin = r3(r_tool + 0.5);
                        let pre_y = r3(cy + s_ccw * d_lin);
                        moves.push(Move {
                            kind: "linear".into(),
                            x: Some(p_arc_start.0),
                            y: Some(pre_y),
                            z: Some(z_approach),
                            feed: Some(approach_feed),
                            feed_mode: Some("mm_min".into()),
                            ..base.clone()
                        });
                        moves.push(Move {
                            kind: "linear".into(),
                            x: Some(p_arc_start.0),
                            y: Some(p_arc_start.1),
                            z: Some(z_approach),
                            feed: Some(lead_feed),
                            feed_mode: Some("mm_min".into()),
                            meta: json!({
                                "crc": kin.crc_code,
                                "comp_mode": "controller",
                                "crc_lead_in": true,
                            }),
                            ..base.clone()
                        });
                        descend_meta["comp_mode"] = json!("controller");
                        descend_meta["crc_active"] = json!(kin.crc_code);
                        moves.push(Move {
                            kind: "linear".into(),
                            x: Some(p_arc_start.0),
                            y: Some(p_arc_start.1),
                            z: Some(z_entry),
                            feed: Some(approach_feed),
                            feed_mode: Some("mm_min".into()),
                            meta: descend_meta,
                            ..base.clone()
                        });
                    } else {
                        moves.push(Move {
                            kind: "linear".into(),
                            x: Some(cx),
                            y: Some(cy),
                            z: Some(z_entry),
                            feed: Some(approach_feed),
                            feed_mode: Some("mm_min".into()),
                            meta: descend_meta,
                            ..base.clone()
                        });

                        if comp_mode == MillCompMode::Wear {
                            let pilot_clear = (spec.minor_dia_internal_mm * 0.5 - r_tool).max(0.08);
                            let d_lin = r3((pilot_clear * 0.45).clamp(0.05, 0.40));
                            let pre_y = r3(cy + s_ccw * d_lin);
                            moves.push(Move {
                                kind: "linear".into(),
                                x: Some(cx),
                                y: Some(pre_y),
                                z: Some(z_entry),
                                feed: Some(approach_feed),
                                feed_mode: Some("mm_min".into()),
                                ..base.clone()
                            });
                            moves.push(Move {
                                kind: "linear".into(),
                                x: Some(p_arc_start.0),
                                y: Some(p_arc_start.1),
                                z: Some(z_entry),
                                feed: Some(lead_feed),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({
                                    "crc": kin.crc_code,
                                    "comp_mode": "wear",
                                    "crc_lead_in": true,
                                }),
                                ..base.clone()
                            });
                        }
                    }

                    // 3. Smooth tangential semicircular lead-in arc into thread wall ramping Z by pitch/4
                    let lead_in_meta = if comp_mode != MillCompMode::Cam {
                        json!({
                            "comp_mode": comp_mode.as_str(),
                            "crc_active": kin.crc_code,
                            "arc_lead_in": true,
                        })
                    } else {
                        json!({ "arc_lead_in": true })
                    };
                    moves.push(Move {
                        kind: kin.lead_arc_kind.into(),
                        x: Some(p_engage.0),
                        y: Some(p_engage.1),
                        z: Some(z_helix_start),
                        i: Some(r3(acx - p_arc_start.0)),
                        j: Some(0.0),
                        feed: Some(lead_feed),
                        feed_mode: Some("mm_min".into()),
                        meta: lead_in_meta,
                        ..base.clone()
                    });

                    // 4. Exact helical G03/G02 thread turns (full 360 deg per turn with inverse-radius feed scaling)
                    for t in 1..=turns {
                        let z_t = if t == turns {
                            z_helix_end
                        } else {
                            r3(z_helix_start + z_step_sign * (t as f64) * pitch)
                        };
                        let mut helix_meta = json!({
                            "force_xy": true,
                            "thread_mill_helix": true,
                            "spec": spec.designation,
                            "turn": t,
                            "turns": turns,
                            "pass": pass_idx + 1,
                            "spring_pass": is_spring,
                        });
                        if comp_mode != MillCompMode::Cam {
                            helix_meta["comp_mode"] = json!(comp_mode.as_str());
                            helix_meta["crc_active"] = json!(kin.crc_code);
                        }
                        moves.push(Move {
                            kind: kin.main_arc_kind.into(),
                            x: Some(p_engage.0),
                            y: Some(p_engage.1),
                            z: Some(z_t),
                            i: Some(r3(-r_main_prog)),
                            j: Some(0.0),
                            feed: Some(cut_feed),
                            feed_mode: Some("mm_min".into()),
                            meta: helix_meta,
                            ..base.clone()
                        });
                    }

                    // 5. Smooth tangential semicircular lead-out arc back toward hole center ramping Z by pitch/4
                    let lead_out_meta = if comp_mode != MillCompMode::Cam {
                        json!({
                            "comp_mode": comp_mode.as_str(),
                            "crc_active": kin.crc_code,
                            "arc_lead_out": true,
                        })
                    } else {
                        json!({ "arc_lead_out": true })
                    };
                    moves.push(Move {
                        kind: kin.lead_arc_kind.into(),
                        x: Some(p_arc_start.0),
                        y: Some(p_arc_start.1),
                        z: Some(z_exit),
                        i: Some(r3(acx - p_engage.0)),
                        j: Some(0.0),
                        feed: Some(lead_feed),
                        feed_mode: Some("mm_min".into()),
                        meta: lead_out_meta,
                        ..base.clone()
                    });

                    // 6. Cancel G40 back to hole center
                    if comp_mode == MillCompMode::Wear {
                        let pilot_clear = (spec.minor_dia_internal_mm * 0.5 - r_tool).max(0.08);
                        let d_lin = r3((pilot_clear * 0.45).clamp(0.05, 0.40));
                        let post_y = r3(cy - s_ccw * d_lin);
                        moves.push(Move {
                            kind: "linear".into(),
                            x: Some(cx),
                            y: Some(post_y),
                            z: Some(z_exit),
                            feed: Some(lead_feed),
                            feed_mode: Some("mm_min".into()),
                            meta: json!({
                                "crc": "G40",
                                "comp_mode": "wear",
                                "crc_lead_out": true,
                            }),
                            ..base.clone()
                        });
                        moves.push(Move {
                            kind: "linear".into(),
                            x: Some(cx),
                            y: Some(cy),
                            z: Some(z_exit),
                            feed: Some(approach_feed),
                            feed_mode: Some("mm_min".into()),
                            ..base.clone()
                        });
                    } else if comp_mode == MillCompMode::Controller {
                        // Retract straight up hole center (compensated center stays at exact (cx, cy)),
                        // then cancel G40 in open air at z_approach along a 100% tangent linear move.
                        let d_lin = r3(r_tool + 0.5);
                        let post_y = r3(cy - s_ccw * d_lin);
                        moves.push(Move {
                            kind: "linear".into(),
                            x: Some(p_arc_start.0),
                            y: Some(p_arc_start.1),
                            z: Some(z_approach),
                            feed: Some(approach_feed),
                            feed_mode: Some("mm_min".into()),
                            meta: json!({
                                "comp_mode": "controller",
                                "crc_active": kin.crc_code,
                            }),
                            ..base.clone()
                        });
                        moves.push(Move {
                            kind: "linear".into(),
                            x: Some(p_arc_start.0),
                            y: Some(post_y),
                            z: Some(z_approach),
                            feed: Some(lead_feed),
                            feed_mode: Some("mm_min".into()),
                            meta: json!({
                                "crc": "G40",
                                "comp_mode": "controller",
                                "crc_lead_out": true,
                            }),
                            ..base.clone()
                        });
                    }
                }

                // Feed cleanly out of hole center to clearance Z (wear/cam), then hop low if
                // unobstructed to the next hole or retract to full retract_z over obstacles/at end.
                if comp_mode != MillCompMode::Controller {
                    moves.push(Move {
                        kind: "linear".into(),
                        x: Some(cx),
                        y: Some(cy),
                        z: Some(z_approach),
                        feed: Some(approach_feed),
                        feed_mode: Some("mm_min".into()),
                        ..base.clone()
                    });
                }
                let can_hop_low = if let (Some(ctx), Some(&next_pt)) =
                    (clearance_ctx, pts.get(hole_idx + 1))
                {
                    let env_r = (spec.major_dia_mm * 0.5).max(r_tool)
                        + if comp_mode == MillCompMode::Controller {
                            r_tool + 0.5
                        } else {
                            0.0
                        };
                    ctx.is_hop_unobstructed(
                        (px_raw, py_raw),
                        next_pt,
                        z_approach,
                        retract_z,
                        clearance_z,
                        env_r,
                        Some(tool),
                        !ctx.is_multistage,
                    )
                } else {
                    false
                };
                if !can_hop_low {
                    moves.push(Move {
                        kind: "rapid".into(),
                        z: Some(retract_z),
                        ..base.clone()
                    });
                    at_retract_z = true;
                }
            }
            ThreadSide::Outside => {
                let d_comp = if comp_mode == MillCompMode::Controller {
                    r_tool
                } else {
                    0.0
                };
                let r_lead_phys = r3((0.35 * spec.major_dia_mm).clamp(1.5, 6.0));
                let r_lead_prog = r3(r_lead_phys + d_comp);
                let d_lin = if comp_mode == MillCompMode::Controller {
                    r3(r_tool + 1.0)
                } else if comp_mode == MillCompMode::Wear {
                    1.0
                } else {
                    0.0
                };

                for (pass_idx, &(rad_frac, is_spring)) in schedule.iter().enumerate() {
                    let r_cut = spec.major_dia_mm * 0.5
                        - rad_frac * spec.radial_depth_external_mm;
                    let r_orbit = r3(r_cut + r_tool);
                    let r_main_prog = r3((r_orbit - d_comp).max(0.2));

                    let feed_scale = centerline_feed_scale(side, r_cut, r_tool, comp_mode);
                    let cut_feed = r2((periph_feed * feed_scale).max(10.0));
                    let lead_feed = r2((cut_feed * 0.85).max(10.0));

                    let p_engage = (r3(cx + r_main_prog), cy);
                    let c_lead = (r3(p_engage.0 + r_lead_prog), cy);
                    // External tangent quarter-circle:
                    // For CW main orbit (s_ccw = -1): lead-in starts at +Y from c_lead, sweeps CCW (G03) to p_engage.
                    // For CCW main orbit (s_ccw = +1): lead-in starts at -Y from c_lead, sweeps CW (G02) to p_engage.
                    let p_in = (c_lead.0, r3(cy - s_ccw * r_lead_prog));
                    let p_out = (c_lead.0, r3(cy + s_ccw * r_lead_prog));
                    let p_pre = (r3(p_in.0 + d_lin), p_in.1);
                    let p_post = (r3(p_out.0 + d_lin), p_out.1);

                    if pass_idx == 0 {
                        moves.push(Move {
                            kind: "rapid".into(),
                            x: Some(p_pre.0),
                            y: Some(p_pre.1),
                            ..base.clone()
                        });
                        moves.push(Move {
                            kind: "rapid".into(),
                            z: Some(z_approach),
                            ..base.clone()
                        });
                    } else {
                        // Safe reposition in open air outside boss between passes
                        moves.push(Move {
                            kind: "linear".into(),
                            z: Some(z_approach),
                            feed: Some(approach_feed),
                            feed_mode: Some("mm_min".into()),
                            ..base.clone()
                        });
                        moves.push(Move {
                            kind: "linear".into(),
                            x: Some(p_pre.0),
                            y: Some(p_pre.1),
                            z: Some(z_approach),
                            feed: Some(approach_feed),
                            feed_mode: Some("mm_min".into()),
                            ..base.clone()
                        });
                    }

                    // 1. Descend in open air outside boss to z_entry
                    moves.push(Move {
                        kind: "linear".into(),
                        x: Some(p_pre.0),
                        y: Some(p_pre.1),
                        z: Some(z_entry),
                        feed: Some(approach_feed),
                        feed_mode: Some("mm_min".into()),
                        meta: json!({
                            "thread_mill": {
                                "spec": spec.designation,
                                "side": "outside",
                                "hand": hand.as_str(),
                                "direction": direction.as_str(),
                                "pitch_mm": r3(pitch),
                                "major_dia_mm": r3(spec.major_dia_mm),
                                "minor_dia_mm": r3(spec.minor_dia_external_mm),
                                "pass": pass_idx + 1,
                                "spring_pass": is_spring,
                                "teeth": teeth,
                                "turns": turns,
                                "feed_scale": r3(feed_scale),
                            }
                        }),
                        ..base.clone()
                    });

                    // 2. Activate G41/G42 on tangent linear lead-in outside boss
                    if comp_mode != MillCompMode::Cam {
                        moves.push(Move {
                            kind: "linear".into(),
                            x: Some(p_in.0),
                            y: Some(p_in.1),
                            z: Some(z_entry),
                            feed: Some(lead_feed),
                            feed_mode: Some("mm_min".into()),
                            meta: json!({
                                "crc": kin.crc_code,
                                "comp_mode": comp_mode.as_str(),
                                "crc_lead_in": true,
                            }),
                            ..base.clone()
                        });
                    }

                    // 3. Tangential 90-deg external lead-in arc into boss thread wall ramping Z by pitch/4
                    let lead_in_meta = if comp_mode != MillCompMode::Cam {
                        json!({
                            "comp_mode": comp_mode.as_str(),
                            "crc_active": kin.crc_code,
                            "arc_lead_in": true,
                        })
                    } else {
                        json!({ "arc_lead_in": true })
                    };
                    moves.push(Move {
                        kind: kin.lead_arc_kind.into(),
                        x: Some(p_engage.0),
                        y: Some(p_engage.1),
                        z: Some(z_helix_start),
                        i: Some(0.0),
                        j: Some(r3(c_lead.1 - p_in.1)),
                        feed: Some(lead_feed),
                        feed_mode: Some("mm_min".into()),
                        meta: lead_in_meta,
                        ..base.clone()
                    });

                    // 4. Main helical turns around external boss
                    for t in 1..=turns {
                        let z_t = if t == turns {
                            z_helix_end
                        } else {
                            r3(z_helix_start + z_step_sign * (t as f64) * pitch)
                        };
                        let mut helix_meta = json!({
                            "force_xy": true,
                            "thread_mill_helix": true,
                            "spec": spec.designation,
                            "turn": t,
                            "turns": turns,
                            "pass": pass_idx + 1,
                            "spring_pass": is_spring,
                        });
                        if comp_mode != MillCompMode::Cam {
                            helix_meta["comp_mode"] = json!(comp_mode.as_str());
                            helix_meta["crc_active"] = json!(kin.crc_code);
                        }
                        moves.push(Move {
                            kind: kin.main_arc_kind.into(),
                            x: Some(p_engage.0),
                            y: Some(p_engage.1),
                            z: Some(z_t),
                            i: Some(r3(cx - p_engage.0)),
                            j: Some(0.0),
                            feed: Some(cut_feed),
                            feed_mode: Some("mm_min".into()),
                            meta: helix_meta,
                            ..base.clone()
                        });
                    }

                    // 5. Tangential 90-deg external lead-out arc ramping Z by pitch/4
                    let lead_out_meta = if comp_mode != MillCompMode::Cam {
                        json!({
                            "comp_mode": comp_mode.as_str(),
                            "crc_active": kin.crc_code,
                            "arc_lead_out": true,
                        })
                    } else {
                        json!({ "arc_lead_out": true })
                    };
                    moves.push(Move {
                        kind: kin.lead_arc_kind.into(),
                        x: Some(p_out.0),
                        y: Some(p_out.1),
                        z: Some(z_exit),
                        i: Some(r3(c_lead.0 - p_engage.0)),
                        j: Some(0.0),
                        feed: Some(lead_feed),
                        feed_mode: Some("mm_min".into()),
                        meta: lead_out_meta,
                        ..base.clone()
                    });

                    // 6. Cancel G40 in open air outside boss
                    if comp_mode != MillCompMode::Cam {
                        moves.push(Move {
                            kind: "linear".into(),
                            x: Some(p_post.0),
                            y: Some(p_post.1),
                            z: Some(z_exit),
                            feed: Some(lead_feed),
                            feed_mode: Some("mm_min".into()),
                            meta: json!({
                                "crc": "G40",
                                "comp_mode": comp_mode.as_str(),
                                "crc_lead_out": true,
                            }),
                            ..base.clone()
                        });
                    }
                }

                moves.push(Move {
                    kind: "linear".into(),
                    z: Some(z_approach),
                    feed: Some(approach_feed),
                    feed_mode: Some("mm_min".into()),
                    ..base.clone()
                });
                moves.push(Move {
                    kind: "rapid".into(),
                    z: Some(retract_z),
                    ..base.clone()
                });
            }
        }
    }
}

/// Static safety validator for `thread_mill` operations (invoked from `validator.rs`).
///
/// Validates:
/// - `side`, `hand`, `direction`, `passes`, `spec`
/// - Cutter diameter `< minor_dia` for internal threads (prevents pilot-wall crash)
/// - Multi-form cutter `pitch` matches `spec` pitch
/// - Prior pilot hole / circular bore existence, minor-diameter band, and depth for internal threads
#[allow(clippy::too_many_arguments)]
pub fn validate_thread_mill_op(
    op: &ExpandedOp,
    prog: &ExpandedProgram,
    tool_name: &str,
    tool: &HashMap<String, EvalVal>,
    pts: &[(f64, f64)],
    eff_z_top: f64,
    cut_depth: f64,
    drilled_holes: &HashMap<(i64, i64), (f64, f64, f64)>,
    circular_pockets: &HashMap<(i64, i64), (f64, f64)>,
    s_title: &str,
    st_title: &str,
    report: &mut ValidationReport,
) {
    let side = match parse_thread_side(op.fields.get("side")) {
        Ok(s) => s,
        Err(bad) => {
            report.add_error(
                "CNC-M15",
                "invalid_thread_mill_side",
                format!("Operation 'thread_mill' has unknown side '{bad}'. Expected 'inside' or 'outside'."),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Set `side: inside` (internal hole thread) or `side: outside` (external boss thread)."),
            );
            ThreadSide::Inside
        }
    };

    if let Err(bad) = parse_thread_hand(op.fields.get("hand")) {
        report.add_error(
            "CNC-M15",
            "invalid_thread_mill_hand",
            format!("Operation 'thread_mill' has unknown hand '{bad}'. Expected 'right' or 'left'."),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Set `hand: right` (default) or `hand: left`."),
        );
    }

    if let Err(bad) = parse_thread_direction(op.fields.get("direction")) {
        report.add_error(
            "CNC-M15",
            "invalid_thread_mill_direction",
            format!("Operation 'thread_mill' has unknown direction '{bad}'. Expected 'climb' or 'conventional'."),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Set `direction: climb` (default, bottom-up for RH internal) or `direction: conventional`."),
        );
    }

    if let Some(p_val) = op.fields.get("passes") {
        let ok = p_val
            .as_qty()
            .filter(|q| q.dimension == Dimension::Count)
            .is_some_and(|q| q.value >= 1.0 && q.value <= 10.0);
        if !ok {
            report.add_error(
                "CNC-M15",
                "invalid_thread_mill_passes",
                "Operation 'thread_mill' parameter 'passes' must be an integer between 1 and 10.",
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Set `passes: 1` (aluminum/mild steel) or `passes: 2`..`3` (stainless/titanium)."),
            );
        }
    }

    let spec_str = resolve_thread_spec(op, tool).unwrap_or("");
    let Some(spec) = parse_thread_mill_spec(spec_str) else {
        report.add_error(
            "CNC-U14",
            "invalid_thread_mill_spec",
            format!(
                "Thread mill operation using tool '{tool_name}' requires a valid ISO metric or UNC/UNF thread spec (e.g. \"M8x1.25\" or \"1/4-20 UNC\"), got '{spec_str}'."
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Provide `spec: \"M8x1.25\"` on the thread_mill op or tool declaration."),
        );
        return;
    };

    let tdia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(0.0);
    if tdia <= 0.0 {
        report.add_error(
            "CNC-U14",
            "invalid_tool_dia",
            format!("Thread mill tool '{tool_name}' must declare a positive cutting diameter 'dia'."),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Declare `dia: <N>mm` smaller than the internal thread minor diameter."),
        );
        return;
    }

    // 1. Validate tool diameter fits inside internal minor diameter
    if side == ThreadSide::Inside {
        if tdia >= spec.minor_dia_internal_mm - 0.05 {
            report.add_error(
                "CNC-M02",
                "thread_mill_dia_exceeds_minor",
                format!(
                    "Thread mill '{tool_name}' diameter (Ø{tdia:.2}mm) is >= internal '{}' minor diameter (Ø{:.2}mm) — cutter will crash into pilot bore wall!",
                    spec.designation, spec.minor_dia_internal_mm
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Select a thread mill with cutting diameter strictly smaller than the thread minor diameter (typically 55%–85% of minor dia)."),
            );
        } else if tdia > spec.minor_dia_internal_mm * 0.93 {
            report.add_warning(
                "CNC-M02",
                "thread_mill_tight_clearance",
                format!(
                    "Thread mill '{tool_name}' (Ø{tdia:.2}mm) leaves minimal radial clearance ({:.2}mm) inside '{}' minor bore (Ø{:.2}mm); chip evacuation may be tight.",
                    (spec.minor_dia_internal_mm - tdia) * 0.5,
                    spec.designation,
                    spec.minor_dia_internal_mm
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Prefer a thread mill with diameter <= 85% of the minor bore diameter for clean chip evacuation."),
            );
        }
    }

    // 2. Validate tool pitch matches spec pitch for multi-form cutters
    let teeth = resolve_effective_teeth(tool, spec.pitch_mm);
    if let Some(tool_pitch) = q_val(tool.get("pitch"), &[Dimension::Length]) {
        if teeth > 1 {
            if (tool_pitch - spec.pitch_mm).abs() > 0.02 {
                report.add_error(
                    "CNC-M02",
                    "thread_mill_pitch_mismatch",
                    format!(
                        "Multi-form thread mill '{tool_name}' ({teeth} teeth, pitch {tool_pitch:.3}mm) does not match '{}' pitch ({:.3}mm).",
                        spec.designation, spec.pitch_mm
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Use a multi-form thread mill ground for the exact thread pitch, or switch to a single-point (`teeth: 1`) thread mill."),
                );
            }
        } else if tool_pitch > spec.pitch_mm + 0.02 {
            report.add_warning(
                "CNC-M02",
                "thread_mill_single_point_pitch_warning",
                format!(
                    "Single-point thread mill '{tool_name}' nominal pitch ({tool_pitch:.3}mm) is coarser than '{}' ({:.3}mm); crest flat may truncate the finer thread profile.",
                    spec.designation, spec.pitch_mm
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Verify tool tip flat width fits the finer pitch or use a matching-pitch cutter."),
            );
        }
    }

    // 3. Validate pilot hole / circular bore for internal threads
    if side == ThreadSide::Inside {
        for &(px, py) in pts {
            let key = ((px * 100.0).round() as i64, (py * 100.0).round() as i64);
            let pilot_opt: Option<(f64, f64)> = drilled_holes
                .get(&key)
                .map(|&(d, dep, _)| (d, dep))
                .or_else(|| circular_pockets.get(&key).copied());

            let Some((pilot_dia, pilot_depth)) = pilot_opt else {
                report.add_error(
                    "CNC-M02",
                    "mill_hole_sequence",
                    format!(
                        "Internal 'thread_mill' '{}' at ({px}mm, {py}mm) has no prior drilled pilot hole or pre-bored circular pocket in this setup.",
                        spec.designation
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Drill or circularly pocket the minor-diameter pilot hole before internal thread milling."),
                );
                continue;
            };

            if pilot_dia <= tdia + 0.05 {
                report.add_error(
                    "CNC-M02",
                    "thread_mill_pilot_smaller_than_cutter",
                    format!(
                        "Thread mill '{tool_name}' (Ø{tdia:.2}mm) at ({px}mm, {py}mm) cannot enter pilot hole Ø{pilot_dia:.2}mm without crashing into solid walls!"
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Enlarge the pilot hole to the ISO/Unified minor diameter or select a smaller thread mill."),
                );
            } else if pilot_dia < spec.pilot_min_mm || pilot_dia > spec.pilot_max_mm {
                report.add_error(
                    "CNC-M02",
                    "mill_thread_mill_pilot_band",
                    format!(
                        "Thread mill '{}' at ({px}mm, {py}mm) has pilot Ø{pilot_dia:.2}mm outside minor-diameter band ({:.2}..{:.2}mm).",
                        spec.designation, spec.pilot_min_mm, spec.pilot_max_mm
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Drill the pilot bore within the thread's minor-diameter tolerance band."),
                );
            }

            if pilot_depth + 1e-6 < cut_depth {
                report.add_error(
                    "CNC-M03",
                    "mill_blind_thread_mill_depth",
                    format!(
                        "Internal thread mill '{}' depth ({cut_depth:.2}mm) exceeds pre-drilled pilot hole depth ({pilot_depth:.2}mm) at ({px}mm, {py}mm).",
                        spec.designation
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Drill the pilot hole at least as deep as the thread depth (plus 0.5–1.0mm chip clearance)."),
                );
                report.attach_last_location(DiagnosticLocation {
                    setup_index: None,
                    x: px,
                    y: py,
                    z: eff_z_top - cut_depth,
                    dia: Some(pilot_dia),
                    overlay_kind: Some("tap_cone".into()),
                    short_label: Some("CNC-M03 · Thread > pilot depth".into()),
                    wedge_rz: None,
                    profile_rz: None,
                    angle_cue: None,
                    radius_mm: Some(pilot_dia * 0.5),
                    z_span: Some([eff_z_top - cut_depth, eff_z_top - pilot_depth]),
                    ..Default::default()
                });
            }
        }
    }

    // 4. Warn if single-pass cutting in work-hardening Titanium/Stainless with deep pitch
    let passes = resolve_passes(op, &prog.material);
    let mat_env = crate::turning_geom::material_cutting_envelope(&prog.material);
    if mat_env.work_hardening && passes == 1 && op.fields.contains_key("passes") {
        report.add_warning(
            "CNC-M14",
            "thread_mill_single_pass_hard_alloy",
            format!(
                "Single-pass thread milling '{}' in work-hardening {} can cause excessive radial deflection and pitch taper.",
                spec.designation, mat_env.name
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Use `passes: 2` (or omit `passes` to auto-select 2–3 radial passes) plus `spring_pass: true`."),
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_iso_metric_and_unified_specs() {
        let m8 = parse_thread_mill_spec("M8x1.25").expect("M8x1.25");
        assert!((m8.major_dia_mm - 8.0).abs() < 1e-6);
        assert!((m8.pitch_mm - 1.25).abs() < 1e-6);
        assert!((m8.minor_dia_internal_mm - (8.0 - 1.082532 * 1.25)).abs() < 1e-3);

        let m10 = parse_thread_mill_spec("M10").expect("M10 coarse");
        assert!((m10.major_dia_mm - 10.0).abs() < 1e-6);
        assert!((m10.pitch_mm - 1.5).abs() < 1e-6);

        let unc = parse_thread_mill_spec("1/4-20 UNC").expect("1/4-20 UNC");
        assert!((unc.major_dia_mm - 6.35).abs() < 1e-3);
        assert!((unc.pitch_mm - 1.27).abs() < 1e-3);

        let unf = parse_thread_mill_spec("#10-32 UNF").expect("#10-32 UNF");
        assert!((unf.major_dia_mm - 0.190 * 25.4).abs() < 1e-3);
        assert!((unf.pitch_mm - 25.4 / 32.0).abs() < 1e-3);
    }

    #[test]
    fn kinematics_all_directions_exact() {
        let rh_int_climb = thread_kinematics(ThreadSide::Inside, ThreadHand::Right, ThreadCutDirection::Climb);
        assert!(rh_int_climb.is_ccw);
        assert!(rh_int_climb.bottom_up);
        assert_eq!(rh_int_climb.crc_code, "G41");
        assert_eq!(rh_int_climb.main_arc_kind, "arc_ccw");

        let lh_int_climb = thread_kinematics(ThreadSide::Inside, ThreadHand::Left, ThreadCutDirection::Climb);
        assert!(lh_int_climb.is_ccw);
        assert!(!lh_int_climb.bottom_up);
        assert_eq!(lh_int_climb.crc_code, "G41");

        let rh_ext_climb = thread_kinematics(ThreadSide::Outside, ThreadHand::Right, ThreadCutDirection::Climb);
        assert!(!rh_ext_climb.is_ccw);
        assert!(!rh_ext_climb.bottom_up);
        assert_eq!(rh_ext_climb.crc_code, "G41");
        assert_eq!(rh_ext_climb.main_arc_kind, "arc_cw");
        assert_eq!(rh_ext_climb.lead_arc_kind, "arc_ccw");

        let lh_ext_climb = thread_kinematics(ThreadSide::Outside, ThreadHand::Left, ThreadCutDirection::Climb);
        assert!(!lh_ext_climb.is_ccw);
        assert!(lh_ext_climb.bottom_up);
        assert_eq!(lh_ext_climb.crc_code, "G41");
    }

    #[test]
    fn inverse_radius_feed_scaling_exact() {
        // M8x1.25 (R_cut = 4.0mm) with dia 6.0mm (R_tool = 3.0mm) -> R_orbit = 1.0mm -> scale = 0.25
        let scale = centerline_feed_scale(ThreadSide::Inside, 4.0, 3.0, MillCompMode::Wear);
        assert!((scale - 0.25).abs() < 1e-6);
        assert!((240.0 * scale - 60.0).abs() < 1e-6);

        // Controller mode does not pre-scale contour feed
        let ctrl_scale = centerline_feed_scale(ThreadSide::Inside, 4.0, 3.0, MillCompMode::Controller);
        assert!((ctrl_scale - 1.0).abs() < 1e-6);
    }

    #[test]
    fn helical_turn_counts_single_vs_multiform() {
        // 14mm depth, 1.25mm pitch -> ceil(14/1.25) = 12 pitches
        assert_eq!(effective_helical_turns(14.0, 1.25, 1), 12);
        assert_eq!(effective_helical_turns(14.0, 1.25, 12), 1);
        assert_eq!(effective_helical_turns(14.0, 1.25, 16), 1);
        assert_eq!(effective_helical_turns(14.0, 1.25, 6), 7);
    }
}
