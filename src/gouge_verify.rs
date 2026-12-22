//! Finished-Part Gouge Verifier (`CNC-GC06`).
//!
//! Independently verifies that every feed-rate cutting move (`G01`/`G02`/`G03`) in the
//! compiled & replayed NC program stays mathematically clear of the program's declared
//! finished part geometry:
//! - 3-Axis & 5-Axis `pocket` / `rest_pocket`: outer wall clearance (`tool_r + leave_wall`),
//!   island boss clearance (`tool_r + leave_wall`), and floor depth (`z_bottom + leave_floor`).
//! - 3-Axis & 5-Axis `profile_inside` / `profile_outside`: exact wall clearance.
//! - Lathe & Mill-Turn `bore_rough` / `bore_finish`: internal bore radius envelope (catches
//!   stepped-bore over-boring).
//! - Lathe & Mill-Turn `turn_rough` / `turn_finish`: external OD profile envelope (accounting
//!   for Tip-3 insert nose radius on right-hand finishing tools).
//!
//! Reports exact 1-based G-code line numbers, worst gouge depth (mm), and 3D `(x, y, z)`
//! marker coordinates for Studio highlighting.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::f64::consts::{PI, TAU};

use crate::compiler_mill5::{basis_from_euler_zxz, work_plane_basis};
use crate::diagnostics::Severity;
use crate::expander::{
    EvalVal, EvaluatedContour, ExpandedOp, ExpandedProgram, ExpandedSetup, Transform2D,
    WorkPlaneSpec,
};
use crate::gcode_verify::lexer::{parse_cycle800_args, parse_okuma_oo88_args};
use crate::gcode_verify::{GcodeVerifyIssue, PartGougeFinding};
use crate::lathe_path;
use crate::motion::{MotionPlan, Move, SetupMotion};
use crate::turning_geom::{
    check_insert_wedge_gouge_at_pose, HeadstockSide, IsoInsertSpec, TurningHand,
    TurningToolEnvelope,
};
use crate::units::Dimension;
use crate::CompiledGcode;

/// Tolerance absorbing 3-decimal G-code coordinate rounding (`0.001 mm`) and small arc chords,
/// while deterministically catching every real geometric gouge (`>= 0.03 mm`).
pub const GOUGE_TOL_MM: f64 = 0.025;

#[derive(Debug, Clone)]
struct WorstGouge {
    depth_mm: f64,
    rule: &'static str,
    message: String,
    hint: String,
    setup_index: usize,
    source_line: usize,
    gcode_line: usize,
    program_key: String,
    position_xyz: [f64; 3],
}

/// Verify all finished-part gouge invariants across milling, 5-axis, lathe, and mill-turn.
pub fn verify_finished_part_gouges(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    tooling_map: Option<&HashMap<String, usize>>,
) -> (Vec<GcodeVerifyIssue>, Vec<PartGougeFinding>) {
    verify_finished_part_gouges_for_controller(prog, plan, gcode, tooling_map, None)
}

/// Controller-aware entry point for finished-part gouge verification (resolves `trunnion_ab` A/B rotary roles).
pub fn verify_finished_part_gouges_for_controller(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    tooling_map: Option<&HashMap<String, usize>>,
    controller: Option<&str>,
) -> (Vec<GcodeVerifyIssue>, Vec<PartGougeFinding>) {
    let is_trunnion_ab = controller
        .and_then(crate::machines::resolve_machine_with_custom)
        .is_some_and(|m| m.kinematics.archetype == "trunnion_ab")
        || prog
            .machine
            .get("kinematics")
            .and_then(EvalVal::as_str)
            .is_some_and(|k| k == "trunnion_ab");
    let mut issues = Vec::new();
    let mut findings = Vec::new();
    match prog.flavor.as_str() {
        "mill_3axis" | "mill_5axis" => {
            verify_milling_gouges(
                prog,
                plan,
                gcode,
                tooling_map,
                is_trunnion_ab,
                &mut issues,
                &mut findings,
            );
        }
        "lathe" => {
            verify_lathe_gouges(prog, plan, gcode, tooling_map, &mut issues, &mut findings);
        }
        "mill_turn" => {
            verify_milling_gouges(
                prog,
                plan,
                gcode,
                tooling_map,
                is_trunnion_ab,
                &mut issues,
                &mut findings,
            );
            verify_lathe_gouges(prog, plan, gcode, tooling_map, &mut issues, &mut findings);
        }
        _ => {}
    }
    (issues, findings)
}

fn build_tool_number_lookup(
    plan: &MotionPlan,
    tooling_map: Option<&HashMap<String, usize>>,
) -> HashMap<usize, String> {
    plan.resolve_pocket_map(tooling_map)
        .into_iter()
        .map(|(tname, num)| (num, tname))
        .collect()
}

fn parse_setup_comment_line(line: &str) -> Option<usize> {
    let trimmed = line.trim_start();
    let comment_body = if let Some(rest) = trimmed.strip_prefix('(') {
        rest.trim_start()
    } else if let Some(rest) = trimmed.strip_prefix(';') {
        rest.trim_start()
    } else {
        let upper = trimmed.to_ascii_uppercase();
        if let Some(pos) = upper.find("(SETUP ") {
            &trimmed[pos + 1..]
        } else if let Some(pos) = upper.find("; SETUP ") {
            &trimmed[pos + 2..]
        } else if let Some(pos) = upper.find(";SETUP ") {
            &trimmed[pos + 1..]
        } else {
            return None;
        }
    };
    let upper = comment_body.to_ascii_uppercase();
    let rest = upper.strip_prefix("SETUP ")?;
    let digits: String = rest.chars().take_while(|c| c.is_ascii_digit()).collect();
    if digits.is_empty() {
        return None;
    }
    digits.parse::<usize>().ok()
}

fn parse_step_comment(line: &str) -> Option<usize> {
    let trimmed = line.trim_start();
    let comment_body = if let Some(rest) = trimmed.strip_prefix('(') {
        rest.trim_start()
    } else if let Some(rest) = trimmed.strip_prefix(';') {
        rest.trim_start()
    } else {
        let upper = trimmed.to_ascii_uppercase();
        if let Some(pos) = upper.find("(STEP ") {
            &trimmed[pos + 1..]
        } else if let Some(pos) = upper.find("; STEP ") {
            &trimmed[pos + 2..]
        } else if let Some(pos) = upper.find(";STEP ") {
            &trimmed[pos + 1..]
        } else {
            return None;
        }
    };
    let upper = comment_body.to_ascii_uppercase();
    let rest = upper.strip_prefix("STEP ")?;
    let digits: String = rest.chars().take_while(|c| c.is_ascii_digit()).collect();
    if digits.is_empty() {
        return None;
    }
    digits.parse::<usize>().ok()
}

#[derive(Debug, Default)]
struct ParsedGougeLine {
    words: Vec<(char, f64)>,
    /// Fractional G-codes such as `(5, 1)` for `G05.1`, `(43, 4)` for `G43.4`, `(68, 2)` for `G68.2`.
    g_sub_codes: Vec<(i32, i32)>,
    /// Multi-letter Siemens keywords (`SUPA`, `DIAMON`, `DIAMOF`, `MCALL`, `TRAFOOF`).
    siemens_keywords: Vec<String>,
    /// Siemens cycle/transform calls (`CYCLE81`..`CYCLE84`, `CYCLE832`, `CYCLE800`, `CYCLE99`, `CYCLE951`, `CYCLE952`, `TRAORI`).
    cycle_calls: Vec<String>,
    /// Siemens `CR=<radius>` arc radius word.
    cr: Option<f64>,
    /// Siemens `LIMS=<rpm>` CSS clamp word.
    lims: Option<f64>,
    /// Siemens quoted named tool word (`T="ENDMILL_10"`).
    named_tool: Option<String>,
    /// Okuma OSP macro/subprogram call (e.g. `CALL OO88 PX=.. PY=.. PZ=..`).
    has_okuma_call: bool,
}

impl ParsedGougeLine {
    fn is_empty(&self) -> bool {
        self.words.is_empty()
            && self.g_sub_codes.is_empty()
            && self.siemens_keywords.is_empty()
            && self.cycle_calls.is_empty()
            && self.cr.is_none()
            && self.lims.is_none()
            && self.named_tool.is_none()
            && !self.has_okuma_call
    }

    fn has_siemens_keyword(&self, kw: &str) -> bool {
        self.siemens_keywords
            .iter()
            .any(|k| k.eq_ignore_ascii_case(kw))
    }
}

fn pop_trailing_siemens_call(code: &mut String) -> Option<String> {
    let trimmed_end = code.trim_end();
    if trimmed_end.is_empty() {
        return None;
    }
    let bytes = trimmed_end.as_bytes();
    let mut start = bytes.len();
    while start > 0 && (bytes[start - 1].is_ascii_alphanumeric() || bytes[start - 1] == b'_') {
        start -= 1;
    }
    if start == bytes.len() {
        return None;
    }
    let ident = &trimmed_end[start..];
    let upper = ident.to_ascii_uppercase();
    let is_cycle = upper.starts_with("CYCLE")
        && upper.len() > 5
        && upper[5..].bytes().all(|b| b.is_ascii_digit());
    if is_cycle || upper == "TRAORI" {
        code.truncate(start);
        Some(upper)
    } else {
        None
    }
}

fn is_siemens_drilling_cycle(name: &str) -> bool {
    if let Some(rest) = name.strip_prefix("CYCLE") {
        if let Ok(num) = rest.parse::<u32>() {
            return (81..=89).contains(&num);
        }
    }
    false
}

fn resolve_named_tool(
    prog: &ExpandedProgram,
    tool_lookup: &HashMap<usize, String>,
    name: &str,
) -> Option<String> {
    if prog.tools.contains_key(name) {
        return Some(name.to_string());
    }
    if let Some(k) = prog.tools.keys().find(|k| k.eq_ignore_ascii_case(name)) {
        return Some(k.clone());
    }
    let numeric = name.trim_start_matches(['T', 't']);
    if let Ok(num) = numeric.parse::<usize>() {
        if let Some(t) = tool_lookup.get(&num) {
            return Some(t.clone());
        }
    }
    None
}

fn decode_lathe_tool_station(raw_t: usize) -> usize {
    if raw_t >= 10_000 {
        (raw_t / 100) % 100
    } else if raw_t >= 100 {
        raw_t / 100
    } else {
        raw_t
    }
}

fn arc_ij_from_radius(
    from: (f64, f64),
    to: (f64, f64),
    ccw: bool,
    r_val: f64,
) -> Option<(f64, f64)> {
    let dx = to.0 - from.0;
    let dy = to.1 - from.1;
    let chord = dx.hypot(dy);
    if chord < 1e-6 {
        return None;
    }
    let rad = r_val.abs().max(chord * 0.5);
    let h = (rad * rad - 0.25 * chord * chord).max(0.0).sqrt();
    let nx = -dy / chord;
    let ny = dx / chord;
    let mx = 0.5 * (from.0 + to.0);
    let my = 0.5 * (from.1 + to.1);
    // CCW short arc (r > 0) has center to the left (+n); CW short arc to the right (-n).
    // Negative R selects the complementary (> 180°) arc.
    let sign = match (ccw, r_val >= 0.0) {
        (true, true) | (false, false) => 1.0,
        (true, false) | (false, true) => -1.0,
    };
    let cx = mx + sign * nx * h;
    let cy = my + sign * ny * h;
    Some((cx - from.0, cy - from.1))
}

fn parse_gouge_line(line: &str) -> ParsedGougeLine {
    let mut out = ParsedGougeLine::default();
    let trimmed = line.trim();
    if trimmed.is_empty()
        || trimmed.starts_with('%')
        || trimmed.starts_with('$')
        || trimmed.starts_with('#')
    {
        return out;
    }
    let upper_prefix = trimmed.to_ascii_uppercase();
    if upper_prefix.starts_with("IF ") || upper_prefix.starts_with("IF[") {
        return out;
    }

    // Strip (...) comments and ;... comments while preserving Siemens CYCLExxx(...) / TRAORI(...)
    // calls and quoted tool names like T="ENDMILL_10".
    let mut code = String::with_capacity(trimmed.len());
    let mut chars = trimmed.chars().peekable();
    let mut in_quote = false;
    while let Some(ch) = chars.next() {
        if in_quote {
            code.push(ch);
            if ch == '"' {
                in_quote = false;
            }
            continue;
        }
        if ch == '"' {
            in_quote = true;
            code.push(ch);
            continue;
        }
        if ch == ';' {
            break;
        }
        if ch == '(' {
            if let Some(call_name) = pop_trailing_siemens_call(&mut code) {
                let mut depth = 1i32;
                let mut inner_quote = false;
                for c2 in chars.by_ref() {
                    if inner_quote {
                        if c2 == '"' {
                            inner_quote = false;
                        }
                        continue;
                    }
                    if c2 == '"' {
                        inner_quote = true;
                    } else if c2 == '(' {
                        depth += 1;
                    } else if c2 == ')' {
                        depth -= 1;
                        if depth == 0 {
                            break;
                        }
                    }
                }
                out.cycle_calls.push(call_name);
                code.push(' ');
            } else {
                for c2 in chars.by_ref() {
                    if c2 == ')' {
                        break;
                    }
                }
                code.push(' ');
            }
        } else {
            code.push(ch);
        }
    }

    let code_trim = code.trim();
    if code_trim.is_empty() {
        return out;
    }
    let code_upper = code_trim.to_ascii_uppercase();
    // Okuma OSP subprogram/macro call (`CALL OO88 PX=.. PY=.. PZ=.. PH=1 PA=.. PB=.. PC=..`)
    if code_upper == "CALL" || code_upper.starts_with("CALL ") {
        out.has_okuma_call = true;
        return out;
    }
    // Standalone Okuma/ISO program label (`O0001`, `OMAIN`, `OPART1`) — never parse trailing digits as T/X/Z words.
    if code_upper.starts_with('O')
        && !code_upper.contains(char::is_whitespace)
        && code_upper[1..]
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'_')
    {
        return out;
    }

    let bytes = code.as_bytes();
    let mut i = 0usize;
    while i < bytes.len() {
        if bytes[i].is_ascii_whitespace() {
            i += 1;
            continue;
        }
        // Skip comma-prefixed words (e.g., Mitsubishi M80 `,R1`, `,S800`) so they never
        // overwrite primary `R` or `S` words.
        if bytes[i] == b',' {
            i += 1;
            if i < bytes.len() && bytes[i].is_ascii_alphabetic() {
                i += 1;
                if i < bytes.len() && (bytes[i] == b'+' || bytes[i] == b'-') {
                    i += 1;
                }
                while i < bytes.len() && (bytes[i].is_ascii_digit() || bytes[i] == b'.') {
                    i += 1;
                }
            }
            continue;
        }
        if !bytes[i].is_ascii_alphabetic() {
            i += 1;
            continue;
        }

        // Check multi-letter Siemens keywords (`SUPA`, `DIAMON`, `DIAMOF`, `MCALL`, `TRAFOOF`)
        // and key=value words (`CR=<rad>`, `LIMS=<rpm>`).
        let mut alpha_end = i;
        while alpha_end < bytes.len() && bytes[alpha_end].is_ascii_alphabetic() {
            alpha_end += 1;
        }
        let alpha_len = alpha_end - i;
        if alpha_len >= 2 {
            let ident = code[i..alpha_end].to_ascii_uppercase();
            if alpha_end < bytes.len() && bytes[alpha_end] == b'=' && (ident == "CR" || ident == "LIMS") {
                let mut j = alpha_end + 1;
                let num_start = j;
                if j < bytes.len() && (bytes[j] == b'+' || bytes[j] == b'-') {
                    j += 1;
                }
                let mut has_digit = false;
                while j < bytes.len() && (bytes[j].is_ascii_digit() || bytes[j] == b'.') {
                    if bytes[j].is_ascii_digit() {
                        has_digit = true;
                    }
                    j += 1;
                }
                if has_digit {
                    if let Ok(v) = code[num_start..j].parse::<f64>() {
                        if ident == "CR" {
                            out.cr = Some(v);
                        } else {
                            out.lims = Some(v);
                        }
                    }
                }
                i = j;
                continue;
            }
            if (alpha_end == bytes.len() || bytes[alpha_end].is_ascii_whitespace())
                && matches!(
                    ident.as_str(),
                    "SUPA" | "DIAMON" | "DIAMOF" | "MCALL" | "TRAFOOF"
                )
            {
                out.siemens_keywords.push(ident);
                i = alpha_end;
                continue;
            }
        }

        let letter = (bytes[i] as char).to_ascii_uppercase();
        i += 1;

        // Siemens quoted named tool word: `T="ENDMILL_10"`
        if letter == 'T' && i < bytes.len() && bytes[i] == b'=' {
            i += 1;
            if i < bytes.len() && bytes[i] == b'"' {
                i += 1;
                let name_start = i;
                while i < bytes.len() && bytes[i] != b'"' {
                    i += 1;
                }
                let name = code[name_start..i].trim();
                if !name.is_empty() {
                    out.named_tool = Some(name.to_string());
                }
                if i < bytes.len() && bytes[i] == b'"' {
                    i += 1;
                }
                continue;
            }
        }

        // Skip Macro B variable reference (e.g. `X#101`) without misreading `#101`.
        if i < bytes.len() && bytes[i] == b'#' {
            i += 1;
            while i < bytes.len() && bytes[i].is_ascii_digit() {
                i += 1;
            }
            continue;
        }

        let start = i;
        if i < bytes.len() && (bytes[i] == b'+' || bytes[i] == b'-') {
            i += 1;
        }
        let mut has_digit = false;
        while i < bytes.len() && (bytes[i].is_ascii_digit() || bytes[i] == b'.') {
            if bytes[i].is_ascii_digit() {
                has_digit = true;
            }
            i += 1;
        }
        if has_digit {
            if let Ok(v) = code[start..i].parse::<f64>() {
                if letter == 'G' && (v - v.round()).abs() >= 1e-4 {
                    let scaled = (v * 10.0).round() as i32;
                    out.g_sub_codes.push((scaled / 10, scaled % 10));
                } else {
                    out.words.push((letter, v));
                }
            }
        }
    }
    out
}

// ============================================================================
// 2D EXACT ANALYTICAL SIGNED DISTANCE TO DECLARED CONTOURS
// ============================================================================

fn inv_transform_xy(tf: &Transform2D, wx: f64, wy: f64) -> (f64, f64) {
    let rx = wx - tf.tx;
    let ry = wy - tf.ty;
    let det = tf.a * tf.d - tf.b * tf.c;
    if det.abs() < 1e-12 {
        return (rx, ry);
    }
    ((tf.d * rx - tf.b * ry) / det, (-tf.c * rx + tf.a * ry) / det)
}

fn q_val(v: Option<&EvalVal>, dims: &[Dimension]) -> Option<f64> {
    let q = v?.as_qty()?;
    if dims.is_empty() || dims.contains(&q.dimension) {
        Some(q.value)
    } else {
        None
    }
}

fn xy_tuple(v: Option<&EvalVal>) -> Option<(f64, f64)> {
    let EvalVal::Tuple(t) = v? else { return None };
    if t.len() != 2 {
        return None;
    }
    Some((t[0].as_qty()?.value, t[1].as_qty()?.value))
}

/// Signed distance to a declared contour in world coordinates:
/// - Positive (`> 0`): strictly INSIDE the contour
/// - Negative (`< 0`): strictly OUTSIDE the contour
/// - `0`: on the contour boundary
/// Signed distance to an inside-milled contour (`pocket`, `rest_pocket`, or `profile_inside`),
/// accounting for open stock edges on pocket boundaries so open-air entry/sweep moves do not
/// falsely lose to a closed `profile_inside` op sharing the same boundary in a step.
fn inside_contour_wall_signed_dist(
    prog: &ExpandedProgram,
    setup_idx: usize,
    op: &ExpandedOp,
    pt: (f64, f64),
    cont: &EvaluatedContour,
    tool_r: f64,
) -> Option<f64> {
    if matches!(op.kind.as_str(), "pocket" | "rest_pocket") {
        if let Some(st) = prog.setups.iter().find(|s| s.index == setup_idx) {
            return crate::adaptive_mill::pocket_wall_signed_dist(
                prog,
                st,
                op,
                pt,
                cont,
                tool_r * 2.0,
            );
        }
    }
    signed_dist_contour(pt, cont, &op.transform)
}

pub fn signed_dist_contour(
    world_pt: (f64, f64),
    cont: &EvaluatedContour,
    tf: &Transform2D,
) -> Option<f64> {
    let (lx, ly) = inv_transform_xy(tf, world_pt.0, world_pt.1);
    let mut best: Option<f64> = None;
    for item in &cont.items {
        let sd = match item.kind.as_str() {
            "circle" => {
                let (cx, cy) = xy_tuple(item.fields.get("center")).unwrap_or((0.0, 0.0));
                let r = q_val(item.fields.get("dia"), &[Dimension::Length, Dimension::Diameter])
                    .map(|d| d * 0.5)
                    .or_else(|| q_val(item.fields.get("rad"), &[Dimension::Length]))
                    .unwrap_or(0.0);
                if r <= 1e-6 {
                    continue;
                }
                r - (lx - cx).hypot(ly - cy)
            }
            "rect" => {
                let (cx, cy) = xy_tuple(item.fields.get("center")).unwrap_or((0.0, 0.0));
                let (w, h) = xy_tuple(item.fields.get("size")).unwrap_or((0.0, 0.0));
                if w <= 1e-6 || h <= 1e-6 {
                    continue;
                }
                let cr = q_val(item.fields.get("corner_rad"), &[Dimension::Length])
                    .unwrap_or(0.0)
                    .clamp(0.0, (w.min(h) * 0.5) - 1e-6);
                let ang_rad = q_val(item.fields.get("angle"), &[Dimension::Angle])
                    .unwrap_or(0.0)
                    .to_radians();
                let dx = lx - cx;
                let dy = ly - cy;
                let (rx, ry) = if ang_rad.abs() > 1e-9 {
                    let ca = ang_rad.cos();
                    let sa = ang_rad.sin();
                    (dx * ca + dy * sa, -dx * sa + dy * ca)
                } else {
                    (dx, dy)
                };
                // Exact rounded-box SDF (positive inside, negative outside)
                let qx = rx.abs() - (w * 0.5 - cr);
                let qy = ry.abs() - (h * 0.5 - cr);
                let out_d = qx.max(0.0).hypot(qy.max(0.0));
                let in_d = qx.max(qy).min(0.0);
                cr - (out_d + in_d)
            }
            "slot" => {
                let (x1, y1) = xy_tuple(item.fields.get("from")).unwrap_or((0.0, 0.0));
                let (x2, y2) = xy_tuple(item.fields.get("to")).unwrap_or((0.0, 0.0));
                let w = q_val(item.fields.get("width"), &[Dimension::Length]).unwrap_or(0.0);
                if w <= 1e-6 {
                    continue;
                }
                let d = dist_point_to_segment((lx, ly), (x1, y1), (x2, y2));
                w * 0.5 - d
            }
            "polygon" => {
                // Obround slots are normalized by expander to `polygon` with `from`, `to`, `width` preserved.
                if let (Some(p1), Some(p2), Some(w)) = (
                    xy_tuple(item.fields.get("from")),
                    xy_tuple(item.fields.get("to")),
                    q_val(item.fields.get("width"), &[Dimension::Length]),
                ) {
                    if w <= 1e-6 {
                        continue;
                    }
                    w * 0.5 - dist_point_to_segment((lx, ly), p1, p2)
                } else {
                    let poly = extract_polygon_bulged_polyline(item.fields.get("points"));
                    if poly.len() < 3 {
                        continue;
                    }
                    signed_dist_polygon((lx, ly), &poly)
                }
            }
            _ => continue,
        };
        best = Some(best.map_or(sd, |b| b.max(sd)));
    }
    if best.is_none() {
        if let Some(poly) = crate::geom2d::contour_to_polygon(cont) {
            if poly.len() >= 3 {
                return Some(signed_dist_polygon((lx, ly), &poly));
            }
        }
    }
    best
}

fn dist_point_to_segment(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let len2 = dx * dx + dy * dy;
    if len2 < 1e-18 {
        return (p.0 - a.0).hypot(p.1 - a.1);
    }
    let s = (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2).clamp(0.0, 1.0);
    (a.0 + s * dx - p.0).hypot(a.1 + s * dy - p.1)
}

fn extract_polygon_bulged_polyline(v: Option<&EvalVal>) -> Vec<(f64, f64)> {
    let Some(EvalVal::List(items)) = v else {
        return Vec::new();
    };
    let mut raw: Vec<(f64, f64, f64)> = Vec::new();
    for it in items {
        if let EvalVal::Tuple(t) = it {
            if t.len() >= 2 {
                if let (Some(x), Some(y)) = (t[0].as_qty(), t[1].as_qty()) {
                    let bulge = t.get(2).and_then(EvalVal::as_qty).map(|q| q.value).unwrap_or(0.0);
                    raw.push((x.value, y.value, bulge));
                }
            }
        }
    }
    if raw.len() < 2 {
        return Vec::new();
    }
    let has_bulge = raw.iter().any(|&(_, _, b)| b.abs() > 1e-9);
    if !has_bulge {
        return raw.into_iter().map(|(x, y, _)| (x, y)).collect();
    }
    // Tessellate bulged arcs finely (every ~3°) for exact polygon distance
    let mut pts = Vec::new();
    let n = raw.len();
    for i in 0..n {
        let (x0, y0, bulge) = raw[i];
        let (x1, y1, _) = raw[(i + 1) % n];
        pts.push((x0, y0));
        if bulge.abs() > 1e-9 {
            let chord = (x1 - x0).hypot(y1 - y0);
            if chord > 1e-6 {
                let sweep = 4.0 * bulge.atan();
                let r = chord / (2.0 * (sweep.abs() * 0.5).sin()).max(1e-9);
                let mx = 0.5 * (x0 + x1);
                let my = 0.5 * (y0 + y1);
                let nx = -(y1 - y0) / chord;
                let ny = (x1 - x0) / chord;
                let h = (r * r - 0.25 * chord * chord).max(0.0).sqrt();
                let sign = if bulge > 0.0 {
                    if sweep.abs() <= PI { 1.0 } else { -1.0 }
                } else if sweep.abs() <= PI {
                    -1.0
                } else {
                    1.0
                };
                let cx = mx + sign * nx * h;
                let cy = my + sign * ny * h;
                let a0 = (y0 - cy).atan2(x0 - cx);
                let steps = ((sweep.abs().to_degrees() / 3.0).ceil() as usize).max(4);
                for k in 1..steps {
                    let ang = a0 + sweep * (k as f64) / (steps as f64);
                    pts.push((cx + r * ang.cos(), cy + r * ang.sin()));
                }
            }
        }
    }
    pts
}

fn signed_dist_polygon(p: (f64, f64), poly: &[(f64, f64)]) -> f64 {
    let mut min_d = f64::INFINITY;
    let mut inside = false;
    let n = poly.len();
    for k in 0..n {
        let a = poly[k];
        let b = poly[(k + 1) % n];
        min_d = min_d.min(dist_point_to_segment(p, a, b));
        if (a.1 > p.1) != (b.1 > p.1) {
            let x_int = a.0 + (p.1 - a.1) * (b.0 - a.0) / (b.1 - a.1);
            if p.0 < x_int {
                inside = !inside;
            }
        }
    }
    if inside { min_d } else { -min_d }
}

// ============================================================================
// SAMPLE MOVES (LINES EVERY <=0.5mm, ARCS EVERY <=2°) & G-CODE LINE LOOKUP
// ============================================================================

fn resolve_arc_ij(
    from: (f64, f64),
    to: (f64, f64),
    kind: &str,
    i_off: Option<f64>,
    j_off: Option<f64>,
    r_opt: Option<f64>,
) -> (Option<f64>, Option<f64>) {
    if i_off.is_some() || j_off.is_some() {
        return (i_off, j_off);
    }
    if let (Some(r_val), true) = (r_opt, matches!(kind, "arc_cw" | "arc_ccw")) {
        let dx = to.0 - from.0;
        let dy = to.1 - from.1;
        let d = dx.hypot(dy);
        let r_abs = r_val.abs();
        if d > 1e-6 && r_abs >= d * 0.5 - 1e-6 {
            let h = (r_abs * r_abs - 0.25 * d * d).max(0.0).sqrt();
            let mx = (from.0 + to.0) * 0.5;
            let my = (from.1 + to.1) * 0.5;
            let nx = -dy / d;
            let ny = dx / d;
            let ccw = kind == "arc_ccw";
            let sign = if ccw ^ (r_val < 0.0) { 1.0 } else { -1.0 };
            let cx = mx + sign * h * nx;
            let cy = my + sign * h * ny;
            return (Some(cx - from.0), Some(cy - from.1));
        }
    }
    (i_off, j_off)
}

fn sample_mill_move_2d(
    from: (f64, f64, f64),
    to: (f64, f64, f64),
    kind: &str,
    i_off: Option<f64>,
    j_off: Option<f64>,
) -> Vec<(f64, f64, f64)> {
    if kind == "arc_cw" || kind == "arc_ccw" {
        let cx = from.0 + i_off.unwrap_or(0.0);
        let cy = from.1 + j_off.unwrap_or(0.0);
        let r = (from.0 - cx).hypot(from.1 - cy);
        if r < 1e-6 {
            return vec![from, to];
        }
        let a0 = (from.1 - cy).atan2(from.0 - cx);
        let a1 = (to.1 - cy).atan2(to.0 - cx);
        let ccw = kind == "arc_ccw";
        let mut sweep = if ccw { a1 - a0 } else { a0 - a1 }.rem_euclid(TAU);
        if sweep < 1e-6 {
            sweep = TAU;
        }
        let dir = if ccw { 1.0 } else { -1.0 };
        let steps = ((sweep.to_degrees() / 2.0).ceil() as usize).max(2);
        return (0..=steps)
            .map(|k| {
                let frac = (k as f64) / (steps as f64);
                let ang = a0 + dir * sweep * frac;
                (
                    cx + r * ang.cos(),
                    cy + r * ang.sin(),
                    from.2 + (to.2 - from.2) * frac,
                )
            })
            .collect();
    }
    let dist = (to.0 - from.0).hypot(to.1 - from.1);
    let steps = ((dist / 0.5).ceil() as usize).max(1).min(2000);
    (0..=steps)
        .map(|k| {
            let frac = (k as f64) / (steps as f64);
            (
                from.0 + (to.0 - from.0) * frac,
                from.1 + (to.1 - from.1) * frac,
                from.2 + (to.2 - from.2) * frac,
            )
        })
        .collect()
}

/// Find the 1-based G-code line number in `nc_text` matching `(step_index, x, y)` (or `(dia, z)`).
fn find_gcode_line_in_step(
    nc_text: &str,
    step_index: usize,
    coord_a: (&str, f64),
    coord_b: (&str, f64),
) -> usize {
    let mut in_step = false;
    let mut step_first_line = 1usize;
    let mut best_line = 1usize;
    let mut best_err = f64::INFINITY;

    let mut cur_a = f64::NAN;
    let mut cur_b = f64::NAN;

    for (idx, raw) in nc_text.lines().enumerate() {
        let ln = idx + 1;
        let t = raw.trim();
        if let Some(st) = parse_step_comment(t) {
            in_step = st == step_index;
            if in_step && step_first_line == 1 {
                step_first_line = ln;
            }
            continue;
        }
        if !in_step {
            continue;
        }
        let parsed = parse_gouge_line(t);
        if parsed.is_empty()
            || parsed.has_siemens_keyword("SUPA")
            || parsed.has_siemens_keyword("MCALL")
            || !parsed.cycle_calls.is_empty()
            || parsed.has_okuma_call
        {
            continue;
        }
        let mut saw_motion = false;
        let mut skip = false;
        let a_char = coord_a.0.chars().next().unwrap_or('X');
        let b_char = coord_b.0.chars().next().unwrap_or('Y');
        for &(letter, v) in &parsed.words {
            match letter {
                'G' => {
                    let g = v.round() as i32;
                    if matches!(g, 1 | 2 | 3) {
                        saw_motion = true;
                    } else if matches!(
                        g,
                        5 | 28 | 30 | 53 | 71 | 77 | 78 | 130 | 131 | 140 | 141 | 169 | 170
                            | 187 | 234 | 254 | 255 | 274 | 284
                    ) {
                        skip = true;
                    }
                }
                c if c == a_char => {
                    cur_a = v;
                    saw_motion = true;
                }
                c if c == b_char => {
                    cur_b = v;
                    saw_motion = true;
                }
                _ => {}
            }
        }
        if !skip && saw_motion && cur_a.is_finite() && cur_b.is_finite() {
            let err = (cur_a - coord_a.1).hypot(cur_b - coord_b.1);
            if err < best_err {
                best_err = err;
                best_line = ln;
                if err < 0.005 {
                    return ln;
                }
            }
        }
    }
    if best_err.is_finite() { best_line } else { step_first_line }
}

fn nc_for_setup<'a>(gcode: &'a CompiledGcode, setup_idx: usize) -> (String, &'a str) {
    match gcode {
        CompiledGcode::Single(s) => ("program".into(), s.as_str()),
        CompiledGcode::Setups(map) => {
            let key = format!("setup_{setup_idx}");
            if let Some(s) = map.get(&key) {
                (key, s.as_str())
            } else if let Some((k, v)) = map.iter().next() {
                (k.clone(), v.as_str())
            } else {
                (key, "")
            }
        }
    }
}

// ============================================================================
// 3-AXIS / 5-AXIS / MILL-TURN MILLING GOUGE VERIFICATION
// ============================================================================

fn verify_milling_gouges(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    tooling_map: Option<&HashMap<String, usize>>,
    is_trunnion_ab: bool,
    issues: &mut Vec<GcodeVerifyIssue>,
    findings: &mut Vec<PartGougeFinding>,
) {
    let tool_lookup = build_tool_number_lookup(plan, tooling_map);
    for sm in &plan.setups {
        let Some(exp_setup) = prog.setups.get(sm.index.saturating_sub(1)) else {
            continue;
        };
        let (prog_key, nc_text) = nc_for_setup(gcode, sm.index);
        verify_milling_setup_gouges(
            prog,
            exp_setup,
            sm,
            &tool_lookup,
            &prog_key,
            nc_text,
            is_trunnion_ab,
            issues,
            findings,
        );
    }
}

#[allow(clippy::too_many_arguments)]
fn verify_milling_setup_gouges(
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
    sm: &SetupMotion,
    tool_lookup: &HashMap<usize, String>,
    program_key: &str,
    nc_text: &str,
    is_trunnion_ab: bool,
    issues: &mut Vec<GcodeVerifyIssue>,
    findings: &mut Vec<PartGougeFinding>,
) {
    // Index all ExpandedOps by (step_index, op.kind, op.span.line)
    let mut op_lookup: HashMap<(usize, String, usize), Vec<&ExpandedOp>> = HashMap::new();
    for st in &exp_setup.steps {
        for op in &st.ops {
            op_lookup
                .entry((st.index, op.kind.clone(), op.span.line))
                .or_default()
                .push(op);
        }
    }

    // Track worst gouge per (step_index, op_kind, rule) so diagnostics are crisp & deduplicated
    let mut worst_map: BTreeMap<(usize, String, &'static str), WorstGouge> = BTreeMap::new();
    // Track explicit-move cutting steps (`sampled_surface` / `raw_toolpath`) that bypass
    // contour-based CNC-GC06 gouge checks so we never silently claim full gouge coverage (Issue #70).
    let mut unchecked_explicit_ops: BTreeMap<(usize, String, usize), usize> = BTreeMap::new();

    let is_local_plane_flavor = matches!(prog.flavor.as_str(), "mill_5axis" | "mill_turn");
    let (datum_shift_x, datum_shift_y) = if !is_local_plane_flavor {
        let f = crate::datum_frame::resolve_mill3_xy_datum(prog, exp_setup);
        (f.shift_x, f.shift_y)
    } else {
        (0.0, 0.0)
    };
    let mut cur_x = 0.0f64;
    let mut cur_y = 0.0f64;
    let mut cur_z = 25.0f64;
    let mut cur_lx = 0.0f64;
    let mut cur_ly = 0.0f64;
    let mut cur_lz = 25.0f64;
    let mut cur_tool: Option<String> = None;

    for mv in &sm.moves {
        if mv.kind == "tool_change" {
            cur_tool = mv.tool_name.clone();
            continue;
        }
        if let Some(ref tn) = mv.tool_name {
            cur_tool = Some(tn.clone());
        }

        let prev_g = (cur_x, cur_y, cur_z);
        let next_x = mv.x.unwrap_or(cur_x);
        let next_y = mv.y.unwrap_or(cur_y);
        let next_z = mv.z.unwrap_or(cur_z);

        let has_local = is_local_plane_flavor
            && (mv.meta.get("local_x").and_then(|v| v.as_f64()).is_some()
                || mv.meta.get("local_y").and_then(|v| v.as_f64()).is_some()
                || mv.meta.get("local_z").and_then(|v| v.as_f64()).is_some());

        let prev_l = (cur_lx, cur_ly, cur_lz);
        let next_lx = mv.meta.get("local_x").and_then(|v| v.as_f64()).unwrap_or(if is_local_plane_flavor { cur_lx } else { next_x });
        let next_ly = mv.meta.get("local_y").and_then(|v| v.as_f64()).unwrap_or(if is_local_plane_flavor { cur_ly } else { next_y });
        let next_lz = mv.meta.get("local_z").and_then(|v| v.as_f64()).unwrap_or(if is_local_plane_flavor { cur_lz } else { next_z });

        let is_cut = matches!(mv.kind.as_str(), "linear" | "arc_cw" | "arc_ccw");
        let is_controller_crc = mv.meta.get("comp_mode").and_then(|v| v.as_str()) == Some("controller");
        let is_explicit_op = matches!(mv.op_kind.as_str(), "sampled_surface" | "raw_toolpath");
        let checkable_op = matches!(
            mv.op_kind.as_str(),
            "pocket" | "rest_pocket" | "profile_inside" | "profile_outside"
        );

        if is_cut && is_explicit_op && (!is_local_plane_flavor || has_local) {
            let key = (mv.step_index, mv.op_kind.clone(), mv.source_line);
            let ops_slice = op_lookup.get(&key).map(Vec::as_slice).unwrap_or(&[]);
            let has_target_geom = ops_slice.iter().any(|op| {
                op.fields
                    .get("contour")
                    .or_else(|| op.fields.get("boundary"))
                    .and_then(EvalVal::as_str)
                    .is_some_and(|n| prog.contours.contains_key(n))
            });
            if !has_target_geom {
                *unchecked_explicit_ops
                    .entry((mv.step_index, mv.op_kind.clone(), mv.source_line))
                    .or_insert(0) += 1;
            }
            if !ops_slice.is_empty() && !is_controller_crc {
                let tool_r = cur_tool
                    .as_deref()
                    .and_then(|n| prog.tools.get(n))
                    .and_then(|tf| q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter]))
                    .map(|d| d * 0.5)
                    .unwrap_or(0.0);
                let (from_p, to_p, i_off, j_off) = if has_local {
                    (
                        prev_l,
                        (next_lx, next_ly, next_lz),
                        mv.meta.get("local_i").and_then(|v| v.as_f64()),
                        mv.meta.get("local_j").and_then(|v| v.as_f64()),
                    )
                } else {
                    (
                        (prev_g.0 - datum_shift_x, prev_g.1 - datum_shift_y, prev_g.2),
                        (next_x - datum_shift_x, next_y - datum_shift_y, next_z),
                        mv.i,
                        mv.j,
                    )
                };
                let (eff_i, eff_j) = resolve_arc_ij(
                    (from_p.0, from_p.1),
                    (to_p.0, to_p.1),
                    &mv.kind,
                    i_off,
                    j_off,
                    mv.r,
                );
                let xy_dist = (to_p.0 - from_p.0).hypot(to_p.1 - from_p.1);
                let pure_up_retract = xy_dist < 1e-3 && to_p.2 > from_p.2 + 1e-4;
                if !pure_up_retract {
                    let samples = sample_mill_move_2d(from_p, to_p, &mv.kind, eff_i, eff_j);
                    check_explicit_toolpath_samples(
                        prog,
                        ops_slice,
                        mv,
                        sm.index,
                        tool_r,
                        &samples,
                        prev_g,
                        (next_x, next_y, next_z),
                        program_key,
                        nc_text,
                        &mut worst_map,
                    );
                }
            }
        }

        if is_cut && checkable_op && !is_controller_crc && (!is_local_plane_flavor || has_local) {
            let key = (mv.step_index, mv.op_kind.clone(), mv.source_line);
            if let Some(ops) = op_lookup.get(&key) {
                let tool_r = cur_tool
                    .as_deref()
                    .and_then(|n| prog.tools.get(n))
                    .and_then(|tf| q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter]))
                    .map(|d| d * 0.5)
                    .unwrap_or(0.0);

                if tool_r > 1e-6 {
                    let (from_p, to_p, i_off, j_off) = if has_local {
                        (
                            prev_l,
                            (next_lx, next_ly, next_lz),
                            mv.meta.get("local_i").and_then(|v| v.as_f64()),
                            mv.meta.get("local_j").and_then(|v| v.as_f64()),
                        )
                    } else {
                        (
                            (prev_g.0 - datum_shift_x, prev_g.1 - datum_shift_y, prev_g.2),
                            (next_x - datum_shift_x, next_y - datum_shift_y, next_z),
                            mv.i,
                            mv.j,
                        )
                    };

                    // Skip pure vertical plunge/retract moves above the pocket top or retracting upward
                    let xy_dist = (to_p.0 - from_p.0).hypot(to_p.1 - from_p.1);
                    let pure_up_retract = xy_dist < 1e-3 && to_p.2 > from_p.2 + 1e-4;

                    if !pure_up_retract {
                        let samples = sample_mill_move_2d(from_p, to_p, &mv.kind, i_off, j_off);
                        check_mill_op_samples(
                            prog,
                            ops,
                            mv,
                            sm.index,
                            tool_r,
                            &samples,
                            prev_g,
                            (next_x, next_y, next_z),
                            program_key,
                            nc_text,
                            &mut worst_map,
                        );
                    }
                }
            }
        }

        cur_x = next_x;
        cur_y = next_y;
        cur_z = next_z;
        cur_lx = next_lx;
        cur_ly = next_ly;
        cur_lz = next_lz;
    }

    // Direct G-code replay pass: catches post-processor bugs and hand-edited/tampered
    // G-code moves with exact 1-based NC line numbers across 3-axis, 5-axis, and mill-turn.
    if !nc_text.is_empty() {
        match prog.flavor.as_str() {
            "mill_3axis" => replay_mill3_gcode_gouges(
                prog,
                exp_setup,
                sm.index,
                tool_lookup,
                program_key,
                nc_text,
                &mut worst_map,
            ),
            "mill_5axis" | "mill_turn" => replay_tilted_milling_gcode_gouges(
                prog,
                exp_setup,
                sm.index,
                tool_lookup,
                program_key,
                nc_text,
                prog.flavor == "mill_turn",
                is_trunnion_ab,
                &mut worst_map,
            ),
            _ => {}
        }
    }

    for (_, wg) in worst_map {
        let depth_mm = (wg.depth_mm * 1000.0).round() / 1000.0;
        findings.push(PartGougeFinding {
            setup_index: wg.setup_index,
            program_key: wg.program_key.clone(),
            gcode_line: wg.gcode_line,
            source_line: wg.source_line,
            rule: wg.rule.into(),
            depth_mm,
            position_xyz: wg.position_xyz,
            message: wg.message.clone(),
        });
        issues.push(GcodeVerifyIssue {
            code: "CNC-GC06".into(),
            severity: Severity::Error,
            rule: wg.rule.into(),
            program_key: wg.program_key,
            gcode_line: wg.gcode_line,
            message: wg.message,
            hint: Some(wg.hint),
            setup_index: Some(wg.setup_index),
            source_line: Some(wg.source_line),
        });
    }

    for ((step_idx, op_kind, source_line), cut_count) in unchecked_explicit_ops {
        issues.push(GcodeVerifyIssue {
            code: "CNC-GC06".into(),
            severity: Severity::Warning,
            rule: "unchecked_explicit_toolpath".into(),
            program_key: program_key.to_string(),
            gcode_line: 0,
            message: format!(
                "Step {} contains {} cutting move(s) via '{}' that bypass contour-based CNC-GC06 finished-part gouge checking.",
                step_idx, cut_count, op_kind
            ),
            hint: Some(
                "Use native ClearNC ops (pocket, profile_outside, profile_inside, bore) for full CNC-GC06 gouge proof, or inspect in 3D STEP Compare."
                    .into(),
            ),
            setup_index: Some(sm.index),
            source_line: (source_line > 0).then_some(source_line),
        });
    }
}

#[allow(clippy::too_many_arguments)]
fn check_explicit_toolpath_samples(
    prog: &ExpandedProgram,
    ops: &[&ExpandedOp],
    mv: &Move,
    setup_idx: usize,
    tool_r: f64,
    samples: &[(f64, f64, f64)],
    from_g: (f64, f64, f64),
    to_g: (f64, f64, f64),
    program_key: &str,
    nc_text: &str,
    worst_map: &mut BTreeMap<(usize, String, &'static str), WorstGouge>,
) {
    let n_s = samples.len().max(1);
    let mut record = |rule: &'static str, depth: f64, pt_l: (f64, f64, f64), sample_idx: usize, msg: String, hint: String| {
        if depth <= GOUGE_TOL_MM {
            return;
        }
        let k = (mv.step_index, mv.op_kind.clone(), rule);
        let replace = worst_map.get(&k).is_none_or(|cur| depth > cur.depth_mm);
        if replace {
            let frac = if n_s > 1 { (sample_idx as f64) / ((n_s - 1) as f64) } else { 1.0 };
            let gx = from_g.0 + (to_g.0 - from_g.0) * frac;
            let gy = from_g.1 + (to_g.1 - from_g.1) * frac;
            let gz = from_g.2 + (to_g.2 - from_g.2) * frac;
            let gc_line = find_gcode_line_in_step(nc_text, mv.step_index, ("X", to_g.0), ("Y", to_g.1));
            worst_map.insert(
                k,
                WorstGouge {
                    depth_mm: depth,
                    rule,
                    message: msg,
                    hint,
                    setup_index: setup_idx,
                    source_line: mv.source_line,
                    gcode_line: gc_line,
                    program_key: program_key.into(),
                    position_xyz: [
                        (gx * 1000.0).round() / 1000.0,
                        (gy * 1000.0).round() / 1000.0,
                        (gz * 1000.0).round() / 1000.0,
                    ],
                },
            );
            let _ = pt_l;
        }
    };

    for (s_idx, &(sx, sy, sz)) in samples.iter().enumerate() {
        let ball_shift = mv
            .meta
            .get("ball_center_shift_mm")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let phys_sz = sz - ball_shift;

        for op in ops {
            let z_top_opt = q_val(op.fields.get("z_top"), &[Dimension::Length])
                .map(|zt| zt + op.transform.dz);
            let z_bottom_opt = q_val(op.fields.get("z_bottom"), &[Dimension::Length])
                .map(|zb| zb + op.transform.dz)
                .or_else(|| {
                    let zt = z_top_opt.unwrap_or(op.transform.dz);
                    q_val(op.fields.get("depth"), &[Dimension::Length]).map(|d| zt - d.abs())
                });
            let leave_wall = q_val(op.fields.get("leave_wall"), &[Dimension::Length]).unwrap_or(0.0);
            let leave_floor = q_val(op.fields.get("leave_floor"), &[Dimension::Length]).unwrap_or(0.0);

            // Floor overcut check (runs even when contour/boundary is omitted!)
            if let Some(z_bottom) = z_bottom_opt {
                let min_z_allowed = z_bottom + leave_floor;
                if phys_sz < min_z_allowed - GOUGE_TOL_MM {
                    let gouge = min_z_allowed - phys_sz;
                    record(
                        "part_gouge_floor",
                        gouge,
                        (sx, sy, phys_sz),
                        s_idx,
                        format!(
                            "Part gouge: {} cut {:.3}mm below declared floor (Z{:.3} < min allowed Z{:.3}) at ({:.2}, {:.2}).",
                            mv.op_kind, gouge, phys_sz, min_z_allowed, sx, sy
                        ),
                        format!(
                            "Keep {} cutting moves at or above z_bottom + leave_floor (Z{:.3}).",
                            mv.op_kind, min_z_allowed
                        ),
                    );
                }
            }

            // Determine protected target contour/boundary (if declared).
            let contour_field = op.fields.get("contour").and_then(EvalVal::as_str);
            let boundary_field = op.fields.get("boundary").and_then(EvalVal::as_str);
            let (target_name, default_side, is_boundary) = if let Some(cn) = contour_field {
                (Some(cn), "outside", false)
            } else if let Some(bn) = boundary_field {
                (Some(bn), "inside", true)
            } else {
                (None, "outside", false)
            };
            let Some(tname) = target_name else {
                continue;
            };
            let Some(tcont) = prog.contours.get(tname) else {
                continue;
            };

            // Only check wall/island encroachment when cutting below z_top (or below Z0 if z_top omitted).
            let check_z_hi = z_top_opt
                .unwrap_or_else(|| z_bottom_opt.map_or(0.0, |zb| zb.max(0.0) + 0.02));
            if phys_sz >= check_z_hi - 0.01 {
                continue;
            }
            if tool_r <= 1e-6 {
                continue;
            }

            let req_clear = tool_r + leave_wall;
            let side = op
                .fields
                .get("side")
                .and_then(EvalVal::as_str)
                .unwrap_or(default_side);

            if let Some(sd) = signed_dist_contour((sx, sy), tcont, &op.transform) {
                if side == "outside" {
                    let gouge = sd + req_clear;
                    if gouge > GOUGE_TOL_MM {
                        record(
                            "part_gouge_profile_outside",
                            gouge,
                            (sx, sy, sz),
                            s_idx,
                            format!(
                                "Part gouge: {} cut {:.3}mm into protected contour '{}' at ({:.2}, {:.2}, Z{:.2}) (required clearance {:.2}mm).",
                                mv.op_kind, gouge, tname, sx, sy, sz, req_clear
                            ),
                            format!(
                                "Cutter center must stay >= {:.2}mm outside contour '{}' (tool radius + leave_wall).",
                                req_clear, tname
                            ),
                        );
                    }
                } else {
                    let gouge = req_clear - sd;
                    if gouge > GOUGE_TOL_MM {
                        let rule = if is_boundary {
                            "part_gouge_pocket_wall"
                        } else {
                            "part_gouge_profile_inside"
                        };
                        record(
                            rule,
                            gouge,
                            (sx, sy, sz),
                            s_idx,
                            format!(
                                "Part gouge: {} encroached {:.3}mm past protected {} '{}' at ({:.2}, {:.2}, Z{:.2}) (required clearance {:.2}mm, actual {:.2}mm).",
                                mv.op_kind,
                                gouge,
                                if is_boundary { "boundary" } else { "contour" },
                                tname,
                                sx,
                                sy,
                                sz,
                                req_clear,
                                sd
                            ),
                            format!(
                                "Cutter center must stay >= {:.2}mm inside '{}' (tool radius + leave_wall).",
                                req_clear, tname
                            ),
                        );
                    }
                }
            }

            if let Some(EvalVal::List(isl_list)) = op.fields.get("islands") {
                for item in isl_list {
                    if let Some(iname) = item.as_str() {
                        if let Some(icont) = prog.contours.get(iname) {
                            if let Some(sd) = signed_dist_contour((sx, sy), icont, &op.transform) {
                                let gouge = sd + req_clear;
                                if gouge > GOUGE_TOL_MM {
                                    record(
                                        "part_gouge_island",
                                        gouge,
                                        (sx, sy, sz),
                                        s_idx,
                                        format!(
                                            "Part gouge: {} cut {:.3}mm into island '{}' at ({:.2}, {:.2}, Z{:.2}) (required clearance {:.2}mm).",
                                            mv.op_kind, gouge, iname, sx, sy, sz, req_clear
                                        ),
                                        format!(
                                            "Cutter center must stay >= {:.2}mm outside island '{}'.",
                                            req_clear, iname
                                        ),
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn check_mill_op_samples(
    prog: &ExpandedProgram,
    ops: &[&ExpandedOp],
    mv: &Move,
    setup_idx: usize,
    tool_r: f64,
    samples: &[(f64, f64, f64)],
    from_g: (f64, f64, f64),
    to_g: (f64, f64, f64),
    program_key: &str,
    nc_text: &str,
    worst_map: &mut BTreeMap<(usize, String, &'static str), WorstGouge>,
) {
    let n_s = samples.len().max(1);
    let mut record = |rule: &'static str, depth: f64, pt_l: (f64, f64, f64), sample_idx: usize, msg: String, hint: String| {
        if depth <= GOUGE_TOL_MM {
            return;
        }
        let k = (mv.step_index, mv.op_kind.clone(), rule);
        let replace = worst_map.get(&k).is_none_or(|cur| depth > cur.depth_mm);
        if replace {
            let frac = if n_s > 1 { (sample_idx as f64) / ((n_s - 1) as f64) } else { 1.0 };
            let gx = from_g.0 + (to_g.0 - from_g.0) * frac;
            let gy = from_g.1 + (to_g.1 - from_g.1) * frac;
            let gz = from_g.2 + (to_g.2 - from_g.2) * frac;
            let gc_line = find_gcode_line_in_step(nc_text, mv.step_index, ("X", to_g.0), ("Y", to_g.1));
            worst_map.insert(
                k,
                WorstGouge {
                    depth_mm: depth,
                    rule,
                    message: msg,
                    hint,
                    setup_index: setup_idx,
                    source_line: mv.source_line,
                    gcode_line: gc_line,
                    program_key: program_key.into(),
                    position_xyz: [
                        (gx * 1000.0).round() / 1000.0,
                        (gy * 1000.0).round() / 1000.0,
                        (gz * 1000.0).round() / 1000.0,
                    ],
                },
            );
            let _ = pt_l;
        }
    };

    // Match owning transformed ExpandedOp (handles apply mirror_x / mirror_y / rotate / grid)
    let pick_op_for_pt = |pt: (f64, f64)| -> Option<&ExpandedOp> {
        if ops.len() == 1 {
            return Some(ops[0]);
        }
        let field_name = if mv.op_kind == "pocket" || mv.op_kind == "rest_pocket" {
            "boundary"
        } else {
            "contour"
        };
        ops.iter()
            .copied()
            .max_by(|a, b| {
                let sa = a
                    .fields
                    .get(field_name)
                    .and_then(EvalVal::as_str)
                    .and_then(|n| prog.contours.get(n))
                    .and_then(|c| signed_dist_contour(pt, c, &a.transform))
                    .unwrap_or(f64::NEG_INFINITY);
                let sb = b
                    .fields
                    .get(field_name)
                    .and_then(EvalVal::as_str)
                    .and_then(|n| prog.contours.get(n))
                    .and_then(|c| signed_dist_contour(pt, c, &b.transform))
                    .unwrap_or(f64::NEG_INFINITY);
                sa.total_cmp(&sb)
            })
    };

    for (s_idx, &(sx, sy, sz)) in samples.iter().enumerate() {
        let Some(op) = pick_op_for_pt((sx, sy)) else {
            continue;
        };
        let z_top = q_val(op.fields.get("z_top"), &[Dimension::Length]).unwrap_or(0.0) + op.transform.dz;
        let z_bottom = q_val(op.fields.get("z_bottom"), &[Dimension::Length])
            .map(|zb| zb + op.transform.dz)
            .or_else(|| {
                q_val(op.fields.get("depth"), &[Dimension::Length]).map(|d| z_top - d.abs())
            })
            .unwrap_or(z_top - 5.0);
        let leave_wall = q_val(op.fields.get("leave_wall"), &[Dimension::Length]).unwrap_or(0.0);
        let leave_floor = q_val(op.fields.get("leave_floor"), &[Dimension::Length]).unwrap_or(0.0);

        let is_controller_crc = mv.meta.get("comp_mode").and_then(|v| v.as_str()) == Some("controller");
        let ball_shift = mv
            .meta
            .get("ball_center_shift_mm")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let phys_sz = sz - ball_shift;

        // Only check points actually cutting below z_top
        if phys_sz >= z_top - 0.01 {
            continue;
        }

        // Floor overcut check
        let min_z_allowed = z_bottom + leave_floor;
        if phys_sz < min_z_allowed - GOUGE_TOL_MM {
            let gouge = min_z_allowed - phys_sz;
            record(
                "part_gouge_floor",
                gouge,
                (sx, sy, phys_sz),
                s_idx,
                format!(
                    "Part gouge: {} cut {:.3}mm below declared floor (Z{:.3} < min allowed Z{:.3}) at ({:.2}, {:.2}).",
                    mv.op_kind, gouge, phys_sz, min_z_allowed, sx, sy
                ),
                "Verify pocket/profile z_bottom and leave_floor depth bounds.".into(),
            );
        }

        let req_clear = if is_controller_crc {
            leave_wall
        } else {
            tool_r + leave_wall
        };
        match mv.op_kind.as_str() {
            "pocket" | "rest_pocket" => {
                if let Some(bname) = op.fields.get("boundary").and_then(EvalVal::as_str) {
                    if let Some(bcont) = prog.contours.get(bname) {
                        let sd_opt = if matches!(mv.op_kind.as_str(), "pocket" | "rest_pocket") {
                            if let Some(st) = prog.setups.iter().find(|s| s.index == setup_idx) {
                                crate::adaptive_mill::pocket_wall_signed_dist(prog, st, op, (sx, sy), bcont, tool_r * 2.0)
                            } else {
                                signed_dist_contour((sx, sy), bcont, &op.transform)
                            }
                        } else {
                            signed_dist_contour((sx, sy), bcont, &op.transform)
                        };
                        if let Some(sd) = sd_opt {
                            let gouge = req_clear - sd;
                            if gouge > GOUGE_TOL_MM {
                                record(
                                    "part_gouge_pocket_wall",
                                    gouge,
                                    (sx, sy, sz),
                                    s_idx,
                                    format!(
                                        "Part gouge: {} encroached {:.3}mm past pocket '{}' wall at ({:.2}, {:.2}, Z{:.2}) (required clearance {:.2}mm, actual {:.2}mm).",
                                        mv.op_kind, gouge, bname, sx, sy, sz, req_clear, sd
                                    ),
                                    format!(
                                        "Cutter center must stay >= {:.2}mm inside pocket boundary '{}' (tool radius + leave_wall).",
                                        req_clear, bname
                                    ),
                                );
                            }
                        }
                    }
                }
                if let Some(EvalVal::List(isl_list)) = op.fields.get("islands") {
                    for item in isl_list {
                        if let Some(iname) = item.as_str() {
                            if let Some(icont) = prog.contours.get(iname) {
                                if let Some(sd) = signed_dist_contour((sx, sy), icont, &op.transform) {
                                    // Must stay OUTSIDE island by at least req_clear (so sd <= -req_clear)
                                    let gouge = sd + req_clear;
                                    if gouge > GOUGE_TOL_MM {
                                        record(
                                            "part_gouge_island",
                                            gouge,
                                            (sx, sy, sz),
                                            s_idx,
                                            format!(
                                                "Part gouge: {} cut {:.3}mm into island '{}' at ({:.2}, {:.2}, Z{:.2}) (required clearance {:.2}mm).",
                                                mv.op_kind, gouge, iname, sx, sy, sz, req_clear
                                            ),
                                            format!(
                                                "Cutter center must stay >= {:.2}mm outside island '{}'.",
                                                req_clear, iname
                                            ),
                                        );
                                    }
                                }
                            }
                        }
                    }
                }
            }
            "profile_inside" => {
                if let Some(cname) = op.fields.get("contour").and_then(EvalVal::as_str) {
                    if let Some(ccont) = prog.contours.get(cname) {
                        if let Some(sd) = signed_dist_contour((sx, sy), ccont, &op.transform) {
                            let gouge = req_clear - sd;
                            if gouge > GOUGE_TOL_MM {
                                record(
                                    "part_gouge_profile_inside",
                                    gouge,
                                    (sx, sy, sz),
                                    s_idx,
                                    format!(
                                        "Part gouge: profile_inside encroached {:.3}mm into finished wall '{}' at ({:.2}, {:.2}, Z{:.2}).",
                                        gouge, cname, sx, sy, sz
                                    ),
                                    format!(
                                        "Cutter center must stay >= {:.2}mm inside contour '{}'.",
                                        req_clear, cname
                                    ),
                                );
                            }
                        }
                    }
                }
            }
            "profile_outside" => {
                // Must stay outside ALL transformed copies of this contour
                for cand_op in ops {
                    if let Some(cname) = cand_op.fields.get("contour").and_then(EvalVal::as_str) {
                        if let Some(ccont) = prog.contours.get(cname) {
                            if let Some(sd) = signed_dist_contour((sx, sy), ccont, &cand_op.transform) {
                                let gouge = sd + req_clear;
                                if gouge > GOUGE_TOL_MM {
                                    record(
                                        "part_gouge_profile_outside",
                                        gouge,
                                        (sx, sy, sz),
                                        s_idx,
                                        format!(
                                            "Part gouge: profile_outside cut {:.3}mm into finished outer contour '{}' at ({:.2}, {:.2}, Z{:.2}).",
                                            gouge, cname, sx, sy, sz
                                        ),
                                        format!(
                                            "Cutter center must stay >= {:.2}mm outside contour '{}'.",
                                            req_clear, cname
                                        ),
                                    );
                                }
                            }
                        }
                    }
                }
            }
            _ => {}
        }
    }
}

// ============================================================================
// LATHE & MILL-TURN TURNING / BORING GOUGE VERIFICATION
// ============================================================================

fn verify_lathe_gouges(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    tooling_map: Option<&HashMap<String, usize>>,
    issues: &mut Vec<GcodeVerifyIssue>,
    findings: &mut Vec<PartGougeFinding>,
) {
    let tool_lookup = build_tool_number_lookup(plan, tooling_map);
    for sm in &plan.setups {
        let Some(exp_setup) = prog.setups.get(sm.index.saturating_sub(1)) else {
            continue;
        };
        let (prog_key, nc_text) = nc_for_setup(gcode, sm.index);
        verify_lathe_setup_gouges(
            prog,
            exp_setup,
            sm,
            &tool_lookup,
            &prog_key,
            nc_text,
            issues,
            findings,
        );
    }
}

fn sample_lathe_zr_move(
    from: (f64, f64), // (z, r)
    to: (f64, f64),
    kind: &str,
    radius_opt: Option<f64>,
) -> Vec<(f64, f64)> {
    if (kind == "arc_cw" || kind == "arc_ccw") && radius_opt.is_some() {
        let rad = radius_opt.unwrap().abs();
        let dz = to.0 - from.0;
        let dr = to.1 - from.1;
        let chord = dz.hypot(dr);
        if chord > 1e-6 && rad >= chord * 0.5 - 1e-4 {
            let r = rad.max(chord * 0.5);
            let h = (r * r - 0.25 * chord * chord).max(0.0).sqrt();
            let mz = 0.5 * (from.0 + to.0);
            let mr = 0.5 * (from.1 + to.1);
            let uz = dz / chord;
            let ur = dr / chord;
            // In lathe XZ (G18): G02 CW curves into -R/+Z side; G03 CCW opposite
            let cw = kind == "arc_cw";
            let sign = if cw { -1.0 } else { 1.0 };
            let cz = mz - sign * ur * h;
            let cr = mr + sign * uz * h;
            let a0 = (from.1 - cr).atan2(from.0 - cz);
            let a1 = (to.1 - cr).atan2(to.0 - cz);
            let mut sweep = a1 - a0;
            if cw {
                while sweep >= 0.0 { sweep -= TAU; }
                if sweep.abs() > PI { sweep += TAU; }
            } else {
                while sweep <= 0.0 { sweep += TAU; }
                if sweep.abs() > PI { sweep -= TAU; }
            }
            let steps = ((sweep.abs().to_degrees() / 2.0).ceil() as usize).max(2);
            return (0..=steps)
                .map(|k| {
                    let ang = a0 + sweep * (k as f64) / (steps as f64);
                    (cz + r * ang.cos(), (cr + r * ang.sin()).max(0.0))
                })
                .collect();
        }
    }
    let dist = (to.0 - from.0).hypot(to.1 - from.1);
    let steps = ((dist / 0.5).ceil() as usize).max(1).min(1000);
    (0..=steps)
        .map(|k| {
            let f = (k as f64) / (steps as f64);
            (from.0 + (to.0 - from.0) * f, from.1 + (to.1 - from.1) * f)
        })
        .collect()
}

/// Evaluate the profile envelope radius at axial `z` within a narrow window `z ± eps` so
/// vertical steps/shoulders never trigger false positives at exact corner Z values.
fn profile_radius_window(poly: &[lathe_path::P], z: f64, eps: f64, take_max: bool) -> Option<f64> {
    let mut best: Option<f64> = None;
    for w in poly.windows(2) {
        let (a, b) = (w[0], w[1]);
        let lo = a.z.min(b.z);
        let hi = a.z.max(b.z);
        if z + eps < lo || z - eps > hi {
            continue;
        }
        let r = if (b.z - a.z).abs() > 1e-6 {
            let z_clamped = z.clamp(lo, hi);
            let t = ((z_clamped - a.z) / (b.z - a.z)).clamp(0.0, 1.0);
            let r_mid = a.r + t * (b.r - a.r);
            // Also include endpoints inside [z - eps, z + eps]
            let mut r_best = r_mid;
            if (a.z - z).abs() <= eps {
                r_best = if take_max { r_best.max(a.r) } else { r_best.min(a.r) };
            }
            if (b.z - z).abs() <= eps {
                r_best = if take_max { r_best.max(b.r) } else { r_best.min(b.r) };
            }
            r_best
        } else if take_max {
            a.r.max(b.r)
        } else {
            a.r.min(b.r)
        };
        best = Some(match best {
            None => r,
            Some(cur) => if take_max { cur.max(r) } else { cur.min(r) },
        });
    }
    best
}

fn profile_bounds_z(poly: &[lathe_path::P]) -> Option<(f64, f64)> {
    if poly.is_empty() {
        return None;
    }
    let lo = poly.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
    let hi = poly.iter().map(|p| p.z).fold(f64::NEG_INFINITY, f64::max);
    Some((lo, hi))
}

fn build_gouge_turning_envelope(
    tool_fields: Option<&HashMap<String, EvalVal>>,
    is_id: bool,
    nose_r_for_pose: f64,
    machine_fields: &HashMap<String, EvalVal>,
) -> TurningToolEnvelope {
    let (_, turret, default_mounting) =
        crate::turning_geom::resolve_lathe_machine_layout(machine_fields, None);
    let insert_code = tool_fields.and_then(|t| t.get("insert")).and_then(EvalVal::as_str);
    let eff_hand = tool_fields
        .map(|t| crate::turning_geom::resolve_effective_tool_hand(t, turret, default_mounting))
        .unwrap_or(TurningHand::Right);
    let approach_deg = tool_fields.and_then(|t| q_val(t.get("approach"), &[Dimension::Angle]));
    if let Ok(env) = TurningToolEnvelope::from_tool_params(
        insert_code,
        Some(eff_hand.as_str()),
        approach_deg,
        nose_r_for_pose,
        is_id,
    ) {
        return env;
    }
    let insert = insert_code
        .and_then(|c| IsoInsertSpec::parse(c).ok())
        .unwrap_or_else(|| {
            if is_id {
                IsoInsertSpec::default_id_bore()
            } else {
                IsoInsertSpec::default_od_turn()
            }
        });
    let safe_approach = approach_deg.filter(|a| a.is_finite() && (15.0..=165.0).contains(a));
    TurningToolEnvelope::from_parts(insert, eff_hand, safe_approach, nose_r_for_pose).unwrap_or_else(
        |_| {
            TurningToolEnvelope::from_parts(
                if is_id {
                    IsoInsertSpec::default_id_bore()
                } else {
                    IsoInsertSpec::default_od_turn()
                },
                TurningHand::Right,
                None,
                nose_r_for_pose,
            )
            .expect("default turning tool envelope is valid")
        },
    )
}

/// Resolve programmed `(sr, sz)` into `(tip_rad, tip_z, nose_center_rad, nose_center_z)`
/// for a turning/boring tool with `env` on `side` (`"od"` / `"id"`) and `headstock`.
fn resolve_turning_tip_and_center(
    sr: f64,
    sz: f64,
    side: &str,
    env: &TurningToolEnvelope,
    is_nose_centre: bool,
    headstock: HeadstockSide,
) -> (f64, f64, f64, f64) {
    if is_nose_centre {
        let radial_out = if side.eq_ignore_ascii_case("id") { -1.0 } else { 1.0 };
        let chuck = match headstock {
            HeadstockSide::Left => -1.0,
            HeadstockSide::Right => 1.0,
        };
        let feed_z = match env.hand {
            TurningHand::Right | TurningHand::Neutral => chuck,
            TurningHand::Left => -chuck,
        };
        let r = env.nose_rad_mm;
        let tip_r = sr - radial_out * r;
        let tip_z = match env.hand {
            TurningHand::Neutral => sz,
            TurningHand::Right | TurningHand::Left => sz + feed_z * r,
        };
        (tip_r, tip_z, sr, sz)
    } else {
        let (cr, cz) = env.nose_center_at(sr, sz, side, headstock);
        (sr, sz, cr, cz)
    }
}

/// Sample a lathe profile into fine `(rad_mm, z_mm)` vertices (arcs at <= 0.5° steps) so
/// purely-radial queries near vertical arc tangents never see polygonal chord sagitta noise.
fn fine_profile_rz(prof: &crate::expander::EvaluatedProfile) -> Vec<(f64, f64)> {
    let segs = lathe_path::explicit(prof);
    if segs.is_empty() {
        return Vec::new();
    }
    let mut pts = Vec::with_capacity(segs.len() * 8);
    pts.push((segs[0].a.r, segs[0].a.z));
    for s in &segs {
        if let Some((c, rad, cw)) = s.arc {
            let a0 = (s.a.r - c.r).atan2(s.a.z - c.z);
            let a1 = (s.b.r - c.r).atan2(s.b.z - c.z);
            let sweep = if cw {
                -(a0 - a1).rem_euclid(TAU)
            } else {
                (a1 - a0).rem_euclid(TAU)
            };
            let n = (sweep.abs() / 0.5_f64.to_radians()).ceil().clamp(1.0, 360.0) as usize;
            for k in 1..n {
                let t = a0 + sweep * (k as f64) / (n as f64);
                pts.push((c.r + rad * t.sin(), c.z + rad * t.cos()));
            }
        }
        pts.push((s.b.r, s.b.z));
    }
    pts
}

#[allow(clippy::too_many_arguments)]
fn verify_lathe_setup_gouges(
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
    sm: &SetupMotion,
    tool_lookup: &HashMap<usize, String>,
    program_key: &str,
    nc_text: &str,
    issues: &mut Vec<GcodeVerifyIssue>,
    findings: &mut Vec<PartGougeFinding>,
) {
    let mut op_lookup: HashMap<(usize, String, usize), &ExpandedOp> = HashMap::new();
    for st in &exp_setup.steps {
        for op in &st.ops {
            op_lookup.insert((st.index, op.kind.clone(), op.span.line), op);
        }
    }

    // Precompute expanded polylines for every declared profile (both `(z, r)` and fine `(r, z)` for `turning_geom`)
    let mut prof_polys: HashMap<&str, Vec<lathe_path::P>> = HashMap::new();
    let mut prof_rz: HashMap<&str, Vec<(f64, f64)>> = HashMap::new();
    for (name, prof) in &prog.profiles {
        let poly = lathe_path::polyline(&lathe_path::explicit(prof));
        if poly.len() >= 2 {
            let rz = fine_profile_rz(prof);
            prof_polys.insert(name.as_str(), poly);
            prof_rz.insert(name.as_str(), rz);
        }
    }

    let mut worst_map: BTreeMap<(usize, String, &'static str), WorstGouge> = BTreeMap::new();
    let mut cur_r = 50.0f64;
    let mut cur_z = 20.0f64;
    let mut cur_tool: Option<String> = None;

    for mv in &sm.moves {
        if mv.kind == "tool_change" {
            cur_tool = mv.tool_name.clone();
            continue;
        }
        if let Some(ref tn) = mv.tool_name {
            cur_tool = Some(tn.clone());
        }
        // For mill_turn, skip milling-mode moves here (checked by verify_milling_gouges)
        if prog.flavor == "mill_turn" && mv.meta.get("mt_mode").and_then(|v| v.as_str()) == Some("mill") {
            continue;
        }

        let prev_r = cur_r;
        let prev_z = cur_z;
        let next_r = mv.dia.map(|d| d * 0.5).unwrap_or(cur_r);
        let next_z = mv.z.unwrap_or(cur_z);

        let is_cut = matches!(mv.kind.as_str(), "linear" | "arc_cw" | "arc_ccw");
        let is_checkable = matches!(
            mv.op_kind.as_str(),
            "bore_rough" | "bore_finish" | "turn_rough" | "turn_finish"
        );

        if is_cut && is_checkable {
            let key = (mv.step_index, mv.op_kind.clone(), mv.source_line);
            if let Some(&op) = op_lookup.get(&key) {
                if let Some(pname) = op.fields.get("profile").and_then(EvalVal::as_str) {
                    if let Some(poly) = prof_polys.get(pname) {
                        if let Some((z_lo, z_hi)) = profile_bounds_z(poly) {
                            let samples = sample_lathe_zr_move((prev_z, prev_r), (next_z, next_r), &mv.kind, mv.r);
                            let mut record = |rule: &'static str, depth: f64, sz: f64, sr: f64, msg: String, hint: String| {
                                if depth <= GOUGE_TOL_MM {
                                    return;
                                }
                                let wk = (mv.step_index, mv.op_kind.clone(), rule);
                                if worst_map.get(&wk).is_none_or(|c| depth > c.depth_mm) {
                                    let gc_line = find_gcode_line_in_step(
                                        nc_text,
                                        mv.step_index,
                                        ("X", next_r * 2.0),
                                        ("Z", next_z),
                                    );
                                    worst_map.insert(
                                        wk,
                                        WorstGouge {
                                            depth_mm: depth,
                                            rule,
                                            message: msg,
                                            hint,
                                            setup_index: sm.index,
                                            source_line: mv.source_line,
                                            gcode_line: gc_line,
                                            program_key: program_key.into(),
                                            position_xyz: [
                                                (sr * 1000.0).round() / 1000.0,
                                                0.0,
                                                (sz * 1000.0).round() / 1000.0,
                                            ],
                                        },
                                    );
                                }
                            };

                            let poly_rz = prof_rz.get(pname).map(Vec::as_slice);
                            let headstock = if prog.flavor == "mill_turn"
                                && mv.meta.get("spindle").and_then(|v| v.as_str()) == Some("sub")
                            {
                                HeadstockSide::Right
                            } else {
                                HeadstockSide::Left
                            };

                            match mv.op_kind.as_str() {
                                "bore_rough" => {
                                    let tool_fields = cur_tool.as_deref().and_then(|n| prog.tools.get(n));
                                    let env = build_gouge_turning_envelope(tool_fields, true, 0.0, &prog.machine);
                                    for &(sz, sr) in &samples {
                                        if sz >= z_lo + 0.05 && sz <= z_hi - 0.05 {
                                            if let Some(max_r) = profile_radius_window(poly, sz, 0.06, true) {
                                                let gouge = sr - max_r;
                                                if gouge > GOUGE_TOL_MM {
                                                    record(
                                                        "part_gouge_id_bore",
                                                        gouge,
                                                        sz,
                                                        sr,
                                                        format!(
                                                            "Part gouge: {} bored Ø{:.2}mm into narrower ID profile '{}' (max Ø{:.2}mm) at Z{:.2} ({:.3}mm radial gouge).",
                                                            mv.op_kind,
                                                            sr * 2.0,
                                                            pname,
                                                            max_r * 2.0,
                                                            sz,
                                                            gouge
                                                        ),
                                                        format!(
                                                            "Stop boring passes cleanly where ID profile '{}' narrows.",
                                                            pname
                                                        ),
                                                    );
                                                }
                                            }
                                        }
                                        if sz >= z_lo - 0.1 && sz <= z_hi + 0.1 {
                                            if let Some(rz) = poly_rz {
                                                if let Some(w_depth) = check_insert_wedge_gouge_at_pose(
                                                    sr, sz, "id", &env, rz, headstock,
                                                ) {
                                                    if w_depth > GOUGE_TOL_MM {
                                                        record(
                                                            "part_gouge_id_bore",
                                                            w_depth,
                                                            sz,
                                                            sr,
                                                            format!(
                                                                "Part gouge: bore_rough insert wedge ({}, {:.1}deg trailing clearance) gouged {:.3}mm radially into ID profile '{}' at Z{:.2} Ø{:.2}mm.",
                                                                env.insert.code,
                                                                env.trailing_clearance_deg,
                                                                w_depth,
                                                                pname,
                                                                sz,
                                                                sr * 2.0
                                                            ),
                                                            format!(
                                                                "Use an insert/boring bar with sufficient clearance or groove this ID undercut on '{}'.",
                                                                pname
                                                            ),
                                                        );
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                                "bore_finish" => {
                                    let is_controller_tnrc = mv
                                        .meta
                                        .get("comp_mode")
                                        .and_then(|v| v.as_str())
                                        == Some("controller");
                                    let tool_fields = cur_tool.as_deref().and_then(|n| prog.tools.get(n));
                                    let hand_non_right = tool_fields
                                        .and_then(|t| t.get("hand"))
                                        .and_then(EvalVal::as_str)
                                        .and_then(|h| TurningHand::parse(h).ok())
                                        .is_some_and(|h| h != TurningHand::Right);
                                    let is_nose_centre = tool_fields
                                        .and_then(|t| t.get("reference_point"))
                                        .and_then(EvalVal::as_str)
                                        == Some("nose_centre");
                                    let id_comp_active = !is_controller_tnrc
                                        && (hand_non_right
                                            || tool_fields.is_some_and(|t| {
                                                t.get("nose_comp").and_then(EvalVal::as_bool).unwrap_or(false)
                                                    || is_nose_centre
                                                    || t.get("tip_direction").and_then(EvalVal::as_qty).is_some()
                                            }));
                                    let nose_r = if id_comp_active {
                                        tool_fields
                                            .and_then(|t| q_val(t.get("nose_rad"), &[Dimension::Length]))
                                            .unwrap_or(0.0)
                                            .max(0.0)
                                    } else {
                                        0.0
                                    };
                                    let env = build_gouge_turning_envelope(tool_fields, true, nose_r, &prog.machine);
                                    for &(sz, sr) in &samples {
                                        let (tip_r, tip_z, cr_raw, cz) = resolve_turning_tip_and_center(
                                            sr, sz, "id", &env, is_nose_centre && !is_controller_tnrc, headstock,
                                        );
                                        if sz >= z_lo + 0.05 && sz <= z_hi - 0.05 {
                                            if nose_r > 1e-4 {
                                                let cr = cr_raw.max(0.0);
                                                if let Some(env_r) = profile_radius_window(poly, cz, 0.08, true) {
                                                    if cr > env_r {
                                                        let d = min_dist_to_zr_poly((cz, cr), poly);
                                                        let gouge = nose_r + d;
                                                        if gouge > GOUGE_TOL_MM {
                                                            record(
                                                                "part_gouge_id_bore",
                                                                gouge,
                                                                sz,
                                                                sr,
                                                                format!(
                                                                    "Part gouge: bore_finish insert crossed {:.3}mm outside ID profile '{}' at Z{:.2} Ø{:.2}mm.",
                                                                    gouge,
                                                                    pname,
                                                                    sz,
                                                                    sr * 2.0
                                                                ),
                                                                format!(
                                                                    "Stop boring passes cleanly where ID profile '{}' narrows.",
                                                                    pname
                                                                ),
                                                            );
                                                        }
                                                    }
                                                }
                                            } else if let Some(max_r) = profile_radius_window(poly, sz, 0.06, true) {
                                                let gouge = sr - max_r;
                                                if gouge > GOUGE_TOL_MM {
                                                    record(
                                                        "part_gouge_id_bore",
                                                        gouge,
                                                        sz,
                                                        sr,
                                                        format!(
                                                            "Part gouge: {} bored Ø{:.2}mm into narrower ID profile '{}' (max Ø{:.2}mm) at Z{:.2} ({:.3}mm radial gouge).",
                                                            mv.op_kind,
                                                            sr * 2.0,
                                                            pname,
                                                            max_r * 2.0,
                                                            sz,
                                                            gouge
                                                        ),
                                                        format!(
                                                            "Stop boring passes cleanly where ID profile '{}' narrows.",
                                                            pname
                                                        ),
                                                    );
                                                }
                                            }
                                        }
                                        if !is_controller_tnrc && sz >= z_lo - 2.0 * nose_r - 0.1 && sz <= z_hi + 2.0 * nose_r + 0.1 {
                                            if let Some(rz) = poly_rz {
                                                if let Some(w_depth) = check_insert_wedge_gouge_at_pose(
                                                    tip_r, tip_z, "id", &env, rz, headstock,
                                                ) {
                                                    if w_depth > GOUGE_TOL_MM {
                                                        record(
                                                            "part_gouge_id_bore",
                                                            w_depth,
                                                            sz,
                                                            sr,
                                                            format!(
                                                                "Part gouge: bore_finish insert wedge ({}, {:.1}deg trailing clearance) gouged {:.3}mm radially into ID profile '{}' at Z{:.2} Ø{:.2}mm.",
                                                                env.insert.code,
                                                                env.trailing_clearance_deg,
                                                                w_depth,
                                                                pname,
                                                                sz,
                                                                sr * 2.0
                                                            ),
                                                            format!(
                                                                "Use an insert/boring bar with sufficient clearance or groove this ID undercut on '{}'.",
                                                                pname
                                                            ),
                                                        );
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                                "turn_rough" => {
                                    let tool_fields = cur_tool.as_deref().and_then(|n| prog.tools.get(n));
                                    let is_nose_centre = tool_fields
                                        .and_then(|t| t.get("reference_point"))
                                        .and_then(EvalVal::as_str)
                                        == Some("nose_centre");
                                    let nose_r = tool_fields
                                        .and_then(|t| q_val(t.get("nose_rad"), &[Dimension::Length]))
                                        .unwrap_or(0.0)
                                        .max(0.0);
                                    let env = build_gouge_turning_envelope(tool_fields, false, nose_r, &prog.machine);
                                    for &(sz, sr) in &samples {
                                        if sz >= z_lo + 0.05 && sz <= z_hi - 0.05 {
                                            if let Some(min_r) = profile_radius_window(poly, sz, 0.06, false) {
                                                let gouge = min_r - sr;
                                                if gouge > GOUGE_TOL_MM {
                                                    record(
                                                        "part_gouge_od_turn",
                                                        gouge,
                                                        sz,
                                                        sr,
                                                        format!(
                                                            "Part gouge: turn_rough cut Ø{:.2}mm inside finished OD profile '{}' (min Ø{:.2}mm) at Z{:.2} ({:.3}mm radial gouge).",
                                                            sr * 2.0,
                                                            pname,
                                                            min_r * 2.0,
                                                            sz,
                                                            gouge
                                                        ),
                                                        format!(
                                                            "Keep rough turning passes outside finished OD profile '{}'.",
                                                            pname
                                                        ),
                                                    );
                                                }
                                            }
                                        }
                                        if sz >= z_lo - 2.0 * nose_r - 0.1 && sz <= z_hi + 2.0 * nose_r + 0.1 {
                                            if let Some(rz) = poly_rz {
                                                let (tip_r, tip_z, _, _) = resolve_turning_tip_and_center(
                                                    sr, sz, "od", &env, is_nose_centre, headstock,
                                                );
                                                if let Some(w_depth) = check_insert_wedge_gouge_at_pose(
                                                    tip_r, tip_z, "od", &env, rz, headstock,
                                                ) {
                                                    if w_depth > GOUGE_TOL_MM {
                                                        record(
                                                            "part_gouge_od_turn",
                                                            w_depth,
                                                            sz,
                                                            sr,
                                                            format!(
                                                                "Part gouge: turn_rough insert wedge ({}, {:.1}deg trailing clearance) gouged {:.3}mm radially into OD profile '{}' at Z{:.2} Ø{:.2}mm.",
                                                                env.insert.code,
                                                                env.trailing_clearance_deg,
                                                                w_depth,
                                                                pname,
                                                                sz,
                                                                sr * 2.0
                                                            ),
                                                            format!(
                                                                "Use a profiling/grooving insert with sufficient trailing clearance or split into right/left passes on '{}'.",
                                                                pname
                                                            ),
                                                        );
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                                "turn_finish" => {
                                    // Verify BOTH the circular nose tip (for Tip 3 right, Tip 4 left, and Tip 8 neutral)
                                    // AND the full 2D insert cutting/trailing wedge + holder clearance envelope.
                                    // In opt-in `comp_mode: controller` (G41/G42 TNRC), programmed coordinates are nominal
                                    // part-print coordinates (the controller offsets the nose radius dynamically).
                                    let is_controller_tnrc = mv
                                        .meta
                                        .get("comp_mode")
                                        .and_then(|v| v.as_str())
                                        == Some("controller");
                                    let tool_fields = cur_tool.as_deref().and_then(|n| prog.tools.get(n));
                                    let is_nose_centre = !is_controller_tnrc
                                        && tool_fields
                                            .and_then(|t| t.get("reference_point"))
                                            .and_then(EvalVal::as_str)
                                            == Some("nose_centre");
                                    let nose_r = if is_controller_tnrc {
                                        0.0
                                    } else {
                                        tool_fields
                                            .and_then(|t| q_val(t.get("nose_rad"), &[Dimension::Length]))
                                            .unwrap_or(0.0)
                                            .max(0.0)
                                    };
                                    let env = build_gouge_turning_envelope(tool_fields, false, nose_r, &prog.machine);
                                    for &(sz, sr) in &samples {
                                        let (tip_r, tip_z, cr, cz) = resolve_turning_tip_and_center(
                                            sr, sz, "od", &env, is_nose_centre, headstock,
                                        );
                                        if sz >= z_lo + 0.05 && sz <= z_hi - 0.05 {
                                            if nose_r > 1e-4 {
                                                if let Some(env_r) = profile_radius_window(poly, cz, 0.08, false) {
                                                    if cr < env_r {
                                                        let d = min_dist_to_zr_poly((cz, cr), poly);
                                                        let gouge = nose_r + d;
                                                        if gouge > GOUGE_TOL_MM {
                                                            record(
                                                                "part_gouge_od_finish",
                                                                gouge,
                                                                sz,
                                                                sr,
                                                                format!(
                                                                    "Part gouge: turn_finish insert crossed {:.3}mm inside OD profile '{}' at Z{:.2} Ø{:.2}mm.",
                                                                    gouge,
                                                                    pname,
                                                                    sz,
                                                                    sr * 2.0
                                                                ),
                                                                format!("Verify finish turning path against OD profile '{}'.", pname),
                                                            );
                                                        }
                                                    }
                                                }
                                            } else if let Some(min_r) = profile_radius_window(poly, sz, 0.06, false) {
                                                let gouge = min_r - sr;
                                                if gouge > GOUGE_TOL_MM {
                                                    record(
                                                        "part_gouge_od_finish",
                                                        gouge,
                                                        sz,
                                                        sr,
                                                        format!(
                                                            "Part gouge: turn_finish cut Ø{:.2}mm inside OD profile '{}' (min Ø{:.2}mm) at Z{:.2}.",
                                                            sr * 2.0,
                                                            pname,
                                                            min_r * 2.0,
                                                            sz
                                                        ),
                                                        format!("Verify finish turning path against OD profile '{}'.", pname),
                                                    );
                                                }
                                            }
                                        }
                                        if !is_controller_tnrc && sz >= z_lo - 2.0 * nose_r - 0.1 && sz <= z_hi + 2.0 * nose_r + 0.1 {
                                            if let Some(rz) = poly_rz {
                                                if let Some(w_depth) = check_insert_wedge_gouge_at_pose(
                                                    tip_r, tip_z, "od", &env, rz, headstock,
                                                ) {
                                                    if w_depth > GOUGE_TOL_MM {
                                                        record(
                                                            "part_gouge_od_finish",
                                                            w_depth,
                                                            sz,
                                                            sr,
                                                            format!(
                                                                "Part gouge: turn_finish insert wedge ({}, {:.1}deg trailing clearance) gouged {:.3}mm radially into OD profile '{}' at Z{:.2} Ø{:.2}mm.",
                                                                env.insert.code,
                                                                env.trailing_clearance_deg,
                                                                w_depth,
                                                                pname,
                                                                sz,
                                                                sr * 2.0
                                                            ),
                                                            format!(
                                                                "Use a profiling/grooving insert with sufficient trailing clearance or split into right/left passes on '{}'.",
                                                                pname
                                                            ),
                                                        );
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                                _ => {}
                            }
                        }
                    }
                }
            }
        }

        cur_r = next_r;
        cur_z = next_z;
    }

    // Direct G-code replay pass for lathe and mill-turn turning/boring: catches post-processor
    // bugs and hand-edited/tampered G-code moves with exact 1-based NC line numbers.
    if matches!(prog.flavor.as_str(), "lathe" | "mill_turn") && !nc_text.is_empty() {
        replay_lathe_gcode_gouges(
            prog,
            exp_setup,
            sm.index,
            tool_lookup,
            &prof_polys,
            &prof_rz,
            program_key,
            nc_text,
            prog.flavor == "mill_turn",
            &mut worst_map,
        );
    }

    for (_, wg) in worst_map {
        let depth_mm = (wg.depth_mm * 1000.0).round() / 1000.0;
        findings.push(PartGougeFinding {
            setup_index: wg.setup_index,
            program_key: wg.program_key.clone(),
            gcode_line: wg.gcode_line,
            source_line: wg.source_line,
            rule: wg.rule.into(),
            depth_mm,
            position_xyz: wg.position_xyz,
            message: wg.message.clone(),
        });
        issues.push(GcodeVerifyIssue {
            code: "CNC-GC06".into(),
            severity: Severity::Error,
            rule: wg.rule.into(),
            program_key: wg.program_key,
            gcode_line: wg.gcode_line,
            message: wg.message,
            hint: Some(wg.hint),
            setup_index: Some(wg.setup_index),
            source_line: Some(wg.source_line),
        });
    }
}

fn min_dist_to_zr_poly(pt: (f64, f64), poly: &[lathe_path::P]) -> f64 {
    let mut best = f64::INFINITY;
    for w in poly.windows(2) {
        best = best.min(dist_point_to_segment(pt, (w[0].z, w[0].r), (w[1].z, w[1].r)));
    }
    best
}

// ============================================================================
// DIRECT G-CODE REPLAY GOUGE PASS (CATCHES POST-PROCESSOR & HAND-EDIT GOUGES)
// ============================================================================

#[allow(clippy::too_many_arguments)]
fn replay_mill3_gcode_gouges(
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
    setup_idx: usize,
    tool_lookup: &HashMap<usize, String>,
    program_key: &str,
    nc_text: &str,
    worst_map: &mut BTreeMap<(usize, String, &'static str), WorstGouge>,
) {
    let datum_frame = crate::datum_frame::resolve_mill3_xy_datum(prog, exp_setup);
    let datum_shift_x = datum_frame.shift_x;
    let datum_shift_y = datum_frame.shift_y;
    let mut step_index: usize = 0;
    let mut cur_tool: Option<String> = None;
    let mut staged_tool: Option<String> = None;
    let mut motion_mode: i32 = 0;
    let mut abs_mode = true;
    let mut g68_active = false;
    let mut mcall_active = false;
    let mut cur_x = 0.0f64;
    let mut cur_y = 0.0f64;
    let mut cur_z = 25.0f64;

    for (line_idx, raw_line) in nc_text.lines().enumerate() {
        let gcode_line = line_idx + 1;
        if let Some(st) = parse_step_comment(raw_line) {
            step_index = st;
        }
        let parsed = parse_gouge_line(raw_line);
        if parsed.is_empty() {
            continue;
        }

        let has_supa = parsed.has_siemens_keyword("SUPA");
        let has_mcall = parsed.has_siemens_keyword("MCALL");
        let has_trafoof = parsed.has_siemens_keyword("TRAFOOF");
        let has_diam = parsed.has_siemens_keyword("DIAMON") || parsed.has_siemens_keyword("DIAMOF");

        let mut skip_line =
            has_supa || has_trafoof || has_diam || parsed.lims.is_some() || parsed.has_okuma_call;

        // Siemens MCALL / CYCLE81–CYCLE89 / CYCLE832 / CYCLE800 / TRAORI handling
        if parsed.cycle_calls.iter().any(|c| is_siemens_drilling_cycle(c)) {
            if has_mcall {
                mcall_active = true;
                motion_mode = 81;
            }
            skip_line = true;
        } else if !parsed.cycle_calls.is_empty() {
            // CYCLE832, CYCLE800, CYCLE951, CYCLE952, CYCLE99, TRAORI, etc.
            skip_line = true;
        } else if has_mcall {
            // Bare `MCALL` cancels modal Siemens drilling/tapping cycle
            mcall_active = false;
            motion_mode = 80;
            skip_line = true;
        }

        // Fractional G-codes (Syntec/Fanuc/Brother G05.1, 5-axis G68.2/G53.1/G43.4/G43.5, Wave 3 G33.1/G84.2)
        for &(major, minor) in &parsed.g_sub_codes {
            match (major, minor) {
                (5, 1) | (53, 1) | (43, 4) | (43, 5) => skip_line = true,
                (68, 2) => {
                    g68_active = true;
                    skip_line = true;
                }
                (33, 1) | (84, 2) => {
                    motion_mode = 84;
                    skip_line = true;
                }
                _ => {}
            }
        }

        let mut has_m06 = false;
        let mut has_d_positive = false;
        let mut x_w: Option<f64> = None;
        let mut y_w: Option<f64> = None;
        let mut z_w: Option<f64> = None;
        let mut i_w: Option<f64> = None;
        let mut j_w: Option<f64> = None;
        let mut r_w: Option<f64> = parsed.cr;

        if let Some(ref tname) = parsed.named_tool {
            if let Some(resolved) = resolve_named_tool(prog, tool_lookup, tname) {
                staged_tool = Some(resolved);
            }
        }

        for &(letter, val) in &parsed.words {
            match letter {
                'G' => {
                    let g = val.round() as i32;
                    match g {
                        0 | 1 | 2 | 3 => motion_mode = g,
                        4 | 5 | 10 | 28 | 30 | 33 | 53 | 70 | 71 | 130 | 131 | 140 | 141 | 169
                        | 170 | 187 | 234 | 254 | 255 => skip_line = true,
                        68 => {
                            g68_active = true;
                            skip_line = true;
                        }
                        69 => {
                            g68_active = false;
                            skip_line = true;
                        }
                        74 | 77 | 78 | 81..=89 | 274 | 284 => motion_mode = g,
                        80 => motion_mode = 80,
                        90 => abs_mode = true,
                        91 => abs_mode = false,
                        // Brother Speedio G100 concurrent ATC + rapid position: loads staged tool
                        // and updates current XYZ in rapid mode (never a contour cut).
                        100 => {
                            has_m06 = true;
                            motion_mode = 0;
                        }
                        _ => {}
                    }
                }
                'M' => match val.round() as i32 {
                    6 => has_m06 = true,
                    29 | 298 | 299 => skip_line = true,
                    _ => {}
                },
                'T' => {
                    let tnum = val.round().max(0.0) as usize;
                    if let Some(name) = tool_lookup.get(&tnum) {
                        staged_tool = Some(name.clone());
                    }
                }
                'D' => {
                    if val > 0.0 {
                        has_d_positive = true;
                    }
                }
                'X' => x_w = Some(val),
                'Y' => y_w = Some(val),
                'Z' => z_w = Some(val),
                'I' => i_w = Some(val),
                'J' => j_w = Some(val),
                'R' => r_w = Some(val),
                _ => {}
            }
        }
        if has_m06 || (cur_tool.is_none() && has_d_positive) {
            if let Some(st) = staged_tool.clone() {
                cur_tool = Some(st);
            }
        }

        if skip_line || g68_active || (x_w.is_none() && y_w.is_none() && z_w.is_none()) {
            continue;
        }

        let next_x = match x_w {
            Some(v) => if abs_mode { v } else { cur_x + v },
            None => cur_x,
        };
        let next_y = match y_w {
            Some(v) => if abs_mode { v } else { cur_y + v },
            None => cur_y,
        };
        let next_z = match z_w {
            Some(v) => if abs_mode { v } else { cur_z + v },
            None => cur_z,
        };

        let is_cut = !mcall_active && matches!(motion_mode, 1 | 2 | 3);
        let xy_dist = (next_x - cur_x).hypot(next_y - cur_y);
        let pure_up_retract = xy_dist < 1e-3 && next_z > cur_z + 1e-4;

        if is_cut && !pure_up_retract && step_index > 0 {
            if let Some(step) = exp_setup.steps.iter().find(|s| s.index == step_index) {
                let ops: Vec<&ExpandedOp> = step
                    .ops
                    .iter()
                    .filter(|op| {
                        let tool_ok = match cur_tool.as_deref() {
                            Some(ct) => op.fields.get("tool").and_then(EvalVal::as_str) == Some(ct),
                            None => true,
                        };
                        tool_ok
                    })
                    .collect();

                // Check only when every op for this (step, tool) is a single checkable contour family
                // (prevents false positives when a single step mixes drilling/facing/unrelated contours on the same tool).
                let all_inside = !ops.is_empty()
                    && ops
                        .iter()
                        .all(|o| matches!(o.kind.as_str(), "pocket" | "rest_pocket" | "profile_inside"));
                let all_outside = !ops.is_empty() && ops.iter().all(|o| o.kind == "profile_outside");
                // Multi-tool multi-boss steps can combine `pocket`/`rest_pocket` (synthetic stock boundary +
                // boss islands) with `profile_outside` wall finish passes on those same bosses using the same tool.
                let mixed_multi_boss = !all_inside
                    && !all_outside
                    && !ops.is_empty()
                    && ops.iter().all(|o| {
                        o.kind == "profile_outside"
                            || (matches!(o.kind.as_str(), "pocket" | "rest_pocket")
                                && o.fields.get("islands").is_some()
                                && o.fields
                                    .get("boundary")
                                    .and_then(EvalVal::as_str)
                                    .is_some_and(|b| b.starts_with("__mc_stock_")))
                    });

                if all_inside || all_outside || mixed_multi_boss {
                    let any_controller_crc = ops.iter().any(|o| {
                        let empty_tf = HashMap::new();
                        let tf = o
                            .fields
                            .get("tool")
                            .and_then(EvalVal::as_str)
                            .and_then(|n| prog.tools.get(n))
                            .unwrap_or(&empty_tf);
                        crate::validator::resolve_mill_comp_mode(o, tf)
                            == crate::validator::MillCompMode::Controller
                    });
                    if any_controller_crc {
                        cur_x = next_x;
                        cur_y = next_y;
                        cur_z = next_z;
                        continue;
                    }
                    let tool_r = cur_tool
                        .as_deref()
                        .or_else(|| ops[0].fields.get("tool").and_then(EvalVal::as_str))
                        .and_then(|n| prog.tools.get(n))
                        .and_then(|tf| q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter]))
                        .map(|d| d * 0.5)
                        .unwrap_or(0.0);

                    if tool_r > 1e-6 {
                        let kind = match motion_mode {
                            2 => "arc_cw",
                            3 => "arc_ccw",
                            _ => "linear",
                        };
                        let (eff_i, eff_j) = if matches!(motion_mode, 2 | 3)
                            && i_w.is_none()
                            && j_w.is_none()
                        {
                            if let Some(rv) = r_w {
                                match arc_ij_from_radius((cur_x, cur_y), (next_x, next_y), motion_mode == 3, rv) {
                                    Some((ii, jj)) => (Some(ii), Some(jj)),
                                    None => (i_w, j_w),
                                }
                            } else {
                                (i_w, j_w)
                            }
                        } else {
                            (i_w, j_w)
                        };
                        let samples = sample_mill_move_2d(
                            (cur_x - datum_shift_x, cur_y - datum_shift_y, cur_z),
                            (next_x - datum_shift_x, next_y - datum_shift_y, next_z),
                            kind,
                            eff_i,
                            eff_j,
                        );

                        // Conservative floor & allowance across all ops sharing this (step, tool)
                        let min_leave_wall = ops
                            .iter()
                            .map(|o| q_val(o.fields.get("leave_wall"), &[Dimension::Length]).unwrap_or(0.0))
                            .fold(f64::INFINITY, f64::min);
                        let min_z_allowed = ops
                            .iter()
                            .map(|o| {
                                let zt = q_val(o.fields.get("z_top"), &[Dimension::Length]).unwrap_or(0.0) + o.transform.dz;
                                let zb = q_val(o.fields.get("z_bottom"), &[Dimension::Length])
                                    .map(|z| z + o.transform.dz)
                                    .or_else(|| {
                                        q_val(o.fields.get("depth"), &[Dimension::Length])
                                            .map(|d| zt - d.abs())
                                    })
                                    .unwrap_or(zt - 5.0);
                                let lf = q_val(o.fields.get("leave_floor"), &[Dimension::Length]).unwrap_or(0.0);
                                zb + lf
                            })
                            .fold(f64::INFINITY, f64::min);
                        let max_z_top = ops
                            .iter()
                            .map(|o| q_val(o.fields.get("z_top"), &[Dimension::Length]).unwrap_or(0.0) + o.transform.dz)
                            .fold(f64::NEG_INFINITY, f64::max);

                        let op_kind_str = ops[0].kind.clone();
                        let src_line = ops[0].span.line;
                        let tool_fields_opt = cur_tool
                            .as_deref()
                            .or_else(|| ops[0].fields.get("tool").and_then(EvalVal::as_str))
                            .and_then(|n| prog.tools.get(n));
                        let uses_controller_crc = tool_fields_opt.is_some_and(|tf| {
                            ops.iter().any(|o| {
                                crate::validator::resolve_mill_comp_mode(o, tf)
                                    == crate::validator::MillCompMode::Controller
                            })
                        });
                        let ball_shift = tool_fields_opt
                            .filter(|tf| {
                                crate::validator::resolve_length_ref(tf)
                                    == crate::validator::MillLengthRef::BallCenter
                            })
                            .map(|tf| {
                                let tt = tf.get("type").and_then(EvalVal::as_str).unwrap_or("");
                                if tt == "ball_end_mill" {
                                    tool_r
                                } else if tt == "bull_nose_end_mill" {
                                    q_val(tf.get("tip_rad"), &[Dimension::Length]).unwrap_or(0.0)
                                } else {
                                    0.0
                                }
                            })
                            .unwrap_or(0.0);
                        let req_clear = if uses_controller_crc {
                            min_leave_wall
                        } else {
                            tool_r + min_leave_wall
                        };

                        let mut record = |rule: &'static str, depth: f64, sx: f64, sy: f64, sz: f64, msg: String, hint: String| {
                            if depth <= GOUGE_TOL_MM {
                                return;
                            }
                            let k = (step_index, op_kind_str.clone(), rule);
                            if worst_map.get(&k).is_none_or(|c| depth > c.depth_mm) {
                                let gx = sx + datum_shift_x;
                                let gy = sy + datum_shift_y;
                                worst_map.insert(
                                    k,
                                    WorstGouge {
                                        depth_mm: depth,
                                        rule,
                                        message: msg,
                                        hint,
                                        setup_index: setup_idx,
                                        source_line: src_line,
                                        gcode_line,
                                        program_key: program_key.into(),
                                        position_xyz: [
                                            (gx * 1000.0).round() / 1000.0,
                                            (gy * 1000.0).round() / 1000.0,
                                            (sz * 1000.0).round() / 1000.0,
                                        ],
                                    },
                                );
                            }
                        };

                        for &(sx, sy, raw_sz) in &samples {
                            let sz = raw_sz - ball_shift;
                            if sz >= max_z_top - 0.01 {
                                continue;
                            }
                            if sz < min_z_allowed - GOUGE_TOL_MM {
                                let gouge = min_z_allowed - sz;
                                record(
                                    "part_gouge_floor",
                                    gouge,
                                    sx,
                                    sy,
                                    sz,
                                    format!(
                                        "Part gouge (G-code L{}): cut {:.3}mm below declared floor (Z{:.3} < min Z{:.3}) at ({:.2}, {:.2}).",
                                        gcode_line, gouge, sz, min_z_allowed, sx, sy
                                    ),
                                    "Verify Z depth in G-code against declared z_bottom and leave_floor.".into(),
                                );
                            }

                            if all_inside {
                                // Pick the contour op that contains (or is closest to) (sx, sy)
                                let best_op = ops
                                    .iter()
                                    .copied()
                                    .max_by(|a, b| {
                                        let get_sd = |o: &ExpandedOp| {
                                            let fname = if o.kind == "profile_inside" { "contour" } else { "boundary" };
                                            o.fields
                                                .get(fname)
                                                .and_then(EvalVal::as_str)
                                                .and_then(|n| prog.contours.get(n))
                                                .and_then(|c| inside_contour_wall_signed_dist(prog, setup_idx, o, (sx, sy), c, tool_r))
                                                .unwrap_or(f64::NEG_INFINITY)
                                        };
                                        get_sd(a).total_cmp(&get_sd(b))
                                    });
                                if let Some(op) = best_op {
                                    let fname = if op.kind == "profile_inside" { "contour" } else { "boundary" };
                                    if let Some(bname) = op.fields.get(fname).and_then(EvalVal::as_str) {
                                        if let Some(bcont) = prog.contours.get(bname) {
                                            let sd_opt = inside_contour_wall_signed_dist(prog, setup_idx, op, (sx, sy), bcont, tool_r);
                                            if let Some(sd) = sd_opt {
                                                let gouge = req_clear - sd;
                                                if gouge > GOUGE_TOL_MM {
                                                    let rule = if op.kind == "profile_inside" {
                                                        "part_gouge_profile_inside"
                                                    } else {
                                                        "part_gouge_pocket_wall"
                                                    };
                                                    record(
                                                        rule,
                                                        gouge,
                                                        sx,
                                                        sy,
                                                        sz,
                                                        format!(
                                                            "Part gouge (G-code L{}): encroached {:.3}mm past '{}' wall at ({:.2}, {:.2}, Z{:.2}).",
                                                            gcode_line, gouge, bname, sx, sy, sz
                                                        ),
                                                        format!("Keep cutter center >= {:.2}mm inside '{}'.", req_clear, bname),
                                                    );
                                                }
                                            }
                                        }
                                    }
                                    if let Some(EvalVal::List(isl_list)) = op.fields.get("islands") {
                                        for item in isl_list {
                                            if let Some(iname) = item.as_str() {
                                                if let Some(icont) = prog.contours.get(iname) {
                                                    if let Some(sd) = signed_dist_contour((sx, sy), icont, &op.transform) {
                                                        let gouge = sd + req_clear;
                                                        if gouge > GOUGE_TOL_MM {
                                                            record(
                                                                "part_gouge_island",
                                                                gouge,
                                                                sx,
                                                                sy,
                                                                sz,
                                                                format!(
                                                                    "Part gouge (G-code L{}): cut {:.3}mm into island '{}' at ({:.2}, {:.2}, Z{:.2}).",
                                                                    gcode_line, gouge, iname, sx, sy, sz
                                                                ),
                                                                format!("Keep cutter center >= {:.2}mm outside island '{}'.", req_clear, iname),
                                                            );
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            } else if all_outside || mixed_multi_boss {
                                for op in &ops {
                                    if op.kind == "profile_outside" {
                                        if let Some(cname) = op.fields.get("contour").and_then(EvalVal::as_str) {
                                            if let Some(ccont) = prog.contours.get(cname) {
                                                if let Some(sd) = signed_dist_contour((sx, sy), ccont, &op.transform) {
                                                    let gouge = sd + req_clear;
                                                    if gouge > GOUGE_TOL_MM {
                                                        record(
                                                            "part_gouge_profile_outside",
                                                            gouge,
                                                            sx,
                                                            sy,
                                                            sz,
                                                            format!(
                                                                "Part gouge (G-code L{}): cut {:.3}mm into outer contour '{}' at ({:.2}, {:.2}, Z{:.2}).",
                                                                gcode_line, gouge, cname, sx, sy, sz
                                                            ),
                                                            format!("Keep cutter center >= {:.2}mm outside contour '{}'.", req_clear, cname),
                                                        );
                                                    }
                                                }
                                            }
                                        }
                                    } else if let Some(EvalVal::List(isl_list)) = op.fields.get("islands") {
                                        for item in isl_list {
                                            if let Some(iname) = item.as_str() {
                                                if let Some(icont) = prog.contours.get(iname) {
                                                    if let Some(sd) = signed_dist_contour((sx, sy), icont, &op.transform) {
                                                        let gouge = sd + req_clear;
                                                        if gouge > GOUGE_TOL_MM {
                                                            record(
                                                                "part_gouge_island",
                                                                gouge,
                                                                sx,
                                                                sy,
                                                                sz,
                                                                format!(
                                                                    "Part gouge (G-code L{}): cut {:.3}mm into sibling boss '{}' at ({:.2}, {:.2}, Z{:.2}).",
                                                                    gcode_line, gouge, iname, sx, sy, sz
                                                                ),
                                                                format!("Keep cutter center >= {:.2}mm outside boss '{}'.", req_clear, iname),
                                                            );
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        cur_x = next_x;
        cur_y = next_y;
        cur_z = next_z;
    }
}

#[derive(Clone, Copy)]
struct ActiveGcodePlane {
    active: bool,
    origin: [f64; 3],
    u_m: [f64; 3],
    v_m: [f64; 3],
    w_m: [f64; 3],
    is_dwo: bool,
}

impl ActiveGcodePlane {
    fn identity() -> Self {
        Self {
            active: false,
            origin: [0.0, 0.0, 0.0],
            u_m: [1.0, 0.0, 0.0],
            v_m: [0.0, 1.0, 0.0],
            w_m: [0.0, 0.0, 1.0],
            is_dwo: false,
        }
    }

    fn from_basis(origin: [f64; 3], basis: PlaneBasis3D, is_dwo: bool) -> Self {
        Self {
            active: true,
            origin,
            u_m: basis.0,
            v_m: basis.1,
            w_m: basis.2,
            is_dwo,
        }
    }

    fn from_g68_2(origin: [f64; 3], i_deg: f64, j_deg: f64, k_deg: f64) -> Self {
        Self::from_basis(origin, basis_from_euler_zxz(i_deg, j_deg, k_deg), false)
    }

    fn from_oo88(origin: [f64; 3], a_deg: f64, b_deg: f64, c_deg: f64) -> Self {
        Self::from_basis(origin, work_plane_basis(a_deg, b_deg, c_deg), false)
    }

    fn from_dwo(a_deg: f64, b_deg: f64, c_deg: f64) -> Self {
        Self::from_basis([0.0, 0.0, 0.0], work_plane_basis(a_deg, b_deg, c_deg), true)
    }

    #[inline]
    fn to_global(self, x: f64, y: f64, z: f64) -> [f64; 3] {
        [
            self.origin[0] + x * self.u_m[0] + y * self.v_m[0] + z * self.w_m[0],
            self.origin[1] + x * self.u_m[1] + y * self.v_m[1] + z * self.w_m[1],
            self.origin[2] + x * self.u_m[2] + y * self.v_m[2] + z * self.w_m[2],
        ]
    }
}

type PlaneBasis3D = ([f64; 3], [f64; 3], [f64; 3]);

#[inline]
fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn op_plane_frame(wp: Option<&WorkPlaneSpec>) -> ([f64; 3], PlaneBasis3D) {
    match wp {
        Some(w) => (
            w.origin_mm,
            work_plane_basis(w.tilt_a_deg, w.tilt_b_deg, w.rotate_c_deg),
        ),
        None => (
            [0.0, 0.0, 0.0],
            ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
        ),
    }
}

#[inline]
fn project_global_to_plane(
    g: [f64; 3],
    orig: [f64; 3],
    basis: PlaneBasis3D,
) -> (f64, f64, f64) {
    let d = [g[0] - orig[0], g[1] - orig[1], g[2] - orig[2]];
    (dot3(d, basis.0), dot3(d, basis.1), dot3(d, basis.2))
}

#[inline]
fn local_to_global(
    p: (f64, f64, f64),
    orig: [f64; 3],
    basis: PlaneBasis3D,
) -> [f64; 3] {
    [
        orig[0] + p.0 * basis.0[0] + p.1 * basis.1[0] + p.2 * basis.2[0],
        orig[1] + p.0 * basis.0[1] + p.1 * basis.1[1] + p.2 * basis.2[1],
        orig[2] + p.0 * basis.0[2] + p.1 * basis.1[2] + p.2 * basis.2[2],
    ]
}

/// Select the ops in `step_ops` that belong to `active_plane` for the current tool.
fn select_plane_ops<'a>(
    step_ops: &[&'a ExpandedOp],
    active_plane: &ActiveGcodePlane,
    move_mid_global: [f64; 3],
) -> Vec<&'a ExpandedOp> {
    if !active_plane.active {
        return step_ops
            .iter()
            .copied()
            .filter(|op| op.work_plane.is_none())
            .collect();
    }

    let tilted: Vec<&ExpandedOp> = step_ops
        .iter()
        .copied()
        .filter(|op| op.work_plane.is_some())
        .collect();
    if tilted.is_empty() {
        return Vec::new();
    }

    // Collect distinct work-plane names present in this step for this tool.
    let mut distinct_planes: Vec<&WorkPlaneSpec> = Vec::new();
    for op in &tilted {
        if let Some(ref wp) = op.work_plane {
            if !distinct_planes.iter().any(|p| p.name == wp.name) {
                distinct_planes.push(wp);
            }
        }
    }

    // If only one tilted work plane exists in this step for this tool, match it directly
    // so both origin shifts and rotary-angle tampers in G68.2/CYCLE800/G254/CALL OO88 are caught.
    if distinct_planes.len() == 1 {
        return tilted;
    }

    // Multiple tilted work planes in the same step (e.g. C0 & C180 wrench flats):
    // narrow by tool-axis alignment, then by closest origin / plane depth.
    let mut aligned: Vec<&WorkPlaneSpec> = distinct_planes
        .into_iter()
        .filter(|wp| {
            let (_, _, ow) = work_plane_basis(wp.tilt_a_deg, wp.tilt_b_deg, wp.rotate_c_deg);
            dot3(active_plane.w_m, ow) > 0.999
        })
        .collect();
    if aligned.is_empty() {
        return Vec::new();
    }
    if aligned.len() > 1 {
        aligned.sort_by(|a, b| {
            let score = |wp: &WorkPlaneSpec| -> f64 {
                if !active_plane.is_dwo {
                    let dx = wp.origin_mm[0] - active_plane.origin[0];
                    let dy = wp.origin_mm[1] - active_plane.origin[1];
                    let dz = wp.origin_mm[2] - active_plane.origin[2];
                    dx * dx + dy * dy + dz * dz
                } else {
                    let (_, _, ow) = work_plane_basis(wp.tilt_a_deg, wp.tilt_b_deg, wp.rotate_c_deg);
                    let d = [
                        move_mid_global[0] - wp.origin_mm[0],
                        move_mid_global[1] - wp.origin_mm[1],
                        move_mid_global[2] - wp.origin_mm[2],
                    ];
                    dot3(d, ow).abs()
                }
            };
            score(a).total_cmp(&score(b))
        });
    }
    let chosen_wp = aligned[0];
    tilted
        .into_iter()
        .filter(|op| {
            op.work_plane.as_ref().is_some_and(|w| {
                w.name == chosen_wp.name
                    || crate::surf3d_opt::work_planes_geometrically_same(Some(chosen_wp), Some(w))
            })
        })
        .collect()
}

/// Direct post-G-code gouge replay for 5-axis (`G68.2`/`CYCLE800`/`G254`/`CALL OO88`)
/// and mill-turn (`M200` + `G68.2` / `M110` + `CALL OO88`) milling sections.
#[allow(clippy::too_many_arguments)]
fn replay_tilted_milling_gcode_gouges(
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
    setup_idx: usize,
    tool_lookup: &HashMap<usize, String>,
    program_key: &str,
    nc_text: &str,
    require_m200_mode: bool,
    is_trunnion_ab: bool,
    worst_map: &mut BTreeMap<(usize, String, &'static str), WorstGouge>,
) {
    let mut step_index: usize = 0;
    let mut cur_tool: Option<String> = None;
    let mut staged_tool: Option<String> = None;
    let mut motion_mode: i32 = 0;
    let mut abs_mode = true;
    let mut mcall_active = false;
    let mut rtcp_active = false;
    let mut in_mill_mode = !require_m200_mode;
    let mut active_plane = ActiveGcodePlane::identity();
    let mut cur_a = 0.0f64;
    let mut cur_b = 0.0f64;
    let mut cur_c = 0.0f64;
    let mut cur_x = 0.0f64;
    let mut cur_y = 0.0f64;
    let mut cur_z = 30.0f64;

    for (line_idx, raw_line) in nc_text.lines().enumerate() {
        let gcode_line = line_idx + 1;
        if let Some(st) = parse_step_comment(raw_line) {
            step_index = st;
        }
        let parsed = parse_gouge_line(raw_line);
        if parsed.is_empty() {
            continue;
        }

        let has_supa = parsed.has_siemens_keyword("SUPA");
        let has_mcall = parsed.has_siemens_keyword("MCALL");
        let has_trafoof = parsed.has_siemens_keyword("TRAFOOF");
        let has_diam = parsed.has_siemens_keyword("DIAMON") || parsed.has_siemens_keyword("DIAMOF");
        if has_trafoof {
            rtcp_active = false;
        }

        let mut skip_line =
            has_supa || has_trafoof || has_diam || parsed.lims.is_some() || parsed.has_okuma_call;

        // Okuma OSP `CALL OO88` tilted work plane activation / cancellation
        if parsed.has_okuma_call {
            if let Some((orig, a_deg, b_deg, c_deg, _ph)) = parse_okuma_oo88_args(raw_line) {
                active_plane = ActiveGcodePlane::from_oo88(orig, a_deg, b_deg, c_deg);
                motion_mode = 0;
            } else if raw_line.to_ascii_uppercase().contains("OO88") {
                active_plane = ActiveGcodePlane::identity();
                motion_mode = 0;
            }
            continue;
        }

        // Siemens CYCLE800 tilted work plane activation/cancellation (decoded by `_MODE`)
        if parsed.cycle_calls.iter().any(|c| c == "CYCLE800") {
            match parse_cycle800_args(raw_line) {
                Some(Ok((orig, basis))) => {
                    active_plane = ActiveGcodePlane::from_basis(orig, basis, false);
                }
                None => {
                    active_plane = ActiveGcodePlane::identity();
                }
                Some(Err(_)) => {}
            }
            motion_mode = 0;
            skip_line = true;
        }

        if parsed.cycle_calls.iter().any(|c| c == "TRAORI") {
            rtcp_active = true;
            skip_line = true;
        } else if parsed.cycle_calls.iter().any(|c| is_siemens_drilling_cycle(c)) {
            if has_mcall {
                mcall_active = true;
                motion_mode = 81;
            }
            skip_line = true;
        } else if !parsed.cycle_calls.is_empty() {
            skip_line = true;
        } else if has_mcall {
            mcall_active = false;
            motion_mode = 80;
            skip_line = true;
        }

        let mut is_g68_2 = false;
        for &(major, minor) in &parsed.g_sub_codes {
            match (major, minor) {
                (68, 2) => {
                    is_g68_2 = true;
                    skip_line = true;
                }
                (43, 4) | (43, 5) => {
                    rtcp_active = true;
                    skip_line = true;
                }
                (5, 1) | (53, 1) => skip_line = true,
                (33, 1) | (84, 2) => {
                    motion_mode = 84;
                    skip_line = true;
                }
                _ => {}
            }
        }

        if in_mill_mode {
            if let Some(ref tname) = parsed.named_tool {
                if let Some(resolved) = resolve_named_tool(prog, tool_lookup, tname) {
                    staged_tool = Some(resolved);
                }
            }
        }

        let mut has_m06 = false;
        let mut has_d_positive = false;
        let mut activate_dwo = false;
        let mut cancel_twp = false;
        let mut x_w: Option<f64> = None;
        let mut y_w: Option<f64> = None;
        let mut z_w: Option<f64> = None;
        let mut a_w: Option<f64> = None;
        let mut b_w: Option<f64> = None;
        let mut c_w: Option<f64> = None;
        let mut i_w: Option<f64> = None;
        let mut j_w: Option<f64> = None;
        let mut k_w: Option<f64> = None;
        let mut r_w: Option<f64> = parsed.cr;

        for &(letter, val) in &parsed.words {
            match letter {
                'G' => {
                    let g = val.round() as i32;
                    match g {
                        0..=3 => motion_mode = g,
                        4 | 5 | 10 | 15 | 28 | 30 | 33 | 53 | 65 | 70 | 71 | 130 | 131 | 140 | 141
                        | 187 => {
                            skip_line = true;
                        }
                        49 => {
                            rtcp_active = false;
                        }
                        69 | 255 => {
                            cancel_twp = true;
                            skip_line = true;
                        }
                        169 | 234 => {
                            rtcp_active = true;
                            skip_line = true;
                        }
                        170 => {
                            rtcp_active = false;
                            skip_line = true;
                        }
                        254 => {
                            activate_dwo = true;
                            skip_line = true;
                        }
                        74 | 77 | 78 | 81..=89 | 274 | 284 => motion_mode = g,
                        80 => motion_mode = 80,
                        90 => abs_mode = true,
                        91 => abs_mode = false,
                        100 => {
                            has_m06 = true;
                            motion_mode = 0;
                        }
                        _ => {}
                    }
                }
                'M' => match val.round() as i32 {
                    6 => has_m06 = true,
                    29 | 298 | 299 => skip_line = true,
                    200 | 110 if require_m200_mode => {
                        in_mill_mode = true;
                        motion_mode = 0;
                        skip_line = true;
                    }
                    202 | 109 if require_m200_mode => {
                        in_mill_mode = false;
                        motion_mode = 0;
                        active_plane = ActiveGcodePlane::identity();
                        skip_line = true;
                    }
                    _ => {}
                },
                'T' => {
                    if in_mill_mode {
                        let tnum = val.round().max(0.0) as usize;
                        if let Some(name) = tool_lookup.get(&tnum) {
                            staged_tool = Some(name.clone());
                        }
                    }
                }
                'D' => {
                    if val > 0.0 {
                        has_d_positive = true;
                    }
                }
                'X' => x_w = Some(val),
                'Y' => y_w = Some(val),
                'Z' => z_w = Some(val),
                'A' => a_w = Some(val),
                'B' => b_w = Some(val),
                'C' => c_w = Some(val),
                'I' => i_w = Some(val),
                'J' => j_w = Some(val),
                'K' => k_w = Some(val),
                'R' => r_w = Some(val),
                _ => {}
            }
        }

        if in_mill_mode && (has_m06 || (cur_tool.is_none() && has_d_positive)) {
            if let Some(st) = staged_tool.clone() {
                cur_tool = Some(st);
            }
        }

        if is_g68_2 {
            active_plane = ActiveGcodePlane::from_g68_2(
                [x_w.unwrap_or(0.0), y_w.unwrap_or(0.0), z_w.unwrap_or(0.0)],
                i_w.unwrap_or(0.0),
                j_w.unwrap_or(0.0),
                k_w.unwrap_or(0.0),
            );
            motion_mode = 0;
            continue;
        }
        if !skip_line {
            if let Some(a) = a_w {
                cur_a = a;
            }
            if let Some(b) = b_w {
                cur_b = b;
            }
            if let Some(c) = c_w {
                cur_c = c;
            }
        }
        if activate_dwo {
            active_plane = if is_trunnion_ab {
                ActiveGcodePlane::from_dwo(cur_a, 0.0, cur_b)
            } else {
                ActiveGcodePlane::from_dwo(cur_a, cur_b, cur_c)
            };
            motion_mode = 0;
            continue;
        }
        if cancel_twp {
            active_plane = ActiveGcodePlane::identity();
            motion_mode = 0;
            continue;
        }

        if !in_mill_mode || skip_line || rtcp_active || (x_w.is_none() && y_w.is_none() && z_w.is_none()) {
            continue;
        }

        let next_x = match x_w {
            Some(v) => if abs_mode { v } else { cur_x + v },
            None => cur_x,
        };
        let next_y = match y_w {
            Some(v) => if abs_mode { v } else { cur_y + v },
            None => cur_y,
        };
        let next_z = match z_w {
            Some(v) => if abs_mode { v } else { cur_z + v },
            None => cur_z,
        };

        let has_rotary_move = a_w.is_some() || b_w.is_some() || c_w.is_some();
        let is_cut = !mcall_active && !has_rotary_move && matches!(motion_mode, 1..=3);

        if is_cut && step_index > 0 {
            if let Some(step) = exp_setup.steps.iter().find(|s| s.index == step_index) {
                let tool_ops: Vec<&ExpandedOp> = step
                    .ops
                    .iter()
                    .filter(|op| match cur_tool.as_deref() {
                        Some(ct) => op.fields.get("tool").and_then(EvalVal::as_str) == Some(ct),
                        None => true,
                    })
                    .collect();

                let mid_g = active_plane.to_global(
                    0.5 * (cur_x + next_x),
                    0.5 * (cur_y + next_y),
                    0.5 * (cur_z + next_z),
                );
                let ops = select_plane_ops(&tool_ops, &active_plane, mid_g);

                let all_inside = !ops.is_empty()
                    && ops
                        .iter()
                        .all(|o| matches!(o.kind.as_str(), "pocket" | "rest_pocket" | "profile_inside"));
                let all_outside = !ops.is_empty() && ops.iter().all(|o| o.kind == "profile_outside");
                // Multi-tool multi-boss steps can combine `pocket`/`rest_pocket` (synthetic stock boundary +
                // boss islands) with `profile_outside` wall finish passes on those same bosses using the same tool.
                let mixed_multi_boss = !all_inside
                    && !all_outside
                    && !ops.is_empty()
                    && ops.iter().all(|o| {
                        o.kind == "profile_outside"
                            || (matches!(o.kind.as_str(), "pocket" | "rest_pocket")
                                && o.fields.get("islands").is_some()
                                && o.fields
                                    .get("boundary")
                                    .and_then(EvalVal::as_str)
                                    .is_some_and(|b| b.starts_with("__mc_stock_")))
                    });

                if all_inside || all_outside || mixed_multi_boss {
                    let any_controller_crc = ops.iter().any(|o| {
                        let empty_tf = HashMap::new();
                        let tf = o
                            .fields
                            .get("tool")
                            .and_then(EvalVal::as_str)
                            .and_then(|n| prog.tools.get(n))
                            .unwrap_or(&empty_tf);
                        crate::validator::resolve_mill_comp_mode(o, tf)
                            == crate::validator::MillCompMode::Controller
                    });
                    if any_controller_crc {
                        cur_x = next_x;
                        cur_y = next_y;
                        cur_z = next_z;
                        continue;
                    }
                    let tool_r = cur_tool
                        .as_deref()
                        .or_else(|| ops[0].fields.get("tool").and_then(EvalVal::as_str))
                        .and_then(|n| prog.tools.get(n))
                        .and_then(|tf| q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter]))
                        .map(|d| d * 0.5)
                        .unwrap_or(0.0);

                    if tool_r > 1e-6 {
                        let (op_orig, op_basis) = op_plane_frame(ops[0].work_plane.as_ref());
                        let from_g = active_plane.to_global(cur_x, cur_y, cur_z);
                        let to_g = active_plane.to_global(next_x, next_y, next_z);
                        let from_l = project_global_to_plane(from_g, op_orig, op_basis);
                        let to_l = project_global_to_plane(to_g, op_orig, op_basis);

                        let xy_dist = (to_l.0 - from_l.0).hypot(to_l.1 - from_l.1);
                        let pure_up_retract = xy_dist < 1e-3 && to_l.2 > from_l.2 + 1e-4;

                        if !pure_up_retract {
                            let kind = match motion_mode {
                                2 => "arc_cw",
                                3 => "arc_ccw",
                                _ => "linear",
                            };
                            let (eff_i, eff_j) = if matches!(motion_mode, 2 | 3)
                                && i_w.is_none()
                                && j_w.is_none()
                            {
                                if let Some(rv) = r_w {
                                    match arc_ij_from_radius((cur_x, cur_y), (next_x, next_y), motion_mode == 3, rv) {
                                        Some((ii, jj)) => (Some(ii), Some(jj)),
                                        None => (i_w, j_w),
                                    }
                                } else {
                                    (i_w, j_w)
                                }
                            } else {
                                (i_w, j_w)
                            };
                            let (loc_i, loc_j) = if matches!(motion_mode, 2 | 3)
                                && (eff_i.is_some() || eff_j.is_some())
                            {
                                let ctr_g = active_plane.to_global(
                                    cur_x + eff_i.unwrap_or(0.0),
                                    cur_y + eff_j.unwrap_or(0.0),
                                    cur_z,
                                );
                                let ctr_l = project_global_to_plane(ctr_g, op_orig, op_basis);
                                (Some(ctr_l.0 - from_l.0), Some(ctr_l.1 - from_l.1))
                            } else {
                                (None, None)
                            };

                            let samples = sample_mill_move_2d(from_l, to_l, kind, loc_i, loc_j);

                            let min_leave_wall = ops
                                .iter()
                                .map(|o| q_val(o.fields.get("leave_wall"), &[Dimension::Length]).unwrap_or(0.0))
                                .fold(f64::INFINITY, f64::min);
                            let min_z_allowed = ops
                                .iter()
                                .map(|o| {
                                    let zt = q_val(o.fields.get("z_top"), &[Dimension::Length]).unwrap_or(0.0) + o.transform.dz;
                                    let zb = q_val(o.fields.get("z_bottom"), &[Dimension::Length])
                                        .map(|z| z + o.transform.dz)
                                        .or_else(|| {
                                            q_val(o.fields.get("depth"), &[Dimension::Length])
                                                .map(|d| zt - d.abs())
                                        })
                                        .unwrap_or(zt - 5.0);
                                    let lf = q_val(o.fields.get("leave_floor"), &[Dimension::Length]).unwrap_or(0.0);
                                    zb + lf
                                })
                                .fold(f64::INFINITY, f64::min);
                            let max_z_top = ops
                                .iter()
                                .map(|o| q_val(o.fields.get("z_top"), &[Dimension::Length]).unwrap_or(0.0) + o.transform.dz)
                                .fold(f64::NEG_INFINITY, f64::max);

                            let op_kind_str = ops[0].kind.clone();
                            let src_line = ops[0].span.line;
                            let tool_fields_opt = cur_tool
                                .as_deref()
                                .or_else(|| ops[0].fields.get("tool").and_then(EvalVal::as_str))
                                .and_then(|n| prog.tools.get(n));
                            let uses_controller_crc = tool_fields_opt.is_some_and(|tf| {
                                ops.iter().any(|o| {
                                    crate::validator::resolve_mill_comp_mode(o, tf)
                                        == crate::validator::MillCompMode::Controller
                                })
                            });
                            let ball_shift = tool_fields_opt
                                .filter(|tf| {
                                    crate::validator::resolve_length_ref(tf)
                                        == crate::validator::MillLengthRef::BallCenter
                                })
                                .map(|tf| {
                                    let tt = tf.get("type").and_then(EvalVal::as_str).unwrap_or("");
                                    if tt == "ball_end_mill" {
                                        tool_r
                                    } else if tt == "bull_nose_end_mill" {
                                        q_val(tf.get("tip_rad"), &[Dimension::Length]).unwrap_or(0.0)
                                    } else {
                                        0.0
                                    }
                                })
                                .unwrap_or(0.0);
                            let req_clear = if uses_controller_crc {
                                min_leave_wall
                            } else {
                                tool_r + min_leave_wall
                            };

                            let mut record = |rule: &'static str, depth: f64, sx: f64, sy: f64, sz: f64, msg: String, hint: String| {
                                if depth <= GOUGE_TOL_MM {
                                    return;
                                }
                                let k = (step_index, op_kind_str.clone(), rule);
                                if worst_map.get(&k).is_none_or(|c| depth > c.depth_mm) {
                                    let gpos = local_to_global((sx, sy, sz), op_orig, op_basis);
                                    worst_map.insert(
                                        k,
                                        WorstGouge {
                                            depth_mm: depth,
                                            rule,
                                            message: msg,
                                            hint,
                                            setup_index: setup_idx,
                                            source_line: src_line,
                                            gcode_line,
                                            program_key: program_key.into(),
                                            position_xyz: [
                                                (gpos[0] * 1000.0).round() / 1000.0,
                                                (gpos[1] * 1000.0).round() / 1000.0,
                                                (gpos[2] * 1000.0).round() / 1000.0,
                                            ],
                                        },
                                    );
                                }
                            };

                            for &(sx, sy, raw_sz) in &samples {
                                let sz = raw_sz - ball_shift;
                                if sz >= max_z_top - 0.01 {
                                    continue;
                                }
                                if sz < min_z_allowed - GOUGE_TOL_MM {
                                    let gouge = min_z_allowed - sz;
                                    record(
                                        "part_gouge_floor",
                                        gouge,
                                        sx,
                                        sy,
                                        sz,
                                        format!(
                                            "Part gouge (G-code L{}): cut {:.3}mm below declared floor (Z{:.3} < min Z{:.3}) at ({:.2}, {:.2}).",
                                            gcode_line, gouge, sz, min_z_allowed, sx, sy
                                        ),
                                        "Verify Z depth in G-code against declared z_bottom and leave_floor.".into(),
                                    );
                                }

                                if all_inside {
                                    let best_op = ops
                                        .iter()
                                        .copied()
                                        .max_by(|a, b| {
                                            let get_sd = |o: &ExpandedOp| {
                                                let fname = if o.kind == "profile_inside" { "contour" } else { "boundary" };
                                                o.fields
                                                    .get(fname)
                                                    .and_then(EvalVal::as_str)
                                                    .and_then(|n| prog.contours.get(n))
                                                    .and_then(|c| inside_contour_wall_signed_dist(prog, setup_idx, o, (sx, sy), c, tool_r))
                                                    .unwrap_or(f64::NEG_INFINITY)
                                            };
                                            get_sd(a).total_cmp(&get_sd(b))
                                        });
                                    if let Some(op) = best_op {
                                        let fname = if op.kind == "profile_inside" { "contour" } else { "boundary" };
                                        if let Some(bname) = op.fields.get(fname).and_then(EvalVal::as_str) {
                                            if let Some(bcont) = prog.contours.get(bname) {
                                                let sd_opt = inside_contour_wall_signed_dist(prog, setup_idx, op, (sx, sy), bcont, tool_r);
                                                if let Some(sd) = sd_opt {
                                                    let gouge = req_clear - sd;
                                                    if gouge > GOUGE_TOL_MM {
                                                        let rule = if op.kind == "profile_inside" {
                                                            "part_gouge_profile_inside"
                                                        } else {
                                                            "part_gouge_pocket_wall"
                                                        };
                                                        record(
                                                            rule,
                                                            gouge,
                                                            sx,
                                                            sy,
                                                            sz,
                                                            format!(
                                                                "Part gouge (G-code L{}): encroached {:.3}mm past '{}' wall at ({:.2}, {:.2}, Z{:.2}).",
                                                                gcode_line, gouge, bname, sx, sy, sz
                                                            ),
                                                            format!("Keep cutter center >= {:.2}mm inside '{}'.", req_clear, bname),
                                                        );
                                                    }
                                                }
                                            }
                                        }
                                        if let Some(EvalVal::List(isl_list)) = op.fields.get("islands") {
                                            for item in isl_list {
                                                if let Some(iname) = item.as_str() {
                                                    if let Some(icont) = prog.contours.get(iname) {
                                                        if let Some(sd) = signed_dist_contour((sx, sy), icont, &op.transform) {
                                                            let gouge = sd + req_clear;
                                                            if gouge > GOUGE_TOL_MM {
                                                                record(
                                                                    "part_gouge_island",
                                                                    gouge,
                                                                    sx,
                                                                    sy,
                                                                    sz,
                                                                    format!(
                                                                        "Part gouge (G-code L{}): cut {:.3}mm into island '{}' at ({:.2}, {:.2}, Z{:.2}).",
                                                                        gcode_line, gouge, iname, sx, sy, sz
                                                                    ),
                                                                    format!("Keep cutter center >= {:.2}mm outside island '{}'.", req_clear, iname),
                                                                );
                                                            }
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                    }
                                } else if all_outside || mixed_multi_boss {
                                    for op in &ops {
                                        if op.kind == "profile_outside" {
                                            if let Some(cname) = op.fields.get("contour").and_then(EvalVal::as_str) {
                                                if let Some(ccont) = prog.contours.get(cname) {
                                                    if let Some(sd) = signed_dist_contour((sx, sy), ccont, &op.transform) {
                                                        let gouge = sd + req_clear;
                                                        if gouge > GOUGE_TOL_MM {
                                                            record(
                                                                "part_gouge_profile_outside",
                                                                gouge,
                                                                sx,
                                                                sy,
                                                                sz,
                                                                format!(
                                                                    "Part gouge (G-code L{}): cut {:.3}mm into outer contour '{}' at ({:.2}, {:.2}, Z{:.2}).",
                                                                    gcode_line, gouge, cname, sx, sy, sz
                                                                ),
                                                                format!("Keep cutter center >= {:.2}mm outside contour '{}'.", req_clear, cname),
                                                            );
                                                        }
                                                    }
                                                }
                                            }
                                        } else if let Some(EvalVal::List(isl_list)) = op.fields.get("islands") {
                                            for item in isl_list {
                                                if let Some(iname) = item.as_str() {
                                                    if let Some(icont) = prog.contours.get(iname) {
                                                        if let Some(sd) = signed_dist_contour((sx, sy), icont, &op.transform) {
                                                            let gouge = sd + req_clear;
                                                            if gouge > GOUGE_TOL_MM {
                                                                record(
                                                                    "part_gouge_island",
                                                                    gouge,
                                                                    sx,
                                                                    sy,
                                                                    sz,
                                                                    format!(
                                                                        "Part gouge (G-code L{}): cut {:.3}mm into sibling boss '{}' at ({:.2}, {:.2}, Z{:.2}).",
                                                                        gcode_line, gouge, iname, sx, sy, sz
                                                                    ),
                                                                    format!("Keep cutter center >= {:.2}mm outside boss '{}'.", req_clear, iname),
                                                                );
                                                            }
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        cur_x = next_x;
        cur_y = next_y;
        cur_z = next_z;
    }
}

#[allow(clippy::too_many_arguments)]
fn replay_lathe_gcode_gouges(
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
    setup_idx: usize,
    tool_lookup: &HashMap<usize, String>,
    prof_polys: &HashMap<&str, Vec<lathe_path::P>>,
    prof_rz: &HashMap<&str, Vec<(f64, f64)>>,
    program_key: &str,
    nc_text: &str,
    is_mill_turn: bool,
    worst_map: &mut BTreeMap<(usize, String, &'static str), WorstGouge>,
) {
    let mut cur_setup_idx: Option<usize> = None;
    let mut step_index: usize = 0;
    let mut cur_tool: Option<String> = None;
    let mut motion_mode: i32 = 0;
    let mut diameter_mode = true;
    let mut mcall_active = false;
    let mut in_turn_mode = true;
    let mut in_sub_spindle = false;
    let mut cur_r = 50.0f64;
    let mut cur_z = 20.0f64;
    let mut replay_keys: HashSet<(usize, String, &'static str)> = HashSet::new();

    for (line_idx, raw_line) in nc_text.lines().enumerate() {
        let gcode_line = line_idx + 1;
        if let Some(su) = parse_setup_comment_line(raw_line) {
            cur_setup_idx = Some(su);
            step_index = 0;
            continue;
        }
        if cur_setup_idx.is_some_and(|su| su != setup_idx) {
            continue;
        }
        if let Some(st) = parse_step_comment(raw_line) {
            step_index = st;
        }
        let parsed = parse_gouge_line(raw_line);
        if parsed.is_empty() {
            continue;
        }

        // Siemens diameter/radius programming mode
        if parsed.has_siemens_keyword("DIAMON") {
            diameter_mode = true;
        }
        if parsed.has_siemens_keyword("DIAMOF") {
            diameter_mode = false;
        }

        let has_supa = parsed.has_siemens_keyword("SUPA");
        let has_mcall = parsed.has_siemens_keyword("MCALL");
        let mut skip_line =
            has_supa || parsed.has_siemens_keyword("TRAFOOF") || parsed.has_okuma_call;

        // Siemens MCALL / CYCLE81–CYCLE89 (centerline tapping/drilling) / CYCLE832 / CYCLE99 / CYCLE951 / CYCLE952
        if parsed.cycle_calls.iter().any(|c| is_siemens_drilling_cycle(c)) {
            if has_mcall {
                mcall_active = true;
                motion_mode = 84;
            }
            skip_line = true;
        } else if !parsed.cycle_calls.is_empty() {
            skip_line = true;
        } else if has_mcall {
            mcall_active = false;
            motion_mode = 80;
            skip_line = true;
        }

        for &(major, minor) in &parsed.g_sub_codes {
            if matches!((major, minor), (5, 1) | (33, 1) | (53, 1) | (68, 2) | (84, 2)) {
                skip_line = true;
            }
        }

        if in_turn_mode {
            if let Some(ref tname) = parsed.named_tool {
                if let Some(resolved) = resolve_named_tool(prog, tool_lookup, tname) {
                    cur_tool = Some(resolved);
                }
            }
        }

        let mut x_w: Option<f64> = None;
        let mut z_w: Option<f64> = None;
        let mut r_w: Option<f64> = parsed.cr;

        for &(letter, val) in &parsed.words {
            match letter {
                'G' => {
                    let g = val.round() as i32;
                    match g {
                        0 | 1 | 2 | 3 => motion_mode = g,
                        // Single-pass threading (ISO G32 / Siemens G33)
                        32 | 33 => {
                            motion_mode = g;
                            skip_line = true;
                        }
                        // Centerline lathe tapping/drilling canned cycles (G80..G89)
                        80 => {
                            motion_mode = 80;
                            skip_line = true;
                        }
                        81..=89 => {
                            motion_mode = g;
                            skip_line = true;
                        }
                        // Sub-spindle / main-spindle work offset & spindle select on mill-turn
                        54 if is_mill_turn => {
                            in_sub_spindle = false;
                        }
                        55..=59 if is_mill_turn => {
                            in_sub_spindle = true;
                        }
                        140 => {
                            if is_mill_turn {
                                in_sub_spindle = false;
                            }
                            skip_line = true;
                        }
                        141 => {
                            if is_mill_turn {
                                in_sub_spindle = true;
                            }
                            skip_line = true;
                        }
                        // Non-contour/cycle/home/smoothing blocks (includes Haas 1-line G74,
                        // G53 home, G69, G187/G234/G254/G255, Siemens G71 metric / G75 home,
                        // Okuma G71 threading / G169/G170, Fanuc G70..G76/G92, G65/G31/G22 probing/skip)
                        4 | 5 | 22 | 28 | 30 | 31 | 50 | 53 | 65 | 69 | 70..=76 | 92 | 169 | 170
                        | 187 | 234 | 254 | 255 => {
                            skip_line = true;
                        }
                        _ => {}
                    }
                }
                'M' if is_mill_turn => match val.round() as i32 {
                    200 | 110 => {
                        in_turn_mode = false;
                        motion_mode = 0;
                        skip_line = true;
                    }
                    202 | 109 => {
                        in_turn_mode = true;
                        motion_mode = 0;
                        skip_line = true;
                    }
                    303 | 304 => {
                        in_sub_spindle = true;
                    }
                    _ => {}
                },
                'T' => {
                    if in_turn_mode {
                        let raw_t = val.round().max(0.0) as usize;
                        let station = decode_lathe_tool_station(raw_t);
                        if let Some(name) = tool_lookup.get(&station) {
                            cur_tool = Some(name.clone());
                        }
                    }
                }
                'X' => x_w = Some(val),
                'Z' => z_w = Some(val),
                'R' => r_w = Some(val),
                _ => {}
            }
        }

        if !in_turn_mode || skip_line || (x_w.is_none() && z_w.is_none()) {
            continue;
        }

        let next_r = x_w
            .map(|x| if diameter_mode { x * 0.5 } else { x })
            .unwrap_or(cur_r);
        let next_z = z_w.unwrap_or(cur_z);

        let is_cut = !mcall_active && matches!(motion_mode, 1 | 2 | 3);
        if is_cut && step_index > 0 {
            if let Some(step) = exp_setup.steps.iter().find(|s| s.index == step_index) {
                let ops: Vec<&ExpandedOp> = step
                    .ops
                    .iter()
                    .filter(|op| match cur_tool.as_deref() {
                        Some(ct) => op.fields.get("tool").and_then(EvalVal::as_str) == Some(ct),
                        None => true,
                    })
                    .collect();

                let all_bore = !ops.is_empty()
                    && ops.iter().all(|o| matches!(o.kind.as_str(), "bore_rough" | "bore_finish"));
                let all_turn = !ops.is_empty()
                    && ops.iter().all(|o| matches!(o.kind.as_str(), "turn_rough" | "turn_finish"));

                if all_bore || all_turn {
                    let op = ops[0];
                    if let Some(pname) = op.fields.get("profile").and_then(EvalVal::as_str) {
                        if let Some(poly) = prof_polys.get(pname) {
                            if let Some((z_lo, z_hi)) = profile_bounds_z(poly) {
                                let kind = match motion_mode {
                                    2 => "arc_cw",
                                    3 => "arc_ccw",
                                    _ => "linear",
                                };
                                let samples = sample_lathe_zr_move((cur_z, cur_r), (next_z, next_r), kind, r_w);
                                let op_kind_str = op.kind.clone();
                                let src_line = op.span.line;

                                let mut record = |rule: &'static str, depth: f64, sz: f64, sr: f64, msg: String, hint: String| {
                                    if depth <= GOUGE_TOL_MM {
                                        return;
                                    }
                                    let wk = (step_index, op_kind_str.clone(), rule);
                                    let seen_by_replay = replay_keys.contains(&wk);
                                    let should_replace = match worst_map.get(&wk) {
                                        None => true,
                                        Some(c) if !seen_by_replay => depth >= c.depth_mm - 0.05,
                                        Some(c) => depth > c.depth_mm,
                                    };
                                    if should_replace {
                                        replay_keys.insert(wk.clone());
                                        worst_map.insert(
                                            wk,
                                            WorstGouge {
                                                depth_mm: depth,
                                                rule,
                                                message: msg,
                                                hint,
                                                setup_index: setup_idx,
                                                source_line: src_line,
                                                gcode_line,
                                                program_key: program_key.into(),
                                                position_xyz: [
                                                    (sr * 1000.0).round() / 1000.0,
                                                    0.0,
                                                    (sz * 1000.0).round() / 1000.0,
                                                ],
                                            },
                                        );
                                    }
                                };

                                let poly_rz = prof_rz.get(pname).map(Vec::as_slice);
                                let headstock = if is_mill_turn && in_sub_spindle {
                                    HeadstockSide::Right
                                } else {
                                    HeadstockSide::Left
                                };

                                if all_bore {
                                    let has_finish = ops.iter().any(|o| o.kind == "bore_finish");
                                    let tool_fields = cur_tool.as_deref().and_then(|n| prog.tools.get(n));
                                    let empty_tf = HashMap::new();
                                    let is_controller_tnrc = ops.iter().any(|o| {
                                        o.kind == "bore_finish"
                                            && crate::validator::resolve_lathe_comp_mode(
                                                o,
                                                tool_fields.unwrap_or(&empty_tf),
                                            ) == crate::validator::LatheCompMode::Controller
                                    });
                                    let hand_non_right = tool_fields
                                        .and_then(|t| t.get("hand"))
                                        .and_then(EvalVal::as_str)
                                        .and_then(|h| TurningHand::parse(h).ok())
                                        .is_some_and(|h| h != TurningHand::Right);
                                    let is_nose_centre = !is_controller_tnrc
                                        && tool_fields
                                            .and_then(|t| t.get("reference_point"))
                                            .and_then(EvalVal::as_str)
                                            == Some("nose_centre");
                                    let id_comp_active = !is_controller_tnrc
                                        && has_finish
                                        && (hand_non_right
                                            || tool_fields.is_some_and(|t| {
                                                t.get("nose_comp").and_then(EvalVal::as_bool).unwrap_or(false)
                                                    || is_nose_centre
                                                    || t.get("tip_direction").and_then(EvalVal::as_qty).is_some()
                                            }));
                                    let nose_r = if id_comp_active {
                                        tool_fields
                                            .and_then(|t| q_val(t.get("nose_rad"), &[Dimension::Length]))
                                            .unwrap_or(0.0)
                                            .max(0.0)
                                    } else {
                                        0.0
                                    };
                                    let env = build_gouge_turning_envelope(tool_fields, true, nose_r, &prog.machine);
                                    for &(sz, sr) in &samples {
                                        let (tip_r, tip_z, cr_raw, cz) = resolve_turning_tip_and_center(
                                            sr, sz, "id", &env, is_nose_centre, headstock,
                                        );
                                        if sz >= z_lo + 0.05 && sz <= z_hi - 0.05 {
                                            if nose_r > 1e-4 {
                                                let cr = cr_raw.max(0.0);
                                                if let Some(env_r) = profile_radius_window(poly, cz, 0.08, true) {
                                                    if cr > env_r {
                                                        let d = min_dist_to_zr_poly((cz, cr), poly);
                                                        let gouge = nose_r + d;
                                                        if gouge > GOUGE_TOL_MM {
                                                            record(
                                                                "part_gouge_id_bore",
                                                                gouge,
                                                                sz,
                                                                sr,
                                                                format!(
                                                                    "Part gouge (G-code L{}): bored Ø{:.2}mm outside ID profile '{}' at Z{:.2}.",
                                                                    gcode_line, sr * 2.0, pname, sz
                                                                ),
                                                                format!("Stop boring passes cleanly where ID profile '{}' narrows.", pname),
                                                            );
                                                        }
                                                    }
                                                }
                                            } else if let Some(max_r) = profile_radius_window(poly, sz, 0.06, true) {
                                                let gouge = sr - max_r;
                                                if gouge > GOUGE_TOL_MM {
                                                    record(
                                                        "part_gouge_id_bore",
                                                        gouge,
                                                        sz,
                                                        sr,
                                                        format!(
                                                            "Part gouge (G-code L{}): bored Ø{:.2}mm into narrower ID profile '{}' (max Ø{:.2}mm) at Z{:.2}.",
                                                            gcode_line, sr * 2.0, pname, max_r * 2.0, sz
                                                        ),
                                                        format!("Stop boring passes cleanly where ID profile '{}' narrows.", pname),
                                                    );
                                                }
                                            }
                                        }
                                        if sz >= z_lo - 2.0 * nose_r - 0.1 && sz <= z_hi + 2.0 * nose_r + 0.1 {
                                            if let Some(rz) = poly_rz {
                                                if let Some(w_depth) = check_insert_wedge_gouge_at_pose(
                                                    tip_r, tip_z, "id", &env, rz, headstock,
                                                ) {
                                                    if w_depth > GOUGE_TOL_MM {
                                                        record(
                                                            "part_gouge_id_bore",
                                                            w_depth,
                                                            sz,
                                                            sr,
                                                            format!(
                                                                "Part gouge (G-code L{}): boring insert wedge ({}, {:.1}deg trailing clearance) gouged {:.3}mm radially into ID profile '{}' at Z{:.2} Ø{:.2}mm.",
                                                                gcode_line, env.insert.code, env.trailing_clearance_deg, w_depth, pname, sz, sr * 2.0
                                                            ),
                                                            format!("Use an insert/boring bar with sufficient clearance or groove this ID undercut on '{}'.", pname),
                                                        );
                                                    }
                                                }
                                            }
                                        }
                                    }
                                } else if all_turn {
                                    let has_finish = ops.iter().any(|o| o.kind == "turn_finish");
                                    let tool_fields = cur_tool.as_deref().and_then(|n| prog.tools.get(n));
                                    let empty_tf = HashMap::new();
                                    let is_controller_tnrc = ops.iter().any(|o| {
                                        o.kind == "turn_finish"
                                            && crate::validator::resolve_lathe_comp_mode(
                                                o,
                                                tool_fields.unwrap_or(&empty_tf),
                                            ) == crate::validator::LatheCompMode::Controller
                                    });
                                    let is_nose_centre = !is_controller_tnrc
                                        && tool_fields
                                            .and_then(|t| t.get("reference_point"))
                                            .and_then(EvalVal::as_str)
                                            == Some("nose_centre");
                                    let raw_nose_r = if is_controller_tnrc {
                                        0.0
                                    } else {
                                        tool_fields
                                            .and_then(|t| q_val(t.get("nose_rad"), &[Dimension::Length]))
                                            .unwrap_or(0.0)
                                            .max(0.0)
                                    };
                                    let env = build_gouge_turning_envelope(tool_fields, false, raw_nose_r, &prog.machine);
                                    let rule_name = if has_finish {
                                        "part_gouge_od_finish"
                                    } else {
                                        "part_gouge_od_turn"
                                    };
                                    for &(sz, sr) in &samples {
                                        let (tip_r, tip_z, cr, cz) = resolve_turning_tip_and_center(
                                            sr, sz, "od", &env, is_nose_centre, headstock,
                                        );
                                        if sz >= z_lo + 0.05 && sz <= z_hi - 0.05 {
                                            if has_finish && raw_nose_r > 1e-4 {
                                                if let Some(env_r) = profile_radius_window(poly, cz, 0.08, false) {
                                                    if cr < env_r {
                                                        let d = min_dist_to_zr_poly((cz, cr), poly);
                                                        let gouge = raw_nose_r + d;
                                                        if gouge > GOUGE_TOL_MM {
                                                            record(
                                                                "part_gouge_od_finish",
                                                                gouge,
                                                                sz,
                                                                sr,
                                                                format!(
                                                                    "Part gouge (G-code L{}): finish turning insert crossed {:.3}mm inside OD profile '{}' at Z{:.2} Ø{:.2}mm.",
                                                                    gcode_line, gouge, pname, sz, sr * 2.0
                                                                ),
                                                                format!("Verify finish turning path against OD profile '{}'.", pname),
                                                            );
                                                        }
                                                    }
                                                }
                                            } else if let Some(min_r) = profile_radius_window(poly, sz, 0.06, false) {
                                                let gouge = min_r - sr;
                                                if gouge > GOUGE_TOL_MM {
                                                    record(
                                                        rule_name,
                                                        gouge,
                                                        sz,
                                                        sr,
                                                        format!(
                                                            "Part gouge (G-code L{}): cut Ø{:.2}mm inside finished OD profile '{}' (min Ø{:.2}mm) at Z{:.2}.",
                                                            gcode_line, sr * 2.0, pname, min_r * 2.0, sz
                                                        ),
                                                        format!("Keep turning passes outside finished OD profile '{}'.", pname),
                                                    );
                                                }
                                            }
                                        }
                                        if sz >= z_lo - 2.0 * raw_nose_r - 0.1 && sz <= z_hi + 2.0 * raw_nose_r + 0.1 {
                                            if let Some(rz) = poly_rz {
                                                if let Some(w_depth) = check_insert_wedge_gouge_at_pose(
                                                    tip_r, tip_z, "od", &env, rz, headstock,
                                                ) {
                                                    if w_depth > GOUGE_TOL_MM {
                                                        record(
                                                            rule_name,
                                                            w_depth,
                                                            sz,
                                                            sr,
                                                            format!(
                                                                "Part gouge (G-code L{}): {} insert wedge ({}, {:.1}deg trailing clearance) gouged {:.3}mm radially into OD profile '{}' at Z{:.2} Ø{:.2}mm.",
                                                                gcode_line,
                                                                if has_finish { "finish turning" } else { "rough turning" },
                                                                env.insert.code,
                                                                env.trailing_clearance_deg,
                                                                w_depth,
                                                                pname,
                                                                sz,
                                                                sr * 2.0
                                                            ),
                                                            format!("Use a profiling/grooving insert with sufficient trailing clearance or split into right/left passes on '{}'.", pname),
                                                        );
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        cur_r = next_r;
        cur_z = next_z;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_siemens_haas_and_syntec_dialect_lines_cleanly() {
        // Siemens program header must be ignored completely (no accidental S1/X10 words)
        let hdr = parse_gouge_line("%_N_BRACKET_X10_S1_MPF");
        assert!(hdr.is_empty());

        // Siemens semicolon comment & step comment
        assert_eq!(parse_step_comment("; STEP 2: ROUGH POCKET"), Some(2));
        assert_eq!(parse_step_comment(";STEP 3: FINISH OD"), Some(3));
        assert_eq!(parse_step_comment("(STEP 4: TAP HOLES)"), Some(4));
        assert!(parse_gouge_line("; G01 X100. Z-50.").is_empty());

        // Siemens SUPA, DIAMON/DIAMOF, LIMS=, CR=, T="name", MCALL CYCLE81..84, CYCLE832
        let supa = parse_gouge_line("SUPA G00 Z0. D0 ; HOME");
        assert!(supa.has_siemens_keyword("SUPA"));
        assert!(supa.words.contains(&('Z', 0.0)));

        let diam = parse_gouge_line("G18 G40 G90 G71 G95 DIAMON");
        assert!(diam.has_siemens_keyword("DIAMON"));

        let lims = parse_gouge_line("G96 S200 M3 LIMS=3000");
        assert_eq!(lims.lims, Some(3000.0));

        let cr = parse_gouge_line("G02 X30. Z-15. CR=2.5 F0.12");
        assert_eq!(cr.cr, Some(2.5));
        assert!(cr.words.contains(&('X', 30.0)));
        assert!(cr.words.contains(&('Z', -15.0)));

        let named_t = parse_gouge_line("T=\"EM10_X5\" M6 ; MUST NOT PARSE M10 OR X5");
        assert_eq!(named_t.named_tool.as_deref(), Some("EM10_X5"));
        assert_eq!(named_t.words, vec![('M', 6.0)]);

        let mcall_c84 = parse_gouge_line(
            "MCALL CYCLE84(50., 0., 2., -20., , 0., 3, , 1.25, 0., 600., 1200.) ; TAP",
        );
        assert!(mcall_c84.has_siemens_keyword("MCALL"));
        assert_eq!(mcall_c84.cycle_calls, vec!["CYCLE84".to_string()]);
        assert!(mcall_c84.words.is_empty());

        let mcall_off = parse_gouge_line("MCALL");
        assert!(mcall_off.has_siemens_keyword("MCALL"));
        assert!(mcall_off.cycle_calls.is_empty());

        let c832 = parse_gouge_line("CYCLE832(0.01, _FINISH, 1)");
        assert_eq!(c832.cycle_calls, vec!["CYCLE832".to_string()]);
        assert!(c832.words.is_empty());

        // Syntec G05.1 Q1 E0.02 fractional G-code
        let syntec = parse_gouge_line("G05.1 Q1 E0.02 (SYNTEC HSHP ON)");
        assert_eq!(syntec.g_sub_codes, vec![(5, 1)]);
        assert!(syntec.words.contains(&('Q', 1.0)));
        assert!(syntec.words.contains(&('E', 0.02)));

        // Mitsubishi comma words must not overwrite primary R
        let m80 = parse_gouge_line("G99 G84 X10. Y20. Z-15. R2. F1000. ,R1 S800 ,S800");
        assert!(m80.words.contains(&('R', 2.0)));
        assert!(!m80.words.contains(&('R', 1.0)));

        // Lathe tool station decoding: Siemens 1-digit, Fanuc/Haas 4-digit, Okuma 6-digit
        assert_eq!(decode_lathe_tool_station(1), 1);
        assert_eq!(decode_lathe_tool_station(101), 1);
        assert_eq!(decode_lathe_tool_station(1204), 12);
        assert_eq!(decode_lathe_tool_station(10201), 2);
        assert_eq!(decode_lathe_tool_station(10101), 1);
        assert_eq!(decode_lathe_tool_station(404), 4);
        assert_eq!(decode_lathe_tool_station(121212), 12);

        // Okuma OSP `.min` header, alphanumeric O-label, CALL OO88, G15/G56/G131/G284/G140
        assert!(parse_gouge_line("$DRIVE_SHAFT.MIN%").is_empty());
        assert!(parse_gouge_line("OPART1 (OKUMA ALPHA LABEL)").is_empty());
        let oo88 = parse_gouge_line("CALL OO88 PX=10. PY=20. PZ=-5. PH=1 PA=90. PB=0. PC=0.");
        assert!(oo88.has_okuma_call);
        assert!(oo88.words.is_empty());

        let g15_rapid = parse_gouge_line("G00 G90 G15 H1 X25. Y-10. S8000 M03");
        assert!(g15_rapid.words.contains(&('G', 15.0)));
        assert!(g15_rapid.words.contains(&('X', 25.0)));
        assert!(g15_rapid.words.contains(&('Y', -10.0)));

        let g284 = parse_gouge_line("G284 X25. Y25. Z-20. R3. F1000. M53");
        assert!(g284.words.contains(&('G', 284.0)));

        // Brother Speedio M06 T01, G77 rigid tap, M298/M299, G100 concurrent ATC
        let b_atc = parse_gouge_line("M06 T02 (BROTHER ATC)");
        assert!(b_atc.words.contains(&('M', 6.0)));
        assert!(b_atc.words.contains(&('T', 2.0)));
        let b_g77 = parse_gouge_line("G99 G77 X10. Y20. Z-15. R2. I1.25 Q5.");
        assert!(b_g77.words.contains(&('G', 77.0)));
        assert!(b_g77.words.contains(&('I', 1.25)));
        let b_g100 = parse_gouge_line("G100 T02 X100. Y50. G43 H02 Z50. S12000 M03");
        assert!(b_g100.words.contains(&('G', 100.0)));
        assert!(b_g100.words.contains(&('T', 2.0)));
        assert!(b_g100.words.contains(&('X', 100.0)));
    }

    #[test]
    fn arc_ij_from_radius_computes_exact_quarter_circle_centers() {
        let (i_ccw, j_ccw) = arc_ij_from_radius((1.0, 0.0), (0.0, 1.0), true, 1.0).unwrap();
        assert!((i_ccw - (-1.0)).abs() < 1e-9);
        assert!(j_ccw.abs() < 1e-9);

        let (i_cw, j_cw) = arc_ij_from_radius((0.0, 1.0), (1.0, 0.0), false, 1.0).unwrap();
        assert!(i_cw.abs() < 1e-9);
        assert!((j_cw - (-1.0)).abs() < 1e-9);
    }

    #[test]
    fn issue70_sampled_surface_reports_unchecked_explicit_toolpath_warning() {
        let src = r#"
clearnc v1
program "ISSUE70_UNCHECKED_EXPLICIT" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 32mm, center_cutting: true, comp_mode: cam, material: coated_carbide }
}
contour outer { rect center: (0mm, 0mm), size: (80mm, 60mm), corner_rad: 10mm }
setup "Op 1 - Explicit" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }
  step "Explicit sampled_surface pass" {
    sampled_surface {
      tool: em_10
      z_top: 0mm
      z_bottom: -4mm
      speed: 6000 rpm
      feed: 800 mm/min
      coolant: flood
      moves: [
        rapid(x: -60mm, y: 0mm, z: 30mm),
        rapid(x: -60mm, y: 0mm, z: 3mm),
        line(x: -60mm, y: 0mm, z: -4mm, feed: 320 mm/min),
        line(x: 60mm, y: 0mm, z: -4mm, feed: 800 mm/min),
        rapid(x: 60mm, y: 0mm, z: 30mm)
      ]
    }
  }
}
"#;
        let res = crate::compile_program(src, None, None, None);
        assert!(res.ok, "explicit sampled_surface warning must not fail compile: {:?}", res.validation);
        let gv = res.gcode_verification.expect("expected gcode_verification");
        assert!(
            gv.issues.iter().any(|i| i.code == "CNC-GC06"
                && i.severity == Severity::Warning
                && i.rule == "unchecked_explicit_toolpath"
                && i.message.contains("sampled_surface")),
            "expected CNC-GC06 unchecked_explicit_toolpath warning, got: {:?}",
            gv.issues
        );
    }
}
