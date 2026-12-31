//! Optimal contour profiling & bidirectional zigzag slotting helpers for 3-axis milling.
//!
//! 1. **Smart Midpoint-of-Longest-Straight-Edge Entry (`profile_outside`, `profile_inside`, `edge_break`)**:
//!    Merges consecutive collinear straight segments (including across closed-loop wrap-around)
//!    and rotates closed contours to start at the midpoint of the longest straight edge,
//!    keeping lead-in/lead-out transitions away from sharp corners while remaining idempotent.
//! 2. **Continuous Helical Ramping on Closed Profiles (`profile_outside`, `profile_inside`)**:
//!    Replaces stepped Z-level retract/reposition/re-plunge loops with continuous helical Z
//!    interpolation (`<= step_down` per lap) followed by one clean flat floor cleanup pass
//!    at `z_bottom` and tangential lead-out, while strictly honoring `entry: plunge`,
//!    `helix_ramp: false`, Issue #32 tight internal lead-in clamping, concave-arc feed scaling,
//!    exact I/J radial consistency, and `comp_mode: controller` activation on a planar linear
//!    move in air before any arc or helical descent.
//! 3. **Continuous Bidirectional Zigzag Ramping on Multi-Depth `slot`**:
//!    Eliminates mid-depth Z retracts, cross-slot air returns, and vertical plunges by ramping
//!    continuously back and forth along open slot paths (lines or arcs) — or helically around
//!    closed wider slot loops — down to `z_bottom` followed by a flat floor cleanup pass.

use serde_json::json;

use crate::compiler_mill3::{
    attach_cad_to_last_cut, contour_path_lead_points, emit_contour_path_moves_scaled,
    point_inside_polygon, q_or, seg_unit_tangent_at_end, seg_unit_tangent_at_start,
    ContourPath2D, PathSeg2D,
};
use crate::expander::{EvalVal, ExpandedOp};
use crate::motion::Move;
use crate::validator::MillCompMode;

/// Maximum default helical ramp angle (degrees) for auto-helical profiles so tiny circular
/// bores with large `step_down` never descend steeper than a safe ramp angle.
const DEFAULT_PROFILE_MAX_HELIX_DEG: f64 = 15.0;

/// Maximum default zigzag ramp angle (degrees) for auto-ramped multi-depth slots when the
/// user omits an explicit `entry: ramp(angle: ...)`.
const DEFAULT_SLOT_MAX_RAMP_DEG: f64 = 5.0;

/// Resolved helical ramping configuration for `profile_outside` / `profile_inside`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct ProfileHelixMode {
    pub enabled: bool,
    /// Optional explicit ramp angle cap (degrees) from `entry: helix(ramp: ...)` or `entry: ramp(angle: ...)`.
    pub max_ramp_deg: Option<f64>,
}

/// Resolved ramping configuration for `slot`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct SlotRampMode {
    pub continuous: bool,
    pub max_ramp_deg: f64,
}

/// Check whether a `ContourPath2D` forms a closed loop.
pub(crate) fn is_closed_path(path: &ContourPath2D) -> bool {
    !path.segs.is_empty()
        && (path.end().0 - path.start.0).hypot(path.end().1 - path.start.1) < 1e-2
}

/// Total 2D arc length of a `ContourPath2D`.
pub(crate) fn path_total_length(path: &ContourPath2D) -> f64 {
    path.elements()
        .iter()
        .map(|(from, seg)| seg.length(*from))
        .sum()
}

/// Determine whether a `profile_outside` / `profile_inside` op should use continuous helical
/// ramping across Z depths.
///
/// Precedence:
/// 1. Explicit `entry: plunge` -> disabled (stepped Z levels).
/// 2. Explicit `helix_ramp: false` -> disabled (stepped Z levels).
/// 3. Explicit `helix_ramp: true` or `entry: helix(...)` / `entry: ramp(...)` -> enabled
///    whenever `z_top > z_bot + 1e-6`.
/// 4. Default (both omitted): auto-enabled for un-roughed multi-depth profiles
///    (`!wall_already_roughed && z_top - z_bot > step_down + 1e-6`), and auto-disabled when
///    following a matching `pocket` / roughing profile pass (`wall_already_roughed == true`)
///    or on single-pass profiles.
pub(crate) fn resolve_profile_helix_mode(
    op: &ExpandedOp,
    z_top: f64,
    z_bot: f64,
    step_down: f64,
    wall_already_roughed: bool,
) -> ProfileHelixMode {
    let dz = z_top - z_bot;
    if dz <= 1e-6 {
        return ProfileHelixMode {
            enabled: false,
            max_ramp_deg: None,
        };
    }

    let explicit_helix_flag = op.fields.get("helix_ramp").and_then(EvalVal::as_bool);
    let mut explicit_plunge = false;
    let mut explicit_ramp_entry = false;
    let mut explicit_angle: Option<f64> = None;

    match op.fields.get("entry") {
        Some(EvalVal::Ident(s) | EvalVal::Str(s)) if s == "plunge" => {
            explicit_plunge = true;
        }
        Some(EvalVal::Call { name, .. }) if name == "plunge" => {
            explicit_plunge = true;
        }
        Some(EvalVal::Call { name, kwargs, .. }) if name == "helix" => {
            explicit_ramp_entry = true;
            if kwargs.contains_key("ramp") {
                explicit_angle = Some(q_or(kwargs.get("ramp"), 3.0).clamp(0.5, 45.0));
            }
        }
        Some(EvalVal::Ident(s) | EvalVal::Str(s)) if s == "helix" => {
            explicit_ramp_entry = true;
        }
        Some(EvalVal::Call { name, kwargs, .. }) if name == "ramp" => {
            explicit_ramp_entry = true;
            if kwargs.contains_key("angle") {
                explicit_angle = Some(q_or(kwargs.get("angle"), 3.0).clamp(0.5, 45.0));
            }
        }
        Some(EvalVal::Ident(s) | EvalVal::Str(s)) if s == "ramp" => {
            explicit_ramp_entry = true;
        }
        _ => {}
    }

    if explicit_plunge || explicit_helix_flag == Some(false) {
        return ProfileHelixMode {
            enabled: false,
            max_ramp_deg: None,
        };
    }

    let is_multi_depth = dz > step_down + 1e-6;
    let enabled = explicit_helix_flag == Some(true)
        || explicit_ramp_entry
        || (!wall_already_roughed && is_multi_depth);
    ProfileHelixMode {
        enabled,
        max_ramp_deg: explicit_angle,
    }
}

/// Determine whether a `slot` op should use continuous bidirectional zigzag (open path)
/// or continuous helical (closed loop) ramping down to `z_bottom`.
///
/// Precedence:
/// 1. Explicit `entry: plunge` -> disabled (stepped plunge levels).
/// 2. Explicit `entry: ramp(...)` / `entry: helix(...)` -> enabled (single or multi-depth).
/// 3. Default (`entry` omitted): enabled for multi-depth slots (`z_top - z_bot > step_down + 1e-6`),
///    keeping single-depth slots unchanged.
pub(crate) fn resolve_slot_ramp_mode(
    op: &ExpandedOp,
    z_top: f64,
    z_bot: f64,
    step_down: f64,
) -> SlotRampMode {
    let dz = z_top - z_bot;
    if dz <= 1e-6 || op.fields.contains_key("_entry_pilot_xy") {
        return SlotRampMode {
            continuous: false,
            max_ramp_deg: DEFAULT_SLOT_MAX_RAMP_DEG,
        };
    }

    match op.fields.get("entry") {
        Some(EvalVal::Ident(s) | EvalVal::Str(s)) if s == "plunge" => SlotRampMode {
            continuous: false,
            max_ramp_deg: DEFAULT_SLOT_MAX_RAMP_DEG,
        },
        Some(EvalVal::Call { name, .. }) if name == "plunge" => SlotRampMode {
            continuous: false,
            max_ramp_deg: DEFAULT_SLOT_MAX_RAMP_DEG,
        },
        Some(EvalVal::Call { name, kwargs, .. }) if name == "ramp" => SlotRampMode {
            continuous: true,
            max_ramp_deg: q_or(kwargs.get("angle"), 3.0).clamp(0.5, 45.0),
        },
        Some(EvalVal::Ident(s) | EvalVal::Str(s)) if s == "ramp" => SlotRampMode {
            continuous: true,
            max_ramp_deg: 3.0,
        },
        Some(EvalVal::Call { name, kwargs, .. }) if name == "helix" => SlotRampMode {
            continuous: true,
            max_ramp_deg: q_or(kwargs.get("ramp"), 3.0).clamp(0.5, 45.0),
        },
        Some(EvalVal::Ident(s) | EvalVal::Str(s)) if s == "helix" => SlotRampMode {
            continuous: true,
            max_ramp_deg: 3.0,
        },
        _ => SlotRampMode {
            continuous: dz > step_down + 1e-6,
            max_ramp_deg: DEFAULT_SLOT_MAX_RAMP_DEG,
        },
    }
}

/// Merge consecutive strictly-collinear straight `Line` segments in a closed `ContourPath2D`,
/// including wrap-around between the last and first segments, without ever chord-cutting
/// curved polylines (enforces `< 1e-6 mm` perpendicular deviation and `< 1e-9` direction drift).
fn canonicalize_closed_lines(path: &ContourPath2D) -> ContourPath2D {
    let elems = path.elements();
    if elems.len() < 2 {
        return path.clone();
    }

    let strictly_collinear_same_dir =
        |a0: (f64, f64), a1: (f64, f64), b0: (f64, f64), b1: (f64, f64)| -> bool {
            let dax = a1.0 - a0.0;
            let day = a1.1 - a0.1;
            let dbx = b1.0 - b0.0;
            let dby = b1.1 - b0.1;
            let la = dax.hypot(day);
            let lb = dbx.hypot(dby);
            if la <= 1e-6 || lb <= 1e-6 {
                return false;
            }
            let dot = (dax * dbx + day * dby) / (la * lb);
            if dot < 1.0 - 1e-10 {
                return false;
            }
            // Check exact perpendicular distance of junction `a1` from merged line `a0 -> b1`
            let tx = b1.0 - a0.0;
            let ty = b1.1 - a0.1;
            let lt = tx.hypot(ty);
            if lt <= 1e-6 {
                return false;
            }
            let perp = ((a1.0 - a0.0) * ty - (a1.1 - a0.1) * tx).abs() / lt;
            perp < 1e-6
        };

    // First pass: merge adjacent strictly-collinear lines linearly.
    let mut merged: Vec<((f64, f64), PathSeg2D)> = Vec::with_capacity(elems.len());
    for (from, seg) in elems {
        if let PathSeg2D::Line { to } = seg {
            if (to.0 - from.0).hypot(to.1 - from.1) <= 1e-6 {
                continue;
            }
            if let Some((prev_from, PathSeg2D::Line { to: prev_to })) = merged.last_mut() {
                if strictly_collinear_same_dir(*prev_from, *prev_to, from, to) {
                    *prev_to = to;
                    continue;
                }
            }
        }
        merged.push((from, seg));
    }

    // Wrap-around check: if first and last are strictly-collinear straight lines, merge last into first.
    if merged.len() >= 2 {
        let can_wrap = matches!(
            (&merged[0].1, &merged[merged.len() - 1].1),
            (PathSeg2D::Line { .. }, PathSeg2D::Line { .. })
        ) && {
            let (f0, PathSeg2D::Line { to: t0 }) = merged[0] else {
                unreachable!()
            };
            let (fl, PathSeg2D::Line { to: tl }) = merged[merged.len() - 1] else {
                unreachable!()
            };
            strictly_collinear_same_dir(fl, tl, f0, t0)
        };
        if can_wrap {
            let (last_from, _) = merged.pop().unwrap();
            merged[0].0 = last_from;
        }
    }

    if merged.is_empty() {
        return path.clone();
    }
    ContourPath2D {
        start: merged[0].0,
        segs: merged.into_iter().map(|(_, s)| s).collect(),
    }
}

/// Rotate a closed `ContourPath2D` so it starts and ends at the exact **midpoint of its
/// longest straight edge** (away from corners), eliminating corner witness marks and
/// maximizing tangential lead-in/lead-out clearance.
///
/// This function is idempotent: calling it on an already-split closed contour merges the
/// split edge first and returns the exact same midpoint start. All-arc contours (e.g. circles)
/// or contours whose longest straight edge is `< 1.0mm` are returned unchanged.
pub(crate) fn rotate_to_longest_straight_midpoint(path: &ContourPath2D) -> ContourPath2D {
    if !is_closed_path(path) {
        return path.clone();
    }
    let canon = canonicalize_closed_lines(path);
    let elems = canon.elements();
    let mut best_idx: Option<usize> = None;
    let mut best_len = 0.0f64;
    for (idx, (from, seg)) in elems.iter().enumerate() {
        if let PathSeg2D::Line { to } = *seg {
            let len = (to.0 - from.0).hypot(to.1 - from.1);
            if len > best_len + 1e-6 {
                best_len = len;
                best_idx = Some(idx);
            }
        }
    }
    let Some(idx) = best_idx else {
        return path.clone();
    };
    if best_len < 1.0 {
        return path.clone();
    }
    let (from, seg) = &elems[idx];
    let PathSeg2D::Line { to } = *seg else {
        return path.clone();
    };
    let mid = ((from.0 + to.0) * 0.5, (from.1 + to.1) * 0.5);
    let mut new_segs = Vec::with_capacity(elems.len() + 1);
    new_segs.push(PathSeg2D::Line { to });
    for (_, s) in &elems[idx + 1..] {
        new_segs.push(s.clone());
    }
    for (_, s) in &elems[..idx] {
        new_segs.push(s.clone());
    }
    new_segs.push(PathSeg2D::Line { to: mid });
    ContourPath2D {
        start: mid,
        segs: new_segs,
    }
}

/// Compute inverse-radius scaled feedrate for concave internal arcs (same formula as
/// `emit_contour_path_moves_scaled` so helical internal bores protect small endmills).
fn scaled_arc_feed(
    from: (f64, f64),
    center: (f64, f64),
    ccw: bool,
    feed: f64,
    concave_arc: Option<(f64, bool)>,
) -> f64 {
    if let Some((tr, concave_ccw)) = concave_arc {
        if ccw == concave_ccw && tr > 0.1 {
            let r_path = (from.0 - center.0).hypot(from.1 - center.1);
            let scale = if r_path > 1e-4 {
                (r_path / (r_path + tr)).clamp(0.25, 1.0)
            } else {
                0.25
            };
            if scale < 0.92 {
                return ((feed * scale) * 10.0).round() / 10.0;
            }
        }
    }
    feed
}

/// Apply active CRC metadata (`comp_mode` and `crc_active`) onto a slice of moves.
fn stamp_crc_active(moves: &mut [Move], comp_mode: MillCompMode, crc_code: &str) {
    if comp_mode == MillCompMode::Cam {
        return;
    }
    for mv in moves {
        let mut obj = match std::mem::take(&mut mv.meta) {
            serde_json::Value::Object(m) => m,
            _ => serde_json::Map::new(),
        };
        obj.insert("comp_mode".into(), json!(comp_mode.as_str()));
        obj.insert("crc_active".into(), json!(crc_code));
        mv.meta = serde_json::Value::Object(obj);
    }
}

/// Emit one full helical ramp lap along `elems` (total length `perim`), interpolating Z
/// linearly by arc length from `lap_start_z` down to `lap_end_z`.
#[allow(clippy::too_many_arguments)]
fn emit_ramped_path_segments(
    moves: &mut Vec<Move>,
    elems: &[((f64, f64), PathSeg2D)],
    total_len: f64,
    z_start: f64,
    z_end: f64,
    feed: f64,
    concave_arc: Option<(f64, bool)>,
    comp_mode: MillCompMode,
    crc_code: &str,
    base: &Move,
) {
    let start_idx = moves.len();
    let mut walked = 0.0f64;
    let n_elems = elems.len();
    for (s_idx, (from, seg)) in elems.iter().enumerate() {
        let seg_len = seg.length(*from);
        if matches!(*seg, PathSeg2D::Line { .. }) && seg_len <= 1e-4 {
            continue;
        }
        walked += seg_len;
        let z_raw = if s_idx + 1 == n_elems || total_len <= 1e-6 {
            z_end
        } else {
            z_start - (z_start - z_end) * (walked / total_len).clamp(0.0, 1.0)
        };
        let z_seg = (z_raw * 1000.0).round() / 1000.0;
        match *seg {
            PathSeg2D::Line { to } => {
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(to.0),
                    y: Some(to.1),
                    z: Some(z_seg),
                    feed: Some(feed),
                    feed_mode: Some("mm_min".into()),
                    ..base.clone()
                });
            }
            PathSeg2D::Arc { to, center, ccw } => {
                let arc_feed = scaled_arc_feed(*from, center, ccw, feed, concave_arc);
                let is_full_circle = (to.0 - from.0).hypot(to.1 - from.1) < 1e-4;
                let meta = if is_full_circle {
                    json!({ "force_xy": true })
                } else {
                    serde_json::Value::Null
                };
                moves.push(Move {
                    kind: if ccw { "arc_ccw" } else { "arc_cw" }.into(),
                    x: Some(to.0),
                    y: Some(to.1),
                    z: Some(z_seg),
                    i: Some(center.0 - from.0),
                    j: Some(center.1 - from.1),
                    feed: Some(arc_feed),
                    feed_mode: Some("mm_min".into()),
                    meta,
                    ..base.clone()
                });
            }
        }
    }
    stamp_crc_active(&mut moves[start_idx..], comp_mode, crc_code);
}

/// Parameters for emitting a continuous helical profile pass down to `z_bot`.
pub(crate) struct HelicalProfileParams<'a> {
    pub z_top: f64,
    pub z_bot: f64,
    pub step_down: f64,
    pub max_ramp_deg: Option<f64>,
    pub hop_z: f64,
    pub clearance_z: f64,
    pub plunge_feed: f64,
    pub feed: f64,
    pub crc_code: &'a str,
    pub comp_mode: MillCompMode,
    pub lead_in_mm: f64,
    pub lead_out_mm: f64,
    pub arc_rad_opt: Option<f64>,
    pub use_lead: bool,
    pub inside_contour: bool,
    pub tool_r: f64,
    pub base: &'a Move,
}

/// Emit a continuous helical ramping profile from `z_top` down to `z_bot` on a closed
/// `ContourPath2D`, followed by one clean flat floor cleanup pass at `z_bot` and tangential
/// lead-out (cancelling `G40` on a planar linear move when CRC is active).
///
/// Returns `true` if helical ramping was emitted, or `false` if the contour is open or
/// too short to helix safely (caller should fall back to stepped Z passes).
pub(crate) fn emit_helical_contour_profile<F>(
    moves: &mut Vec<Move>,
    raw_path: &ContourPath2D,
    params: &HelicalProfileParams<'_>,
    mut make_cad_event: F,
) -> bool
where
    F: FnMut(f64) -> Option<serde_json::Value>,
{
    if !is_closed_path(raw_path) {
        return false;
    }
    let path = rotate_to_longest_straight_midpoint(raw_path);
    let elems = path.elements();
    let perim: f64 = elems.iter().map(|(from, seg)| seg.length(*from)).sum();
    let dz = params.z_top - params.z_bot;
    if perim < 1.0 || dz <= 1e-6 {
        return false;
    }

    let comp_mode = params.comp_mode;
    let crc_code = params.crc_code;
    let use_lead = params.use_lead && (comp_mode != MillCompMode::Cam || params.arc_rad_opt.is_some());

    // Compute lap count respecting both step_down and ramp angle cap.
    let eff_angle_deg = params
        .max_ramp_deg
        .unwrap_or(DEFAULT_PROFILE_MAX_HELIX_DEG)
        .clamp(0.5, 45.0);
    let max_drop_angle = (perim * eff_angle_deg.to_radians().tan()).max(0.05);
    let max_drop_per_lap = params.step_down.max(0.1).min(max_drop_angle);
    // Issue #46 Item #1: Absorb small leftover Z slivers (<= 18% of step_down when >= 2 full laps
    // exist, e.g. 25mm @ 8mm -> 3 x 8.333mm instead of 4 laps), provided the absorbed lap drop
    // still respects `max_drop_angle`.
    let n_floor = (dz / max_drop_per_lap).floor() as usize;
    let rem = dz - (n_floor as f64) * max_drop_per_lap;
    let n_laps = if n_floor >= 2
        && rem > 1e-4
        && rem <= max_drop_per_lap * 0.18
        && (dz / (n_floor as f64)) <= max_drop_angle + 1e-6
    {
        n_floor.clamp(1, 200)
    } else {
        (dz / max_drop_per_lap).ceil().clamp(1.0, 200.0) as usize
    };
    let dz_per_lap = dz / (n_laps as f64);

    let concave_arc = if params.inside_contour
        && comp_mode != MillCompMode::Controller
        && params.tool_r > 0.1
    {
        Some((params.tool_r, crc_code != "G42"))
    } else {
        None
    };

    let t_start = elems
        .iter()
        .find_map(|(f, s)| seg_unit_tangent_at_start(*f, s))
        .unwrap_or((1.0, 0.0));
    let t_end = elems
        .iter()
        .rev()
        .find_map(|(f, s)| seg_unit_tangent_at_end(*f, s))
        .unwrap_or(t_start);
    let normal = |t: (f64, f64)| -> (f64, f64) {
        if crc_code == "G42" {
            (t.1, -t.0)
        } else {
            (-t.1, t.0)
        }
    };
    let n_in = normal(t_start);
    let n_out = normal(t_end);
    let end_pt = path.end();

    // Tight internal slot guard (Issue #32): keep all lead-in/lead-out points strictly inside
    // the contour when milling `profile_inside`.
    let inside_outline: Option<Vec<(f64, f64)>> = params.inside_contour.then(|| path.outline());
    let inside_min_half: Option<f64> = inside_outline.as_ref().and_then(|pts| {
        let (mut x0, mut x1, mut y0, mut y1) = (
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
        );
        for &(px, py) in pts {
            x0 = x0.min(px);
            x1 = x1.max(px);
            y0 = y0.min(py);
            y1 = y1.max(py);
        }
        (x1 > x0 && y1 > y0).then(|| 0.5 * (x1 - x0).min(y1 - y0))
    });
    let point_stays_inside = |pt: (f64, f64)| -> bool {
        match inside_outline.as_deref() {
            Some(pts) if pts.len() >= 3 => {
                point_inside_polygon(pt, pts)
                    || (pt.0 - path.start.0).hypot(pt.1 - path.start.1) <= 1e-4
                    || (pt.0 - end_pt.0).hypot(pt.1 - end_pt.1) <= 1e-4
            }
            _ => true,
        }
    };

    enum LeadStyle {
        None,
        Arc {
            arc_kind: &'static str,
            c_in: (f64, f64),
            a_in: (f64, f64),
            l_in: (f64, f64),
            c_out: (f64, f64),
            a_out: (f64, f64),
            l_out: (f64, f64),
        },
        Linear {
            lead_start: (f64, f64),
            lead_end: (f64, f64),
        },
    }

    let lead_style = if !use_lead {
        LeadStyle::None
    } else {
        let eff_arc_spec: Option<(f64, f64)> = params.arc_rad_opt.and_then(|req_r| {
            let min_req = if comp_mode == MillCompMode::Controller {
                params.tool_r + 0.8
            } else {
                0.10
            };
            let mut arc_r = if let Some(mh) = inside_min_half {
                req_r.min((mh * 0.85).max(0.0))
            } else {
                req_r
            };
            let mut lin_d = if comp_mode == MillCompMode::Controller {
                params.lead_in_mm.max(params.tool_r + 1.5)
            } else if params.inside_contour {
                (arc_r * 0.45).clamp(0.10, 1.0)
            } else {
                (arc_r * 0.35).clamp(0.5, 2.0)
            };
            if let Some(mh) = inside_min_half {
                let max_inward = (mh * 1.75).max(0.0);
                if comp_mode != MillCompMode::Cam && arc_r + lin_d > max_inward {
                    lin_d = (max_inward - arc_r).max(0.05);
                    if arc_r + lin_d > max_inward {
                        arc_r = (max_inward * 0.65).max(0.0);
                        lin_d = (max_inward - arc_r).max(0.05);
                    }
                }
            }
            if arc_r < min_req {
                return None;
            }
            for _ in 0..3 {
                let c_in = (path.start.0 + n_in.0 * arc_r, path.start.1 + n_in.1 * arc_r);
                let a_in = (c_in.0 - t_start.0 * arc_r, c_in.1 - t_start.1 * arc_r);
                let c_out = (end_pt.0 + n_out.0 * arc_r, end_pt.1 + n_out.1 * arc_r);
                let a_out = (c_out.0 + t_end.0 * arc_r, c_out.1 + t_end.1 * arc_r);
                let l_in = (a_in.0 + n_in.0 * lin_d, a_in.1 + n_in.1 * lin_d);
                let l_out = (a_out.0 + n_out.0 * lin_d, a_out.1 + n_out.1 * lin_d);
                let in_ok = point_stays_inside(a_in)
                    && point_stays_inside(a_out)
                    && (comp_mode == MillCompMode::Cam
                        || (point_stays_inside(l_in) && point_stays_inside(l_out)));
                if in_ok {
                    return Some((arc_r, lin_d));
                }
                arc_r *= 0.65;
                lin_d = (lin_d * 0.65).max(0.05);
                if arc_r < min_req {
                    break;
                }
            }
            None
        });

        if let Some((arc_r, lin_d)) = eff_arc_spec {
            let arc_kind = if crc_code == "G42" {
                "arc_cw"
            } else {
                "arc_ccw"
            };
            let c_in = (path.start.0 + n_in.0 * arc_r, path.start.1 + n_in.1 * arc_r);
            let a_in = (c_in.0 - t_start.0 * arc_r, c_in.1 - t_start.1 * arc_r);
            let c_out = (end_pt.0 + n_out.0 * arc_r, end_pt.1 + n_out.1 * arc_r);
            let a_out = (c_out.0 + t_end.0 * arc_r, c_out.1 + t_end.1 * arc_r);
            let l_in = (a_in.0 + n_in.0 * lin_d, a_in.1 + n_in.1 * lin_d);
            let l_out = (a_out.0 + n_out.0 * lin_d, a_out.1 + n_out.1 * lin_d);
            LeadStyle::Arc {
                arc_kind,
                c_in,
                a_in,
                l_in,
                c_out,
                a_out,
                l_out,
            }
        } else {
            let mut eff_lead_in = if let Some(mh) = inside_min_half {
                params.lead_in_mm.min((mh * 1.70).max(0.0))
            } else {
                params.lead_in_mm
            };
            let mut eff_lead_out = if let Some(mh) = inside_min_half {
                params.lead_out_mm.min((mh * 1.70).max(0.0))
            } else {
                params.lead_out_mm
            };
            let (mut lead_start, mut lead_end) =
                contour_path_lead_points(&path, crc_code, eff_lead_in, eff_lead_out);
            if params.inside_contour {
                for _ in 0..6 {
                    if point_stays_inside(lead_start) && point_stays_inside(lead_end) {
                        break;
                    }
                    eff_lead_in *= 0.5;
                    eff_lead_out *= 0.5;
                    if eff_lead_in < 0.05 && eff_lead_out < 0.05 {
                        lead_start = path.start;
                        lead_end = end_pt;
                        break;
                    }
                    let pts = contour_path_lead_points(&path, crc_code, eff_lead_in, eff_lead_out);
                    lead_start = pts.0;
                    lead_end = pts.1;
                }
            }
            LeadStyle::Linear {
                lead_start,
                lead_end,
            }
        }
    };

    let z_clear = (params.z_top + params.clearance_z)
        .max(params.clearance_z)
        .min(params.hop_z);
    // When cutter compensation is active (`controller` or `wear`), activate G41/G42 on a
    // planar linear move strictly in air (`z_air` above `z_top`) before rolling into the helix.
    let z_air = if comp_mode != MillCompMode::Cam {
        params.z_top + params.clearance_z.min(0.5)
    } else {
        params.z_top
    };

    // 1. Rapid positioning + entry lead-in
    moves.push(Move {
        kind: "rapid".into(),
        z: Some(params.hop_z),
        ..params.base.clone()
    });

    match &lead_style {
        LeadStyle::Arc {
            arc_kind,
            c_in,
            a_in,
            l_in,
            ..
        } => {
            let plunge_pt = if comp_mode != MillCompMode::Cam {
                *l_in
            } else {
                *a_in
            };
            moves.push(Move {
                kind: "rapid".into(),
                x: Some(plunge_pt.0),
                y: Some(plunge_pt.1),
                ..params.base.clone()
            });
            moves.push(Move {
                kind: "rapid".into(),
                z: Some(z_clear),
                ..params.base.clone()
            });
            moves.push(Move {
                kind: "linear".into(),
                z: Some(z_air),
                feed: Some(params.plunge_feed),
                feed_mode: Some("mm_min".into()),
                ..params.base.clone()
            });
            if comp_mode != MillCompMode::Cam {
                // Planar linear move in air activating G41/G42 (never on an arc: satisfies COMP_ON_ARC_MOVE)
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(a_in.0),
                    y: Some(a_in.1),
                    z: Some(z_air),
                    feed: Some(params.feed),
                    feed_mode: Some("mm_min".into()),
                    meta: json!({
                        "crc": crc_code,
                        "comp_mode": comp_mode.as_str(),
                        "crc_lead_in": true,
                    }),
                    ..params.base.clone()
                });
            }
            // Tangential 90-degree arc lead-in landing cleanly at (path.start, z_top)
            moves.push(Move {
                kind: (*arc_kind).into(),
                x: Some(path.start.0),
                y: Some(path.start.1),
                z: Some(params.z_top),
                i: Some(c_in.0 - a_in.0),
                j: Some(c_in.1 - a_in.1),
                feed: Some(params.feed),
                feed_mode: Some("mm_min".into()),
                meta: if comp_mode != MillCompMode::Cam {
                    json!({
                        "comp_mode": comp_mode.as_str(),
                        "crc_active": crc_code,
                        "arc_lead_in": true,
                    })
                } else {
                    json!({ "arc_lead_in": true })
                },
                ..params.base.clone()
            });
        }
        LeadStyle::Linear { lead_start, .. } => {
            moves.push(Move {
                kind: "rapid".into(),
                x: Some(lead_start.0),
                y: Some(lead_start.1),
                ..params.base.clone()
            });
            moves.push(Move {
                kind: "rapid".into(),
                z: Some(z_clear),
                ..params.base.clone()
            });
            moves.push(Move {
                kind: "linear".into(),
                z: Some(z_air),
                feed: Some(params.plunge_feed),
                feed_mode: Some("mm_min".into()),
                ..params.base.clone()
            });
            let has_lead_in_move =
                (lead_start.0 - path.start.0).hypot(lead_start.1 - path.start.1) > 1e-4;
            if has_lead_in_move || comp_mode != MillCompMode::Cam {
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(path.start.0),
                    y: Some(path.start.1),
                    z: Some(z_air),
                    feed: Some(params.feed),
                    feed_mode: Some("mm_min".into()),
                    meta: if comp_mode != MillCompMode::Cam {
                        json!({
                            "crc": crc_code,
                            "comp_mode": comp_mode.as_str(),
                            "crc_lead_in": true,
                        })
                    } else {
                        serde_json::Value::Null
                    },
                    ..params.base.clone()
                });
            }
            if z_air > params.z_top + 1e-6 {
                let mut mv = Move {
                    kind: "linear".into(),
                    z: Some(params.z_top),
                    feed: Some(params.plunge_feed),
                    feed_mode: Some("mm_min".into()),
                    ..params.base.clone()
                };
                if comp_mode != MillCompMode::Cam {
                    mv.meta = json!({
                        "comp_mode": comp_mode.as_str(),
                        "crc_active": crc_code,
                    });
                }
                moves.push(mv);
            }
        }
        LeadStyle::None => {
            moves.push(Move {
                kind: "rapid".into(),
                x: Some(path.start.0),
                y: Some(path.start.1),
                ..params.base.clone()
            });
            moves.push(Move {
                kind: "rapid".into(),
                z: Some(z_clear),
                ..params.base.clone()
            });
            moves.push(Move {
                kind: "linear".into(),
                z: Some(params.z_top),
                feed: Some(params.plunge_feed),
                feed_mode: Some("mm_min".into()),
                ..params.base.clone()
            });
        }
    }

    // 2. Continuous helical descent laps from z_top down to z_bot (zero mid-depth retracts!)
    for lap in 0..n_laps {
        let lap_start_z = params.z_top - dz_per_lap * (lap as f64);
        let lap_end_z = if lap + 1 == n_laps {
            params.z_bot
        } else {
            params.z_top - dz_per_lap * ((lap + 1) as f64)
        };
        emit_ramped_path_segments(
            moves,
            &elems,
            perim,
            lap_start_z,
            lap_end_z,
            params.feed,
            concave_arc,
            comp_mode,
            crc_code,
            params.base,
        );
        // Attach intermediate progressive CAD event on non-final laps
        if lap + 1 < n_laps {
            if let Some(ev) = make_cad_event(lap_end_z) {
                attach_cad_to_last_cut(moves, ev);
            }
        }
    }

    // 3. One clean flat floor cleanup pass at z_bot
    let floor_start = moves.len();
    emit_contour_path_moves_scaled(
        moves,
        &path,
        params.z_bot,
        params.feed,
        concave_arc,
        params.base,
    );
    stamp_crc_active(&mut moves[floor_start..], comp_mode, crc_code);

    // 4. Tangential lead-out / G40 cancel at z_bot
    match &lead_style {
        LeadStyle::Arc {
            arc_kind,
            c_out,
            a_out,
            l_out,
            ..
        } => {
            moves.push(Move {
                kind: (*arc_kind).into(),
                x: Some(a_out.0),
                y: Some(a_out.1),
                z: Some(params.z_bot),
                i: Some(c_out.0 - end_pt.0),
                j: Some(c_out.1 - end_pt.1),
                feed: Some(params.feed),
                feed_mode: Some("mm_min".into()),
                meta: if comp_mode != MillCompMode::Cam {
                    json!({
                        "comp_mode": comp_mode.as_str(),
                        "crc_active": crc_code,
                        "arc_lead_out": true,
                    })
                } else {
                    json!({ "arc_lead_out": true })
                },
                ..params.base.clone()
            });
            if comp_mode != MillCompMode::Cam {
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(l_out.0),
                    y: Some(l_out.1),
                    z: Some(params.z_bot),
                    feed: Some(params.feed),
                    feed_mode: Some("mm_min".into()),
                    meta: json!({
                        "crc": "G40",
                        "comp_mode": comp_mode.as_str(),
                        "crc_lead_out": true,
                    }),
                    ..params.base.clone()
                });
            }
        }
        LeadStyle::Linear { lead_end, .. } => {
            let has_lead_out_move =
                (lead_end.0 - end_pt.0).hypot(lead_end.1 - end_pt.1) > 1e-4;
            if has_lead_out_move || comp_mode != MillCompMode::Cam {
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(lead_end.0),
                    y: Some(lead_end.1),
                    z: Some(params.z_bot),
                    feed: Some(params.feed),
                    feed_mode: Some("mm_min".into()),
                    meta: if comp_mode != MillCompMode::Cam {
                        json!({
                            "crc": "G40",
                            "comp_mode": comp_mode.as_str(),
                            "crc_lead_out": true,
                        })
                    } else {
                        serde_json::Value::Null
                    },
                    ..params.base.clone()
                });
            }
        }
        LeadStyle::None => {}
    }

    // Attach final progressive CAD event at z_bot
    if let Some(ev) = make_cad_event(params.z_bot) {
        attach_cad_to_last_cut(moves, ev);
    }

    true
}

/// Parameters for continuous slot ramping (bidirectional zigzag for open slots,
/// continuous helical for closed wider slot contours).
pub(crate) struct ContinuousSlotParams<'a> {
    pub z_top: f64,
    pub z_bot: f64,
    pub step_down: f64,
    pub max_ramp_deg: f64,
    pub hop_z: f64,
    pub clearance_z: f64,
    pub plunge_feed: f64,
    pub feed: f64,
    pub base: &'a Move,
}

/// Emit continuous bidirectional zigzag ramping on an open slot path (straight or arc),
/// or continuous helical ramping on a closed wider slot contour, followed by a clean flat
/// floor cleanup pass at `z_bot` — eliminating all mid-depth Z retracts, cross-slot air
/// returns, and vertical plunges.
///
/// Returns `true` if continuous ramping was emitted, or `false` if the slot path is too
/// short (`< 0.5mm`) to ramp safely.
pub(crate) fn emit_continuous_zigzag_slot<F>(
    moves: &mut Vec<Move>,
    raw_path: &ContourPath2D,
    params: &ContinuousSlotParams<'_>,
    mut make_cad_event: F,
) -> bool
where
    F: FnMut(f64) -> Option<serde_json::Value>,
{
    let dz = params.z_top - params.z_bot;
    if dz <= 1e-6 || raw_path.segs.is_empty() {
        return false;
    }

    let z_clear = (params.z_top + params.clearance_z)
        .max(params.clearance_z)
        .min(params.hop_z);

    if is_closed_path(raw_path) {
        // Closed obround/polygon slot wider than cutter: continuous helical ramp around the loop!
        let path = rotate_to_longest_straight_midpoint(raw_path);
        let elems = path.elements();
        let perim = path_total_length(&path);
        if perim < 1.0 {
            return false;
        }
        let slope = params.max_ramp_deg.clamp(0.5, 45.0).to_radians().tan();
        let max_drop_angle = (perim * slope).max(0.05);
        let max_drop_per_lap = params.step_down.max(0.1).min(max_drop_angle);
        let n_laps = (dz / max_drop_per_lap).ceil().clamp(1.0, 200.0) as usize;
        let dz_per_lap = dz / (n_laps as f64);

        moves.push(Move {
            kind: "rapid".into(),
            z: Some(params.hop_z),
            ..params.base.clone()
        });
        moves.push(Move {
            kind: "rapid".into(),
            x: Some(path.start.0),
            y: Some(path.start.1),
            ..params.base.clone()
        });
        moves.push(Move {
            kind: "rapid".into(),
            z: Some(z_clear),
            ..params.base.clone()
        });
        moves.push(Move {
            kind: "linear".into(),
            z: Some(params.z_top),
            feed: Some(params.plunge_feed),
            feed_mode: Some("mm_min".into()),
            ..params.base.clone()
        });

        for lap in 0..n_laps {
            let lap_start_z = params.z_top - dz_per_lap * (lap as f64);
            let lap_end_z = if lap + 1 == n_laps {
                params.z_bot
            } else {
                params.z_top - dz_per_lap * ((lap + 1) as f64)
            };
            emit_ramped_path_segments(
                moves,
                &elems,
                perim,
                lap_start_z,
                lap_end_z,
                params.plunge_feed,
                None,
                MillCompMode::Cam,
                "G41",
                params.base,
            );
            if lap + 1 < n_laps {
                if let Some(ev) = make_cad_event(lap_end_z) {
                    attach_cad_to_last_cut(moves, ev);
                }
            }
        }

        // Flat floor cleanup lap at z_bot at full cutting feed
        emit_contour_path_moves_scaled(moves, &path, params.z_bot, params.feed, None, params.base);
        if let Some(ev) = make_cad_event(params.z_bot) {
            attach_cad_to_last_cut(moves, ev);
        }
        return true;
    }

    // Open slot path (straight line or arc/polyline): continuous bidirectional zigzag ramp!
    let total_len = path_total_length(raw_path);
    if total_len < 0.5 {
        return false;
    }

    let fwd_elems = raw_path.elements();
    let rev_path = raw_path.reversed();
    let rev_elems = rev_path.elements();

    let slope = params.max_ramp_deg.clamp(0.5, 45.0).to_radians().tan();
    let max_drop_angle = (total_len * slope).max(0.05);
    let max_drop_per_leg = params.step_down.max(0.1).min(max_drop_angle);
    let n_legs = (dz / max_drop_per_leg).ceil().clamp(1.0, 200.0) as usize;
    let dz_per_leg = dz / (n_legs as f64);

    moves.push(Move {
        kind: "rapid".into(),
        z: Some(params.hop_z),
        ..params.base.clone()
    });
    moves.push(Move {
        kind: "rapid".into(),
        x: Some(raw_path.start.0),
        y: Some(raw_path.start.1),
        ..params.base.clone()
    });
    moves.push(Move {
        kind: "rapid".into(),
        z: Some(z_clear),
        ..params.base.clone()
    });
    moves.push(Move {
        kind: "linear".into(),
        z: Some(params.z_top),
        feed: Some(params.plunge_feed),
        feed_mode: Some("mm_min".into()),
        ..params.base.clone()
    });

    // Bidirectional zigzag legs: odd legs traverse forward (A -> B), even legs traverse reverse (B -> A)
    for leg in 1..=n_legs {
        let leg_start_z = params.z_top - dz_per_leg * ((leg - 1) as f64);
        let leg_end_z = if leg == n_legs {
            params.z_bot
        } else {
            params.z_top - dz_per_leg * (leg as f64)
        };
        let leg_elems = if leg % 2 == 1 { &fwd_elems } else { &rev_elems };
        emit_ramped_path_segments(
            moves,
            leg_elems,
            total_len,
            leg_start_z,
            leg_end_z,
            params.plunge_feed,
            None,
            MillCompMode::Cam,
            "G41",
            params.base,
        );
        if leg < n_legs {
            if let Some(ev) = make_cad_event(leg_end_z) {
                attach_cad_to_last_cut(moves, ev);
            }
        }
    }

    // One flat floor cleanup pass at z_bot sweeping opposite the final ramp leg to clear the
    // triangular ramp wedge cleanly across the entire slot floor.
    let cleanup_path = if n_legs % 2 == 1 {
        &rev_path
    } else {
        raw_path
    };
    emit_contour_path_moves_scaled(
        moves,
        cleanup_path,
        params.z_bot,
        params.feed,
        None,
        params.base,
    );
    if let Some(ev) = make_cad_event(params.z_bot) {
        attach_cad_to_last_cut(moves, ev);
    }

    true
}
