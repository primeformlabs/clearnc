//! 2D Constant-Engagement Adaptive Clearing, Open-Pocket Outside-In Entry,
//! Floor Micro-Lift Return Chords, and Radial Chip-Thinning (RCT) Feed Optimization.
//!
//! Keeps all adaptive/HEM/open-pocket geometry and toolpath logic cleanly isolated
//! from `compiler_mill3.rs`, `validator.rs`, `process_health.rs`, and `gouge_verify.rs`.

use std::collections::HashMap;
use std::f64::consts::PI;

use serde_json::json;

use crate::compiler_mill3::{
    attach_cad_to_last_cut, build_concentric_pocket_paths, build_island_keepout, contour_paths,
    contour_to_cad_json, emit_contour_path_moves_scaled, emit_crc_contour_pass, emit_helix_entry,
    emit_path_ramp_entry, helix_spot, link_keeps_clear, parse_entry_strategy, parse_lead_arc_rad,
    plain_polygon, point_clearance, point_inside_polygon, q_opt, q_or, r2,
    tuple_xy, wall_loop_outside_island_refs, ContourPath2D, EntryStrategy, IslandKeepout2D,
    PathSeg2D,
};
use crate::expander::{
    EvalVal, EvaluatedContour, EvaluatedContourItem, ExpandedOp, ExpandedProgram, ExpandedSetup,
    Transform2D,
};
use crate::geom2d::{contour_is_pre_offset, contour_to_polygon, polygon_bounds};
use crate::gouge_verify::signed_dist_contour;
use crate::motion::{Mat3i, Move};
use crate::units::{Dimension, Quantity};
use crate::validator::{resolve_mill_comp_mode, MillCompMode};
use crate::workholding_stages::StageClamp;

/// Default floor micro-lift (mm) on open-air return chords when adaptive/trochoidal is active.
pub const DEFAULT_MICRO_LIFT_MM: f64 = 0.2;
pub const DEFAULT_WALL_BACKOFF_MM: f64 = 1.0;
/// Maximum safe radial chip-thinning (RCT) feed multiplier.
pub const MAX_RCT_FACTOR: f64 = 1.6;
/// Tolerance (mm) for detecting that a pocket boundary reaches or crosses a stock X/Y face.
pub const OPEN_FACE_TOL_MM: f64 = 0.5;
/// Outward open-side extension margin (mm) added beyond `tool_r` so cutters sweep completely
/// past open stock edges with zero thin wall sliver.
pub const OPEN_SIDE_EXTRA_MARGIN_MM: f64 = 2.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PocketStrategy {
    Auto,
    Concentric,
    Trochoidal,
    Adaptive,
    Hem,
}

impl PocketStrategy {
    pub fn is_explicit_adaptive(self) -> bool {
        matches!(self, Self::Adaptive | Self::Hem)
    }

    pub fn is_explicit_low_ae(self) -> bool {
        matches!(self, Self::Adaptive | Self::Hem | Self::Trochoidal)
    }
}

/// Parse optional `strategy` field on a `pocket` operation.
pub fn parse_pocket_strategy(val: Option<&EvalVal>) -> Result<PocketStrategy, String> {
    let Some(v) = val else {
        return Ok(PocketStrategy::Auto);
    };
    let Some(s) = v.as_str() else {
        return Err("non-string value".to_string());
    };
    match s.trim().to_ascii_lowercase().as_str() {
        "auto" => Ok(PocketStrategy::Auto),
        "concentric" => Ok(PocketStrategy::Concentric),
        "trochoidal" => Ok(PocketStrategy::Trochoidal),
        "adaptive" => Ok(PocketStrategy::Adaptive),
        "hem" => Ok(PocketStrategy::Hem),
        other => Err(other.to_string()),
    }
}

/// Optional facing strategy for `face_mill` operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FaceMillStrategy {
    Auto,
    Conventional,
    Hem,
}

/// Parse optional `strategy` field on a `face_mill` operation.
pub fn parse_face_mill_strategy(val: Option<&EvalVal>) -> Result<FaceMillStrategy, String> {
    let Some(v) = val else {
        return Ok(FaceMillStrategy::Auto);
    };
    let Some(s) = v.as_str() else {
        return Err("non-string value".to_string());
    };
    match s.trim().to_ascii_lowercase().as_str() {
        "auto" => Ok(FaceMillStrategy::Auto),
        "conventional" => Ok(FaceMillStrategy::Conventional),
        "hem" => Ok(FaceMillStrategy::Hem),
        other => Err(other.to_string()),
    }
}

/// Optional profiling strategy for `profile_outside` / `profile_inside` operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProfileStrategy {
    Auto,
    Conventional,
    Hem,
}

/// Parse optional `strategy` field on a `profile_outside` / `profile_inside` operation.
pub fn parse_profile_strategy(val: Option<&EvalVal>) -> Result<ProfileStrategy, String> {
    let Some(v) = val else {
        return Ok(ProfileStrategy::Auto);
    };
    let Some(s) = v.as_str() else {
        return Err("non-string value".to_string());
    };
    match s.trim().to_ascii_lowercase().as_str() {
        "auto" => Ok(ProfileStrategy::Auto),
        "conventional" => Ok(ProfileStrategy::Conventional),
        "hem" => Ok(ProfileStrategy::Hem),
        other => Err(other.to_string()),
    }
}

/// Default HEM outside-in radial step-over (% of cutter diameter) by material family.
pub fn profile_outside_hem_default_ae_pct(material: &str) -> f64 {
    let env = crate::turning_geom::material_cutting_envelope(material);
    let mech = crate::turning_geom::material_mechanics(material);
    if env.work_hardening {
        12.0
    } else if mech.name.contains("Steel") || mech.name.contains("Iron") {
        14.0
    } else {
        18.0
    }
}

/// Parse `profile_outside` `sides` field into `(is_all, [front, left, rear, right])`.
pub fn parse_profile_outside_sides_mask(op: &ExpandedOp) -> (bool, [bool; 4]) {
    match op.fields.get("sides") {
        None => (true, [true; 4]),
        Some(v) if v.as_str().is_some() => match v.as_str().unwrap() {
            "all" => (true, [true; 4]),
            "x_ends" => (false, [false, true, false, true]),
            "left" => (false, [false, true, false, false]),
            "right" => (false, [false, false, false, true]),
            "y_ends" => (false, [true, false, true, false]),
            "front" => (false, [true, false, false, false]),
            "rear" => (false, [false, false, true, false]),
            _ => (true, [true; 4]),
        },
        Some(EvalVal::List(items)) => {
            let mut mask = [false; 4];
            for it in items {
                if let Some(s) = it.as_str() {
                    match s {
                        "all" => mask = [true; 4],
                        "x_ends" => {
                            mask[1] = true;
                            mask[3] = true;
                        }
                        "y_ends" => {
                            mask[0] = true;
                            mask[2] = true;
                        }
                        "front" => mask[0] = true,
                        "left" => mask[1] = true,
                        "rear" => mask[2] = true,
                        "right" => mask[3] = true,
                        _ => {}
                    }
                }
            }
            let is_all = mask.iter().all(|&b| b) || mask.iter().all(|&b| !b);
            (is_all, if is_all { [true; 4] } else { mask })
        }
        Some(_) => (true, [true; 4]),
    }
}

/// Returns `true` if contour `cname` is referenced as an island inside any pocket op of `setup`.
pub fn contour_is_pocket_island_in_setup(setup: &ExpandedSetup, cname: &str) -> bool {
    for st in &setup.steps {
        for cand in &st.ops {
            if matches!(cand.kind.as_str(), "pocket" | "rest_pocket" | "level_rough") {
                if let Some(EvalVal::List(list)) = cand.fields.get("islands") {
                    if list.iter().any(|v| v.as_str() == Some(cname)) {
                        return true;
                    }
                }
            }
        }
    }
    false
}

/// Resolve the minimum prior `leave_wall` cleared by earlier `profile_outside` ops on the same
/// contour (and compatible stage/sides) whose union of Z intervals covers `op`'s `[z_bot, z_top]`.
///
/// When `stop_at_step_op` is `Some((step_idx, op_idx))`, scans strictly before that `(step_idx, op_idx)`;
/// otherwise scans strictly before pointer `op`.
pub fn prior_profile_outside_cleared_lw(
    setup: &ExpandedSetup,
    op: &ExpandedOp,
    stop_at_step_op: Option<(usize, usize)>,
) -> Option<f64> {
    if op.kind != "profile_outside" {
        return None;
    }
    let cname = op.fields.get("contour").and_then(EvalVal::as_str)?;
    let (_, op_mask) = parse_profile_outside_sides_mask(op);
    let op_stage_idx = op
        .fields
        .get("_ms_stage_index")
        .and_then(EvalVal::as_qty)
        .map(|q| q.value.round() as usize);
    let op_zt = q_opt(op.fields.get("z_top")).unwrap_or(0.0);
    let op_zb = q_opt(op.fields.get("z_bottom"))
        .or_else(|| q_opt(op.fields.get("depth")).map(|d| op_zt - d.abs()))
        .unwrap_or(-10.0);
    let target_lo = op_zb.min(op_zt);
    let target_hi = op_zt.max(op_zb);

    let mut hist: Vec<(f64, f64, f64)> = Vec::new();
    'scan: for (st_idx, st) in setup.steps.iter().enumerate() {
        for (op_idx, cand) in st.ops.iter().enumerate() {
            if let Some((stop_st, stop_op)) = stop_at_step_op {
                if st_idx == stop_st && op_idx == stop_op {
                    break 'scan;
                }
            } else if std::ptr::eq(cand, op) {
                break 'scan;
            }
            if cand.kind != "profile_outside" {
                continue;
            }
            if cand.fields.get("contour").and_then(EvalVal::as_str) != Some(cname) {
                continue;
            }
            let cand_stage = cand
                .fields
                .get("_ms_stage_index")
                .and_then(EvalVal::as_qty)
                .map(|q| q.value.round() as usize);
            if let Some(cs) = cand_stage {
                let is_split_global = cand
                    .fields
                    .get("_ms_stage_mode")
                    .and_then(EvalVal::as_str)
                    == Some("split")
                    && cand
                        .fields
                        .get("_ms_emit_cad")
                        .and_then(EvalVal::as_bool)
                        .unwrap_or(true)
                    && !cand.fields.contains_key("stages")
                    && !cand.fields.contains_key("skip_stages");
                if op_stage_idx != Some(cs) && !is_split_global {
                    continue;
                }
            }
            let (_, cand_mask) = parse_profile_outside_sides_mask(cand);
            if !(0..4).all(|i| !op_mask[i] || cand_mask[i]) {
                continue;
            }
            let c_lw = q_opt(cand.fields.get("leave_wall")).unwrap_or(0.0).max(0.0);
            let c_zt = q_opt(cand.fields.get("z_top")).unwrap_or(0.0);
            let c_zb = q_opt(cand.fields.get("z_bottom"))
                .or_else(|| q_opt(cand.fields.get("depth")).map(|d| c_zt - d.abs()))
                .unwrap_or(-10.0);
            hist.push((c_lw, c_zt, c_zb));
        }
    }

    if hist.is_empty() {
        return None;
    }

    let mut cands: Vec<f64> = hist.iter().map(|&(lw, _, _)| lw).collect();
    cands.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    cands.dedup_by(|a, b| (*a - *b).abs() < 1e-6);

    for cand_lw in cands {
        let mut spans: Vec<(f64, f64)> = hist
            .iter()
            .filter(|&&(lw, _, _)| lw <= cand_lw + 1e-6)
            .map(|&(_, zt, zb)| (zb.min(zt), zt.max(zb)))
            .collect();
        spans.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        let mut covered_hi = target_lo;
        for (lo, hi) in spans {
            if hi < target_lo - 1e-4 {
                continue;
            }
            if lo > covered_hi + 1e-4 {
                break;
            }
            if hi > covered_hi {
                covered_hi = hi;
            }
            if covered_hi >= target_hi - 1e-4 {
                return Some(cand_lw);
            }
        }
    }
    None
}

/// Compute exact maximum outside radial stock overhang (mm) between raw/live stock and
/// `contour + leave_wall`, capped by explicit `radial_stock` if given.
pub fn profile_outside_overhang_mm(
    prog: &ExpandedProgram,
    setup: Option<&ExpandedSetup>,
    op: &ExpandedOp,
    prev_cleared_lw: Option<f64>,
) -> f64 {
    if op.kind != "profile_outside" {
        return 0.0;
    }
    let leave_w = q_opt(op.fields.get("leave_wall")).unwrap_or(0.0).max(0.0);
    let explicit_rs = q_opt(op.fields.get("radial_stock")).filter(|&v| v >= 0.0);
    let strategy = parse_profile_strategy(op.fields.get("strategy")).unwrap_or(ProfileStrategy::Auto);
    let cname_opt = op.fields.get("contour").and_then(EvalVal::as_str);

    if let (Some(st), Some(cn)) = (setup, cname_opt) {
        if contour_is_pocket_island_in_setup(st, cn) {
            return 0.0;
        }
    }

    if let Some(prev_lw) = prev_cleared_lw {
        let live = (prev_lw - leave_w).max(0.0);
        return explicit_rs.map_or(live, |rs| live.min(rs));
    }

    let stock_box = setup
        .and_then(|st| resolve_setup_stock_box_2d(prog, st, None))
        .or_else(|| match prog.stock.get("size") {
            Some(EvalVal::Tuple(t)) if t.len() >= 2 => {
                let sx = t[0].as_qty().map(|q| q.value).unwrap_or(0.0);
                let sy = t[1].as_qty().map(|q| q.value).unwrap_or(0.0);
                if sx > 0.1 && sy > 0.1 {
                    Some(StockBox2D {
                        x_min: -sx * 0.5,
                        x_max: sx * 0.5,
                        y_min: -sy * 0.5,
                        y_max: sy * 0.5,
                    })
                } else {
                    None
                }
            }
            _ => None,
        });

    let Some(sb) = stock_box else {
        return explicit_rs.unwrap_or(0.0);
    };
    let Some(cont) = cname_opt.and_then(|n| prog.contours.get(n)) else {
        return explicit_rs.unwrap_or(0.0);
    };
    if contour_is_pre_offset(cont) {
        return explicit_rs.unwrap_or(0.0);
    }

    let sx = (sb.x_max - sb.x_min).abs();
    let sy = (sb.y_max - sb.y_min).abs();
    let (sides_all, sides_mask) = parse_profile_outside_sides_mask(op);
    let is_cyl_stock = prog
        .stock
        .get("orientation")
        .and_then(EvalVal::as_str)
        .is_some_and(|o| o == "spindle_axis_along_x")
        || prog
            .stock
            .get("form")
            .and_then(EvalVal::as_str)
            .is_some_and(|f| matches!(f, "round_bar" | "cylinder" | "cylinder_x"));
    let axis_aligned = op.transform.b.abs() < 1e-6 && op.transform.c.abs() < 1e-6;

    let mut raw_max_over = 0.0_f64;
    let mut matched_primitive = false;
    for it in &cont.items {
        if it.kind == "rect" && axis_aligned {
            matched_primitive = true;
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let (w, h) = tuple_xy(it.fields.get("size")).unwrap_or((0.0, 0.0));
            let (wcx, wcy) = op.transform.apply_xy(cx, cy);
            let w_world = w * op.transform.a.abs();
            let h_world = h * op.transform.d.abs();
            if w_world < sx * 0.5
                && h_world < sy * 0.5
                && strategy != ProfileStrategy::Hem
                && explicit_rs.is_none()
            {
                continue;
            }
            let cr = q_opt(op.fields.get("corner_rad"))
                .unwrap_or_else(|| q_or(it.fields.get("corner_rad"), 0.0))
                .max(0.0);
            let over_x_pos = (sb.x_max - (wcx + w_world * 0.5) - leave_w).max(0.0);
            let over_x_neg = ((wcx - w_world * 0.5) - sb.x_min - leave_w).max(0.0);
            let over_y_pos = (sb.y_max - (wcy + h_world * 0.5) - leave_w).max(0.0);
            let over_y_neg = ((wcy - h_world * 0.5) - sb.y_min - leave_w).max(0.0);

            if sides_all {
                let wall_over = over_x_pos
                    .max(over_x_neg)
                    .max(over_y_pos)
                    .max(over_y_neg);
                let hx_in = (w_world * 0.5 - cr).max(0.0);
                let hy_in = (h_world * 0.5 - cr).max(0.0);
                let corner_checks = [
                    ((sb.x_max - (wcx + hx_in)).max(0.0), (sb.y_max - (wcy + hy_in)).max(0.0)),
                    ((sb.x_max - (wcx + hx_in)).max(0.0), ((wcy - hy_in) - sb.y_min).max(0.0)),
                    (((wcx - hx_in) - sb.x_min).max(0.0), ((wcy - hy_in) - sb.y_min).max(0.0)),
                    (((wcx - hx_in) - sb.x_min).max(0.0), (sb.y_max - (wcy + hy_in)).max(0.0)),
                ];
                let corner_over = corner_checks
                    .into_iter()
                    .map(|(dx_c, dy_c)| (dx_c.hypot(dy_c) - (cr + leave_w)).max(0.0))
                    .fold(0.0_f64, f64::max);
                raw_max_over = raw_max_over.max(wall_over.max(corner_over));
            } else {
                let mut side_over = 0.0_f64;
                if sides_mask[0] {
                    side_over = side_over.max(over_y_neg);
                }
                if sides_mask[1] {
                    side_over = side_over.max(over_x_neg);
                }
                if sides_mask[2] {
                    side_over = side_over.max(over_y_pos);
                }
                if sides_mask[3] {
                    side_over = side_over.max(over_x_pos);
                }
                if cr > 0.01 {
                    let dx_c = ((sb.x_max - wcx) - (w_world * 0.5 - cr))
                        .max((wcx - sb.x_min) - (w_world * 0.5 - cr))
                        .max(0.0);
                    let dy_c = ((sb.y_max - wcy) - (h_world * 0.5 - cr))
                        .max((wcy - sb.y_min) - (h_world * 0.5 - cr))
                        .max(0.0);
                    let corner_over = (dx_c.hypot(dy_c) - (cr + leave_w)).max(0.0);
                    side_over = side_over.max(corner_over);
                }
                raw_max_over = raw_max_over.max(side_over);
            }
        } else if it.kind == "circle" {
            matched_primitive = true;
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let dia = q_or(it.fields.get("dia"), 20.0);
            let (wcx, wcy) = op.transform.apply_xy(cx, cy);
            let scale = op.transform.a.hypot(op.transform.c);
            let r = (dia * 0.5 * scale).max(0.5);
            if 2.0 * r < sx * 0.5
                && 2.0 * r < sy * 0.5
                && strategy != ProfileStrategy::Hem
                && explicit_rs.is_none()
            {
                continue;
            }
            let raw_over = if is_cyl_stock {
                let hx_raw = sx * 0.5;
                let hy_raw = sy * 0.5;
                (wcx.hypot(wcy) + hx_raw.max(hy_raw) - r).max(0.0)
            } else {
                let raw_corners = [
                    (sb.x_max, sb.y_max),
                    (sb.x_max, sb.y_min),
                    (sb.x_min, sb.y_min),
                    (sb.x_min, sb.y_max),
                ];
                let max_corner_dist = raw_corners
                    .into_iter()
                    .map(|(rx, ry)| (rx - wcx).hypot(ry - wcy))
                    .fold(0.0_f64, f64::max);
                (max_corner_dist - r).max(0.0)
            };
            raw_max_over = raw_max_over.max((raw_over - leave_w).max(0.0));
        }
    }

    if !matched_primitive {
        if let Some(poly) = contour_to_polygon(cont) {
            let poly_world: Vec<(f64, f64)> = poly
                .into_iter()
                .map(|(x, y)| op.transform.apply_xy(x, y))
                .collect();
            if let Some((x0, x1, y0, y1)) = polygon_bounds(&poly_world) {
                let w = x1 - x0;
                let h = y1 - y0;
                let stock_area = (sx * sy).max(1.0);
                let is_outer_footprint = (w >= sx * 0.65 && h >= sy * 0.65)
                    || (w * h >= stock_area * 0.50)
                    || strategy == ProfileStrategy::Hem
                    || explicit_rs.is_some();
                if is_outer_footprint && poly_world.len() >= 3 {
                    let dist_to_poly_boundary = |px: f64, py: f64| -> f64 {
                        let mut best_sq = f64::INFINITY;
                        let n = poly_world.len();
                        for i in 0..n {
                            let (ax, ay) = poly_world[i];
                            let (bx, by) = poly_world[(i + 1) % n];
                            let dx = bx - ax;
                            let dy = by - ay;
                            let len_sq = dx * dx + dy * dy;
                            let t = if len_sq > 1e-12 {
                                (((px - ax) * dx + (py - ay) * dy) / len_sq).clamp(0.0, 1.0)
                            } else {
                                0.0
                            };
                            let cx = ax + t * dx;
                            let cy = ay + t * dy;
                            let d_sq = (px - cx) * (px - cx) + (py - cy) * (py - cy);
                            if d_sq < best_sq {
                                best_sq = d_sq;
                            }
                        }
                        best_sq.sqrt()
                    };
                    let mut max_d = 0.0_f64;
                    let steps = 12usize;
                    let cyl_r = (sx * 0.5).max(sy * 0.5);
                    for iy in 0..=steps {
                        let fy = (iy as f64) / (steps as f64);
                        let py = sb.y_min + (sb.y_max - sb.y_min) * fy;
                        for ix in 0..=steps {
                            let fx = (ix as f64) / (steps as f64);
                            let px = sb.x_min + (sb.x_max - sb.x_min) * fx;
                            if is_cyl_stock && px.hypot(py) > cyl_r + 1e-6 {
                                continue;
                            }
                            if !point_inside_polygon((px, py), &poly_world) {
                                max_d = max_d.max(dist_to_poly_boundary(px, py));
                            }
                        }
                    }
                    raw_max_over = (max_d - leave_w).max(0.0);
                }
            }
        }
    }

    match explicit_rs {
        Some(rs) if raw_max_over > 1e-4 => raw_max_over.min(rs),
        Some(rs) => rs,
        None => raw_max_over,
    }
}

/// Returns `true` when `auto_params` should select Deep-Flute HEM Outside-In Peeling for this
/// `profile_outside` op.
pub fn should_auto_hem_profile_outside(
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    tdia: f64,
    cut_span_z: Option<f64>,
    outer_overhang_mm: f64,
) -> bool {
    if op.kind != "profile_outside" || tdia <= 0.5 || !tool_is_solid_endmill(tool) {
        return false;
    }
    let strategy = parse_profile_strategy(op.fields.get("strategy")).unwrap_or(ProfileStrategy::Auto);
    if strategy == ProfileStrategy::Conventional {
        return false;
    }
    let explicit_ae_frac = op.fields.get("step_over").and_then(EvalVal::as_qty).and_then(|q| {
        match q.dimension {
            Dimension::Percent => Some(q.value / 100.0),
            Dimension::Length => Some(q.value / tdia.max(0.5)),
            _ => None,
        }
    });
    match strategy {
        ProfileStrategy::Hem => explicit_ae_frac.is_none_or(|f| f <= 0.25 + 1e-6),
        ProfileStrategy::Auto => {
            // Critical finishing-skim guard: thin wall skims (<= 0.15*D) stay clean single-pass finish!
            if outer_overhang_mm <= 0.15 * tdia + 1e-6 {
                return false;
            }
            let is_thick_axial =
                cut_span_z.is_some_and(|z| z >= 3.0 - 1e-6 && z >= 0.40 * tdia - 1e-6);
            let has_substantial_stock = outer_overhang_mm >= 0.25 * tdia - 1e-6;
            is_thick_axial
                && has_substantial_stock
                && explicit_ae_frac.is_none_or(|f| f <= 0.22 + 1e-6)
        }
        ProfileStrategy::Conventional => false,
    }
}

/// Resolved Deep-Flute HEM Outside-In Peel configuration for a solid-endmill `profile_outside` op.
#[derive(Debug, Clone, Copy)]
pub struct HemProfileOutsideConfig {
    pub strategy: ProfileStrategy,
    pub effective_ae_mm: f64,
    pub outer_overhang_mm: f64,
    pub chip_thinning: bool,
    pub rct_factor: f64,
    pub max_feed_mm_min: f64,
    pub linear_cut_feed: f64,
    pub reposition_feed: f64,
    pub reentry_feed: f64,
}

/// Resolve Deep-Flute HEM Outside-In Peel configuration for a `profile_outside` op when active.
///
/// Active for solid endmills when `strategy != conventional` AND:
/// - `strategy == hem` (with radial engagement `<= 45% D`), OR
/// - `strategy == auto` with substantial outer radial stock (`>= 0.25*D`, never finishing skims
///   `<= 0.15*D`), low radial step-over (`ae <= 22% D`), and deep axial engagement (`ap >= 0.40*D`
///   and `cut_span_z >= 3.0mm`).
#[allow(clippy::too_many_arguments)]
pub fn resolve_hem_profile_outside_config(
    prog: &ExpandedProgram,
    setup: Option<&ExpandedSetup>,
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    nominal_feed: f64,
    resolved_rpm: Option<f64>,
    prev_cleared_lw: Option<f64>,
) -> Option<HemProfileOutsideConfig> {
    if op.kind != "profile_outside" || !tool_is_solid_endmill(tool) {
        return None;
    }
    let strategy = parse_profile_strategy(op.fields.get("strategy")).unwrap_or(ProfileStrategy::Auto);
    if strategy == ProfileStrategy::Conventional {
        return None;
    }
    let tdia = q_or(tool.get("dia"), 12.0).max(0.5);
    let z_top = q_or(op.fields.get("z_top"), 0.0);
    let z_bot = q_opt(op.fields.get("z_bottom"))
        .or_else(|| q_opt(op.fields.get("depth")).map(|d| z_top - d.abs()))
        .unwrap_or(-10.0);
    let cut_span_z = (z_top - z_bot).abs();
    let step_down = q_or(op.fields.get("step_down"), cut_span_z.max(0.1)).max(0.1);
    let actual_max_ap = step_down.min(cut_span_z.max(0.1));

    let outer_overhang_mm = profile_outside_overhang_mm(prog, setup, op, prev_cleared_lw);
    let hem_default_pct = profile_outside_hem_default_ae_pct(&prog.material);

    let effective_ae_mm = match op.fields.get("step_over").and_then(EvalVal::as_qty) {
        Some(q) if q.dimension == Dimension::Percent => {
            (tdia * (q.value.clamp(5.0, 95.0) / 100.0)).max(0.2)
        }
        Some(q) if q.dimension == Dimension::Length => q.value.clamp(0.2, tdia * 0.95),
        _ => {
            if strategy == ProfileStrategy::Hem {
                (tdia * (hem_default_pct / 100.0)).max(0.2)
            } else {
                // Without explicit/auto step_over under `auto`, conventional outer roughing defaults
                // to 25% (stainless) / 35% (steel) / 45% (aluminum) — never falsely activates HEM.
                let env = crate::turning_geom::material_cutting_envelope(&prog.material);
                let mech = crate::turning_geom::material_mechanics(&prog.material);
                let conv_frac = if env.work_hardening {
                    0.25
                } else if mech.name.contains("Steel") || mech.name.contains("Iron") {
                    0.35
                } else {
                    0.45
                };
                (tdia * conv_frac).max(0.2)
            }
        }
    };

    let active = match strategy {
        ProfileStrategy::Hem => effective_ae_mm <= tdia * 0.45 + 1e-6,
        ProfileStrategy::Auto => {
            outer_overhang_mm >= tdia * 0.25 - 1e-6
                && effective_ae_mm <= tdia * 0.22 + 1e-6
                && actual_max_ap >= tdia * 0.40 - 1e-6
                && cut_span_z >= 3.0 - 1e-6
        }
        ProfileStrategy::Conventional => false,
    };
    if !active {
        return None;
    }

    let chip_thinning = op
        .fields
        .get("chip_thinning")
        .and_then(EvalVal::as_bool)
        .unwrap_or(true);
    let rct_factor = if chip_thinning {
        compute_rct_factor(effective_ae_mm, tdia)
    } else {
        1.0
    };
    let max_feed_mm_min = resolve_max_feed_mm_min(prog, tool, resolved_rpm);
    let linear_cut_feed =
        (((nominal_feed * rct_factor).min(max_feed_mm_min)) * 10.0).round() / 10.0;
    let max_feed_cap = max_feed_mm_min.min(6000.0);
    let reposition_feed = (((nominal_feed * 3.0)
        .max(linear_cut_feed * 1.5)
        .max(3000.0)
        .min(max_feed_cap))
        * 10.0)
        .round()
        / 10.0;
    let reentry_feed = ((nominal_feed.max(400.0).min(max_feed_mm_min).min(2500.0)) * 10.0).round() / 10.0;

    Some(HemProfileOutsideConfig {
        strategy,
        effective_ae_mm,
        outer_overhang_mm,
        chip_thinning,
        rct_factor,
        max_feed_mm_min,
        linear_cut_feed,
        reposition_feed,
        reentry_feed,
    })
}

/// Returns `true` when `tool` is an indexable face mill / shell mill / fly cutter (not a solid endmill).
pub fn tool_is_indexable_face_mill(tool: &HashMap<String, EvalVal>) -> bool {
    let ttype = tool
        .get("type")
        .and_then(EvalVal::as_str)
        .unwrap_or("")
        .to_ascii_lowercase();
    let mat = tool
        .get("material")
        .and_then(EvalVal::as_str)
        .unwrap_or("")
        .to_ascii_lowercase();
    matches!(
        ttype.as_str(),
        "face_mill" | "shell_mill" | "fly_cutter" | "indexable_end_mill"
    ) || mat.contains("indexable")
}

/// Returns `true` when `tool` is a solid endmill suitable for deep-flute HEM side-facing.
pub fn tool_is_solid_endmill(tool: &HashMap<String, EvalVal>) -> bool {
    if tool_is_indexable_face_mill(tool) {
        return false;
    }
    let ttype = tool
        .get("type")
        .and_then(EvalVal::as_str)
        .unwrap_or("")
        .to_ascii_lowercase();
    matches!(
        ttype.as_str(),
        "flat_end_mill"
            | "flat_endmill"
            | "roughing_end_mill"
            | "roughing_endmill"
            | "bull_nose_end_mill"
            | "bullnose_end_mill"
            | "bullnose_endmill"
            | "ball_end_mill"
            | "ball_endmill"
            | "end_mill"
    )
}

/// Returns `true` when `auto_params` should select Deep-Flute HEM Side-Facing for this `face_mill` op.
pub fn should_auto_hem_face_mill(
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    tdia: f64,
    cut_span_z: Option<f64>,
) -> bool {
    if op.kind != "face_mill" || tdia <= 0.5 || !tool_is_solid_endmill(tool) {
        return false;
    }
    let flute_len = q_opt(tool.get("flute_len")).unwrap_or(tdia * 2.0);
    if flute_len < 1.5 * tdia - 1e-6 {
        return false;
    }
    let strategy = parse_face_mill_strategy(op.fields.get("strategy")).unwrap_or(FaceMillStrategy::Auto);
    if strategy == FaceMillStrategy::Conventional {
        return false;
    }
    let explicit_ae_frac = op.fields.get("step_over").and_then(EvalVal::as_qty).and_then(|q| {
        match q.dimension {
            Dimension::Percent => Some(q.value / 100.0),
            Dimension::Length => Some(q.value / tdia.max(0.5)),
            _ => None,
        }
    });
    match strategy {
        FaceMillStrategy::Hem => explicit_ae_frac.is_none_or(|f| f <= 0.25 + 1e-6),
        FaceMillStrategy::Auto => {
            let is_thick_stock =
                cut_span_z.is_some_and(|z| z >= 3.0 - 1e-6 && z >= 0.30 * tdia - 1e-6);
            is_thick_stock && explicit_ae_frac.is_none_or(|f| f <= 0.20 + 1e-6)
        }
        FaceMillStrategy::Conventional => false,
    }
}

/// Resolved Deep-Flute HEM Side-Facing configuration for a solid-endmill `face_mill` operation.
#[derive(Debug, Clone, Copy)]
pub struct HemFaceMillConfig {
    pub strategy: FaceMillStrategy,
    pub effective_ae_mm: f64,
    pub micro_lift_mm: f64,
    pub rct_factor: f64,
    pub max_feed_mm_min: f64,
    pub linear_cut_feed: f64,
    pub reposition_feed: f64,
    pub reentry_feed: f64,
}

/// Default micro-lift (mm) for HEM side-facing open-air return strokes.
pub const DEFAULT_HEM_FACE_MICRO_LIFT_MM: f64 = 0.3;

/// Resolve HEM Side-Facing configuration for a `face_mill` operation when active.
///
/// Active for solid endmills (never indexable face/shell/fly mills) when `strategy != conventional`
/// AND either `strategy == hem` (with radial engagement <= 45% D) OR low-ae deep-flute facing
/// (`ae <= 22% D` and `ap >= 0.35 * D`, or thick stock `>= 3.0mm` with `ap >= 2.5mm`).
pub fn resolve_hem_face_mill_config(
    prog: &ExpandedProgram,
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    nominal_feed: f64,
    resolved_rpm: Option<f64>,
) -> Option<HemFaceMillConfig> {
    if op.kind != "face_mill" || !tool_is_solid_endmill(tool) {
        return None;
    }
    let strategy = parse_face_mill_strategy(op.fields.get("strategy")).unwrap_or(FaceMillStrategy::Auto);
    if strategy == FaceMillStrategy::Conventional {
        return None;
    }
    let tdia = q_or(tool.get("dia"), 12.0).max(0.5);
    let flute_len = q_opt(tool.get("flute_len")).unwrap_or(tdia * 2.0);
    if flute_len < 1.5 * tdia - 1e-6 && strategy != FaceMillStrategy::Hem {
        return None;
    }
    let from_z = q_or(op.fields.get("from_z"), 1.0);
    let to_z = q_or(op.fields.get("to_z"), 0.0);
    let cut_span_z = (from_z - to_z).abs();
    let step_down = q_or(op.fields.get("step_down"), cut_span_z.min(1.0)).max(0.1);
    let actual_max_ap = step_down.min(cut_span_z.max(0.1));

    let effective_ae_mm = match op.fields.get("step_over").and_then(EvalVal::as_qty) {
        Some(q) if q.dimension == Dimension::Percent => {
            (tdia * (q.value.clamp(5.0, 95.0) / 100.0)).max(0.2)
        }
        Some(q) if q.dimension == Dimension::Length => q.value.clamp(0.2, tdia * 0.95),
        _ => {
            if strategy == FaceMillStrategy::Hem {
                (tdia * 0.15).max(0.2)
            } else {
                (tdia * 0.75).max(0.2)
            }
        }
    };

    let active = match strategy {
        FaceMillStrategy::Hem => effective_ae_mm <= tdia * 0.45 + 1e-6,
        FaceMillStrategy::Auto => {
            effective_ae_mm <= tdia * 0.22 + 1e-6
                && (actual_max_ap >= tdia * 0.35 - 1e-6
                    || (cut_span_z >= 3.0 - 1e-6 && actual_max_ap >= 2.5 - 1e-6))
        }
        FaceMillStrategy::Conventional => false,
    };
    if !active {
        return None;
    }

    let rct_factor = compute_rct_factor(effective_ae_mm, tdia);
    let max_feed_mm_min = resolve_max_feed_mm_min(prog, tool, resolved_rpm);
    let linear_cut_feed =
        (((nominal_feed * rct_factor).min(max_feed_mm_min)) * 10.0).round() / 10.0;
    let max_feed_cap = max_feed_mm_min.min(6000.0);
    let reposition_feed = (((nominal_feed * 3.0)
        .max(linear_cut_feed * 1.5)
        .max(3000.0)
        .min(max_feed_cap))
        * 10.0)
        .round()
        / 10.0;
    let reentry_feed = ((nominal_feed.max(400.0).min(max_feed_mm_min).min(2500.0)) * 10.0).round() / 10.0;

    Some(HemFaceMillConfig {
        strategy,
        effective_ae_mm,
        micro_lift_mm: DEFAULT_HEM_FACE_MICRO_LIFT_MM,
        rct_factor,
        max_feed_mm_min,
        linear_cut_feed,
        reposition_feed,
        reentry_feed,
    })
}

/// Setup-space 2D stock X/Y bounds.
#[derive(Debug, Clone, Copy)]
pub struct StockBox2D {
    pub x_min: f64,
    pub x_max: f64,
    pub y_min: f64,
    pub y_max: f64,
}

impl StockBox2D {
    pub fn contains_pt(&self, p: (f64, f64), margin: f64) -> bool {
        p.0 >= self.x_min - margin
            && p.0 <= self.x_max + margin
            && p.1 >= self.y_min - margin
            && p.1 <= self.y_max + margin
    }
}

/// Which stock X/Y faces a pocket boundary reaches or extends beyond.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct OpenEdges {
    pub neg_x: bool,
    pub pos_x: bool,
    pub neg_y: bool,
    pub pos_y: bool,
}

impl OpenEdges {
    pub fn any(self) -> bool {
        self.neg_x || self.pos_x || self.neg_y || self.pos_y
    }
}

/// Parsed `open_sides` specification on a `pocket` operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OpenSidesSpec {
    Auto,
    Explicit(OpenEdges),
}

/// Parse optional `open_sides` field on a `pocket` operation.
///
/// Accepts:
/// - omitted or `auto` -> automatic detection against raw stock faces (within 0.5mm)
/// - `none` / `closed` / `[]` -> explicitly closed pocket
/// - `["+x"]`, `["+x", "+y"]`, `"+x"`, etc. -> explicit open stock side(s)
pub fn parse_open_sides(val: Option<&EvalVal>) -> Result<OpenSidesSpec, String> {
    let Some(v) = val else {
        return Ok(OpenSidesSpec::Auto);
    };
    let apply_side = |edges: &mut OpenEdges, raw: &str| -> Result<(), String> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "+x" | "x+" | "pos_x" | "right" => {
                edges.pos_x = true;
                Ok(())
            }
            "-x" | "x-" | "neg_x" | "left" => {
                edges.neg_x = true;
                Ok(())
            }
            "+y" | "y+" | "pos_y" | "rear" | "back" => {
                edges.pos_y = true;
                Ok(())
            }
            "-y" | "y-" | "neg_y" | "front" => {
                edges.neg_y = true;
                Ok(())
            }
            other => Err(other.to_string()),
        }
    };
    if let Some(s) = v.as_str() {
        let lower = s.trim().to_ascii_lowercase();
        if lower == "auto" {
            return Ok(OpenSidesSpec::Auto);
        }
        if matches!(lower.as_str(), "none" | "closed") {
            return Ok(OpenSidesSpec::Explicit(OpenEdges::default()));
        }
        let mut edges = OpenEdges::default();
        apply_side(&mut edges, s)?;
        return Ok(OpenSidesSpec::Explicit(edges));
    }
    if let EvalVal::List(items) = v {
        let mut edges = OpenEdges::default();
        for it in items {
            let Some(s) = it.as_str() else {
                return Err("<non-string entry>".to_string());
            };
            apply_side(&mut edges, s)?;
        }
        return Ok(OpenSidesSpec::Explicit(edges));
    }
    Err("<invalid value>".to_string())
}

/// Resolved adaptive/HEM pocket configuration.
#[derive(Debug, Clone, Copy)]
pub struct AdaptivePocketConfig {
    pub strategy: PocketStrategy,
    pub effective_ae_mm: f64,
    pub micro_lift_mm: f64,
    pub wall_backoff_mm: f64,
    pub chip_thinning: bool,
    pub rct_factor: f64,
    pub max_feed_mm_min: f64,
    pub linear_cut_feed: f64,
    pub reposition_feed: f64,
    pub reentry_feed: f64,
}

/// Compute radial chip-thinning (RCT) feed multiplier when `ae < 0.5 * tdia`.
///
/// Exact formula: `1 / sqrt(1 - (1 - 2*ae/D)^2)`, safely capped at `<= 1.6x`.
pub fn compute_rct_factor(ae_mm: f64, tdia: f64) -> f64 {
    if tdia <= 1e-6 || ae_mm <= 1e-6 || ae_mm >= 0.5 * tdia {
        return 1.0;
    }
    let u = 1.0 - (2.0 * ae_mm / tdia);
    let sin_theta = (1.0 - u * u).max(1e-6).sqrt();
    (1.0 / sin_theta).clamp(1.0, MAX_RCT_FACTOR)
}

/// Convert `max_engagement` (Angle or Percent) into maximum radial engagement `ae` in mm.
pub fn max_engagement_to_ae_mm(val: Option<&EvalVal>, tdia: f64) -> Option<f64> {
    let q = val?.as_qty()?;
    if q.value <= 0.0 || tdia <= 0.1 {
        return None;
    }
    match q.dimension {
        Dimension::Percent => Some((tdia * q.value.clamp(2.0, 100.0) / 100.0).max(0.1)),
        Dimension::Angle => {
            let theta = q.value.clamp(5.0, 180.0).to_radians();
            let ae = 0.5 * tdia * (1.0 - theta.cos());
            Some(ae.max(0.1))
        }
        _ => None,
    }
}

/// Resolve setup-space 2D stock polygon vertices in ClearNC's internal unshifted frame
/// when `stock` is a 2D extruded polygon (`stock { form: polygon, points: [...] }` or `contour:`).
///
/// Returns `None` for rectangular block or cylindrical stock so classic rectangular open-pocket
/// behavior stays byte-for-byte identical.
pub fn resolve_setup_stock_polygon_2d(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    setup_rot: Option<Mat3i>,
) -> Option<Vec<(f64, f64)>> {
    if prog.stock.contains_key("size") {
        return None;
    }
    let raw_pts: Vec<(f64, f64)> = if let Some(cname) = prog.stock.get("contour").and_then(EvalVal::as_str) {
        let c = prog.contours.get(cname)?;
        contour_to_polygon(c)?
    } else if prog.stock.contains_key("points") || prog.stock.contains_key("vertices") {
        let raw = prog.stock.get("points").or_else(|| prog.stock.get("vertices"));
        let verts = crate::geom2d::parse_eval_vertices(raw, prog.stock.get("bulges"));
        crate::geom2d::tessellate_loop(&verts, crate::geom2d::DEFAULT_ARC_SEGS)
    } else {
        return None;
    };
    let mut pts = raw_pts;
    if pts.len() > 2 {
        let first = pts[0];
        if let Some(&last) = pts.last() {
            if (first.0 - last.0).hypot(first.1 - last.1) < 1e-6 {
                pts.pop();
            }
        }
    }
    if pts.len() < 3 {
        return None;
    }
    let rot = setup_rot.unwrap_or_else(|| {
        let resolved_oris = crate::motion::resolve_setup_orientations(&prog.setups);
        resolved_oris
            .iter()
            .find(|o| o.setup_index == setup.index)
            .map(|o| o.rot)
            .unwrap_or_else(|| crate::motion::default_rotation_for_axis(&setup.orientation))
    });
    let is_identity_xy = rot[0] == [1, 0, 0] && rot[1] == [0, 1, 0] && rot[2] == [0, 0, 1];
    if !is_identity_xy {
        // Only project XY directly when setup Z remains aligned with ±canonical Z;
        // side-on 90° setups view the extruded thickness rectangle rather than the 2D polygon profile.
        if rot[2][2].abs() != 1 {
            return None;
        }
        let rot_inv = crate::motion::mat3i_transpose(rot);
        for p in &mut pts {
            let v = crate::motion::mat3i_apply_f64(rot_inv, [p.0, p.1, 0.0]);
            *p = (v[0], v[1]);
        }
    }
    Some(pts)
}

/// Signed outside clearance (mm) from `pt` to a 2D stock polygon:
/// `> 0` when `pt` is strictly outside the stock polygon, `< 0` when inside.
#[inline]
pub fn stock_polygon_outside_clearance(pt: (f64, f64), stock_poly: &[(f64, f64)]) -> f64 {
    -signed_dist_poly_world(pt, stock_poly)
}

/// Compute signed 2× area of a 2D polygon (`> 0` = CCW, `< 0` = CW).
fn polygon_signed_area2(poly: &[(f64, f64)]) -> f64 {
    let n = poly.len();
    if n < 3 {
        return 0.0;
    }
    let mut acc = 0.0;
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        acc += a.0 * b.1 - b.0 * a.1;
    }
    acc
}

/// Unit outward normal for edge `a -> b` given polygon orientation (`is_ccw`).
#[inline]
fn edge_outward_normal(a: (f64, f64), b: (f64, f64), is_ccw: bool) -> Option<(f64, f64)> {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let len = dx.hypot(dy);
    if len <= 1e-6 {
        return None;
    }
    if is_ccw {
        Some((dy / len, -dx / len))
    } else {
        Some((-dy / len, dx / len))
    }
}

/// True when every sample along segment `a -> b` lies on or outside `stock_poly` (within `tol`).
fn segment_on_or_outside_stock_poly(
    a: (f64, f64),
    b: (f64, f64),
    stock_poly: &[(f64, f64)],
    tol: f64,
) -> bool {
    for k in 0..=4 {
        let t = (k as f64) * 0.25;
        let p = (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t);
        if signed_dist_poly_world(p, stock_poly) > tol {
            return false;
        }
    }
    true
}

/// Resolve setup-space 2D stock X/Y bounding box in ClearNC's internal stock-center frame
/// `[-sx/2, +sx/2] × [-sy/2, +sy/2]` (accounting for setup orientation via `setup_rot`).
///
/// All pre-shift `mill_3axis` toolpath generators (`adaptive_mill`, `compiler_mill3`),
/// validators, and unshifted `gouge_verify` checks operate on contours in this internal
/// stock-center frame; `Mill3DatumFrame::shift_move_in_place()` is the single source of truth
/// for translating final moves into the active G54/G55/G56/G57 corner/edge work coordinate frame.
pub fn resolve_setup_stock_box_2d(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    setup_rot: Option<Mat3i>,
) -> Option<StockBox2D> {
    if let Some((sx, sy, _)) = crate::motion::setup_stock_dims(prog, setup, setup_rot) {
        return Some(StockBox2D {
            x_min: -sx * 0.5,
            x_max: sx * 0.5,
            y_min: -sy * 0.5,
            y_max: sy * 0.5,
        });
    }
    if let Some(poly) = resolve_setup_stock_polygon_2d(prog, setup, setup_rot) {
        if let Some((x_min, x_max, y_min, y_max)) = polygon_bounds(&poly) {
            return Some(StockBox2D {
                x_min,
                x_max,
                y_min,
                y_max,
            });
        }
    }
    if let Some(EvalVal::List(_)) = prog
        .stock
        .get("points")
        .or_else(|| prog.stock.get("vertices"))
    {
        let verts = crate::geom2d::parse_eval_vertices(
            prog.stock.get("points").or_else(|| prog.stock.get("vertices")),
            prog.stock.get("bulges"),
        );
        let poly = crate::geom2d::tessellate_loop(&verts, crate::geom2d::DEFAULT_ARC_SEGS);
        if let Some((x_min, x_max, y_min, y_max)) = polygon_bounds(&poly) {
            return Some(StockBox2D {
                x_min,
                x_max,
                y_min,
                y_max,
            });
        }
    }
    None
}

/// World-space bounding box of a contour under `tf`.
fn contour_world_bounds(cont: &EvaluatedContour, tf: &Transform2D) -> Option<(f64, f64, f64, f64)> {
    let poly = contour_to_polygon(cont)?;
    if poly.is_empty() {
        return None;
    }
    let wpts: Vec<(f64, f64)> = poly.into_iter().map(|(x, y)| tf.apply_xy(x, y)).collect();
    polygon_bounds(&wpts)
}

/// Detect whether a pocket boundary extends to or past any stock X/Y face (open edge).
pub fn detect_open_pocket(
    cont: &EvaluatedContour,
    tf: &Transform2D,
    stock: StockBox2D,
    tdia: f64,
    leave_w: f64,
) -> OpenEdges {
    let Some((bx0, bx1, by0, by1)) = contour_world_bounds(cont, tf) else {
        return OpenEdges::default();
    };
    // Pocket must overlap the stock in XY to be considered an open pocket on the stock
    if bx1 <= stock.x_min + 0.5
        || bx0 >= stock.x_max - 0.5
        || by1 <= stock.y_min + 0.5
        || by0 >= stock.y_max - 0.5
    {
        return OpenEdges::default();
    }
    let min_span = tdia + 2.0 * leave_w + 0.1;
    let span_x = bx1 - bx0;
    let span_y = by1 - by0;
    let touches_neg_x = bx0 <= stock.x_min + OPEN_FACE_TOL_MM;
    let touches_pos_x = bx1 >= stock.x_max - OPEN_FACE_TOL_MM;
    let touches_neg_y = by0 <= stock.y_min + OPEN_FACE_TOL_MM;
    let touches_pos_y = by1 >= stock.y_max - OPEN_FACE_TOL_MM;
    let mut open = OpenEdges::default();
    if touches_neg_x && (touches_neg_y || touches_pos_y || span_y >= min_span) {
        open.neg_x = true;
    }
    if touches_pos_x && (touches_neg_y || touches_pos_y || span_y >= min_span) {
        open.pos_x = true;
    }
    if touches_neg_y && (touches_neg_x || touches_pos_x || span_x >= min_span) {
        open.neg_y = true;
    }
    if touches_pos_y && (touches_neg_x || touches_pos_x || span_x >= min_span) {
        open.pos_y = true;
    }
    open
}

/// Detect whether a pocket boundary extends to or past any stock X/Y face or sloped polygon stock edge.
pub fn detect_open_pocket_with_poly(
    cont: &EvaluatedContour,
    tf: &Transform2D,
    stock: StockBox2D,
    stock_poly: Option<&[(f64, f64)]>,
    tdia: f64,
    leave_w: f64,
) -> OpenEdges {
    let mut open = detect_open_pocket(cont, tf, stock, tdia, leave_w);
    let Some(spoly) = stock_poly else {
        return open;
    };
    let Some((bx0, bx1, by0, by1)) = contour_world_bounds(cont, tf) else {
        return open;
    };
    if bx1 <= stock.x_min + 0.5
        || bx0 >= stock.x_max - 0.5
        || by1 <= stock.y_min + 0.5
        || by0 >= stock.y_max - 0.5
    {
        return open;
    }
    let Some(raw_poly) = contour_to_polygon(cont) else {
        return open;
    };
    let mut world_poly: Vec<(f64, f64)> = raw_poly
        .into_iter()
        .map(|(lx, ly)| tf.apply_xy(lx, ly))
        .collect();
    if world_poly.len() > 2 {
        let first = world_poly[0];
        if let Some(&last) = world_poly.last() {
            if (first.0 - last.0).hypot(first.1 - last.1) < 1e-6 {
                world_poly.pop();
            }
        }
    }
    if world_poly.len() < 3 {
        return open;
    }
    let is_ccw = polygon_signed_area2(&world_poly) >= 0.0;
    let min_span = tdia + 2.0 * leave_w + 0.1;
    let mut total_open_len = 0.0;
    let mut dir_flags = OpenEdges::default();
    let n = world_poly.len();
    for i in 0..n {
        let a = world_poly[i];
        let b = world_poly[(i + 1) % n];
        let elen = (b.0 - a.0).hypot(b.1 - a.1);
        if elen <= 1e-4 {
            continue;
        }
        if segment_on_or_outside_stock_poly(a, b, spoly, OPEN_FACE_TOL_MM) {
            if let Some(nout) = edge_outward_normal(a, b, is_ccw) {
                total_open_len += elen;
                if nout.0 < -0.15 {
                    dir_flags.neg_x = true;
                }
                if nout.0 > 0.15 {
                    dir_flags.pos_x = true;
                }
                if nout.1 < -0.15 {
                    dir_flags.neg_y = true;
                }
                if nout.1 > 0.15 {
                    dir_flags.pos_y = true;
                }
            }
        }
    }
    if open.any() || total_open_len >= min_span {
        open.neg_x |= dir_flags.neg_x;
        open.pos_x |= dir_flags.pos_x;
        open.neg_y |= dir_flags.neg_y;
        open.pos_y |= dir_flags.pos_y;
    }
    open
}

/// Resolve active open sides for a `pocket` op, honoring explicit `open_sides: auto | [...]`.
pub fn resolve_open_pocket_edges(
    op: &ExpandedOp,
    cont: &EvaluatedContour,
    tf: &Transform2D,
    stock: StockBox2D,
    tdia: f64,
    leave_w: f64,
) -> OpenEdges {
    resolve_open_pocket_edges_with_poly(op, cont, tf, stock, None, tdia, leave_w)
}

/// Resolve active open sides for a `pocket` op against both `StockBox2D` and optional `stock_poly`.
pub fn resolve_open_pocket_edges_with_poly(
    op: &ExpandedOp,
    cont: &EvaluatedContour,
    tf: &Transform2D,
    stock: StockBox2D,
    stock_poly: Option<&[(f64, f64)]>,
    tdia: f64,
    leave_w: f64,
) -> OpenEdges {
    match parse_open_sides(op.fields.get("open_sides")) {
        Ok(OpenSidesSpec::Explicit(edges)) => edges,
        Ok(OpenSidesSpec::Auto) | Err(_) => {
            detect_open_pocket_with_poly(cont, tf, stock, stock_poly, tdia, leave_w)
        }
    }
}

/// Extrude open edges (including sloped polygon stock edges!) of `world_poly` outward by `ext`
/// while keeping all closed interior walls colinear and geometrically intact.
fn extrude_open_polygon_with_stock_poly(
    world_poly: &[(f64, f64)],
    stock: StockBox2D,
    spoly: &[(f64, f64)],
    open: OpenEdges,
    ext: f64,
) -> Option<Vec<(f64, f64)>> {
    let n = world_poly.len();
    if n < 3 {
        return None;
    }
    let (pbx0, pbx1, pby0, pby1) = polygon_bounds(world_poly)
        .unwrap_or((stock.x_min, stock.x_max, stock.y_min, stock.y_max));
    let ref_x_min = stock.x_min.max(pbx0);
    let ref_x_max = stock.x_max.min(pbx1);
    let ref_y_min = stock.y_min.max(pby0);
    let ref_y_max = stock.y_max.min(pby1);
    let is_ccw = polygon_signed_area2(world_poly) >= 0.0;

    let mut edge_open_normals: Vec<Option<(f64, f64)>> = Vec::with_capacity(n);
    let mut any_open_edge = false;
    for i in 0..n {
        let a = world_poly[i];
        let b = world_poly[(i + 1) % n];
        let axis_norm = if open.neg_x
            && a.0 <= ref_x_min + OPEN_FACE_TOL_MM
            && b.0 <= ref_x_min + OPEN_FACE_TOL_MM
        {
            Some((-1.0, 0.0))
        } else if open.pos_x
            && a.0 >= ref_x_max - OPEN_FACE_TOL_MM
            && b.0 >= ref_x_max - OPEN_FACE_TOL_MM
        {
            Some((1.0, 0.0))
        } else if open.neg_y
            && a.1 <= ref_y_min + OPEN_FACE_TOL_MM
            && b.1 <= ref_y_min + OPEN_FACE_TOL_MM
        {
            Some((0.0, -1.0))
        } else if open.pos_y
            && a.1 >= ref_y_max - OPEN_FACE_TOL_MM
            && b.1 >= ref_y_max + OPEN_FACE_TOL_MM - 2.0 * OPEN_FACE_TOL_MM
        {
            Some((0.0, 1.0))
        } else {
            None
        };
        let poly_norm = axis_norm.or_else(|| {
            if !segment_on_or_outside_stock_poly(a, b, spoly, OPEN_FACE_TOL_MM) {
                return None;
            }
            // When ±Y open faces are disabled (e.g. vise jaws gripping ±Y), do not open edges that cross beyond jaw Y limits
            if !open.neg_y && (a.1 < stock.y_min - OPEN_FACE_TOL_MM || b.1 < stock.y_min - OPEN_FACE_TOL_MM) {
                return None;
            }
            if !open.pos_y && (a.1 > stock.y_max + OPEN_FACE_TOL_MM || b.1 > stock.y_max + OPEN_FACE_TOL_MM) {
                return None;
            }
            let nout = edge_outward_normal(a, b, is_ccw)?;
            let dir_enabled = (nout.0 < -0.15 && open.neg_x)
                || (nout.0 > 0.15 && open.pos_x)
                || (nout.1 < -0.15 && open.neg_y)
                || (nout.1 > 0.15 && open.pos_y);
            dir_enabled.then_some(nout)
        });
        if poly_norm.is_some() {
            any_open_edge = true;
        }
        edge_open_normals.push(poly_norm);
    }
    if !any_open_edge {
        return None;
    }

    let mut ext_poly: Vec<(f64, f64)> = Vec::with_capacity(n + 12);
    let mut push_dedup = |p: (f64, f64)| {
        if ext_poly
            .last()
            .is_none_or(|&q| (p.0 - q.0).hypot(p.1 - q.1) > 1e-6)
        {
            ext_poly.push(p);
        }
    };

    for i in 0..n {
        let prev_idx = (i + n - 1) % n;
        let next_idx = (i + 1) % n;
        let u = world_poly[prev_idx];
        let v = world_poly[i];
        let w = world_poly[next_idx];
        match (edge_open_normals[prev_idx], edge_open_normals[i]) {
            (None, None) => {
                push_dedup(v);
            }
            (None, Some(n_next)) => {
                // Closed wall `u -> v` transitions into open edge: extend colinearly along `u -> v`
                // so the closed wall continues straight into open air without any corner kink!
                push_dedup(v);
                let dx = v.0 - u.0;
                let dy = v.1 - u.1;
                let len = dx.hypot(dy);
                let dir = if len > 1e-6 && (dx * n_next.0 + dy * n_next.1) >= -0.25 * len {
                    (dx / len, dy / len)
                } else {
                    n_next
                };
                let p_ext = (v.0 + dir.0 * ext, v.1 + dir.1 * ext);
                push_dedup(p_ext);
            }
            (Some(n_prev), None) => {
                // Open edge returns to closed wall `v -> w`: approach colinearly along `w -> v` into exact `v`!
                let dx = v.0 - w.0;
                let dy = v.1 - w.1;
                let len = dx.hypot(dy);
                let dir = if len > 1e-6 && (dx * n_prev.0 + dy * n_prev.1) >= -0.25 * len {
                    (dx / len, dy / len)
                } else {
                    n_prev
                };
                let p_ext = (v.0 + dir.0 * ext, v.1 + dir.1 * ext);
                push_dedup(p_ext);
                push_dedup(v);
            }
            (Some(n1), Some(n2)) => {
                let bx = n1.0 + n2.0;
                let by = n1.1 + n2.1;
                let blen = bx.hypot(by);
                if blen > 1e-4 {
                    let bdir = (bx / blen, by / blen);
                    let cos_half = (bdir.0 * n1.0 + bdir.1 * n1.1).max(0.45);
                    let dist = (ext / cos_half).min(2.2 * ext);
                    push_dedup((v.0 + bdir.0 * dist, v.1 + bdir.1 * dist));
                } else {
                    push_dedup((v.0 + n1.0 * ext, v.1 + n1.1 * ext));
                    push_dedup((v.0 + n2.0 * ext, v.1 + n2.1 * ext));
                }
            }
        }
    }
    if ext_poly.len() > 2 {
        let first = ext_poly[0];
        if let Some(&last) = ext_poly.last() {
            if (first.0 - last.0).hypot(first.1 - last.1) < 1e-6 {
                ext_poly.pop();
            }
        }
    }
    (ext_poly.len() >= 3).then_some(ext_poly)
}

/// Build an open-extended signed-distance query for a pocket boundary.
///
/// Closed walls enforce full `signed_dist_contour(pt, cont, tf) >= keep`, while open edges
/// that reach/cross a stock X/Y face are extended outward into open air so outside-in entry
/// and sweep-off passes never falsely trigger wall-gouge violations — while closed walls
/// adjacent to an open edge STILL strictly enforce wall clearance.
pub fn open_pocket_signed_dist(
    world_pt: (f64, f64),
    cont: &EvaluatedContour,
    tf: &Transform2D,
    stock: StockBox2D,
    open: OpenEdges,
    tdia: f64,
) -> Option<f64> {
    open_pocket_signed_dist_with_poly(world_pt, cont, tf, stock, None, open, tdia)
}

/// Polygon-stock-aware open-pocket signed distance query.
pub fn open_pocket_signed_dist_with_poly(
    world_pt: (f64, f64),
    cont: &EvaluatedContour,
    tf: &Transform2D,
    stock: StockBox2D,
    stock_poly: Option<&[(f64, f64)]>,
    open: OpenEdges,
    tdia: f64,
) -> Option<f64> {
    if !open.any() {
        return signed_dist_contour(world_pt, cont, tf);
    }
    let ext = (tdia * 2.5 + 12.0).max(20.0);

    if let Some(spoly) = stock_poly {
        if !(cont.items.len() == 1 && cont.items[0].kind == "rect") {
            let raw_poly = contour_to_polygon(cont)?;
            let mut world_poly: Vec<(f64, f64)> = raw_poly
                .into_iter()
                .map(|(lx, ly)| tf.apply_xy(lx, ly))
                .collect();
            if world_poly.len() > 2 {
                let first = world_poly[0];
                if let Some(&last) = world_poly.last() {
                    if (first.0 - last.0).hypot(first.1 - last.1) < 1e-6 {
                        world_poly.pop();
                    }
                }
            }
            if let Some(ext_poly) =
                extrude_open_polygon_with_stock_poly(&world_poly, stock, spoly, open, ext)
            {
                return Some(signed_dist_poly_world(world_pt, &ext_poly));
            }
        }
    }

    // Fast exact analytic extension for axis-aligned `rect` contours without rotation
    let is_axis_aligned = tf.b.abs() < 1e-6 && tf.c.abs() < 1e-6;
    if is_axis_aligned && cont.items.len() == 1 && cont.items[0].kind == "rect" {
        let it = &cont.items[0];
        let ang = q_or(it.fields.get("angle"), 0.0);
        if ang.abs() < 1e-6 {
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let (w, h) = tuple_xy(it.fields.get("size")).unwrap_or((0.0, 0.0));
            if w > 1e-6 && h > 1e-6 {
                let p0 = tf.apply_xy(cx - w * 0.5, cy - h * 0.5);
                let p1 = tf.apply_xy(cx + w * 0.5, cy + h * 0.5);
                let mut rx0 = p0.0.min(p1.0);
                let mut rx1 = p0.0.max(p1.0);
                let mut ry0 = p0.1.min(p1.1);
                let mut ry1 = p0.1.max(p1.1);
                let cr = q_or(it.fields.get("corner_rad"), 0.0).clamp(0.0, (w.min(h) * 0.5) - 1e-6);
                if open.neg_x {
                    rx0 = rx0.min(stock.x_min) - ext;
                }
                if open.pos_x {
                    rx1 = rx1.max(stock.x_max) + ext;
                }
                if open.neg_y {
                    ry0 = ry0.min(stock.y_min) - ext;
                }
                if open.pos_y {
                    ry1 = ry1.max(stock.y_max) + ext;
                }
                let ew = rx1 - rx0;
                let eh = ry1 - ry0;
                let ecx = 0.5 * (rx0 + rx1);
                let ecy = 0.5 * (ry0 + ry1);
                let qx = (world_pt.0 - ecx).abs() - (ew * 0.5 - cr);
                let qy = (world_pt.1 - ecy).abs() - (eh * 0.5 - cr);
                let out_d = qx.max(0.0).hypot(qy.max(0.0));
                let in_d = qx.max(qy).min(0.0);
                return Some(cr - (out_d + in_d));
            }
        }
    }

    // General contour (rounded rect, rotated rect, polygon, circle):
    // Classify edges as open ONLY when BOTH endpoints lie on/beyond the same open stock face,
    // and extrude ONLY open edges outward into open air so every closed or sloped wall edge
    // remains 100% geometrically intact (never distorting diagonal walls).
    let raw_poly = contour_to_polygon(cont)?;
    let mut world_poly: Vec<(f64, f64)> = raw_poly
        .into_iter()
        .map(|(lx, ly)| tf.apply_xy(lx, ly))
        .collect();
    if world_poly.len() > 2 {
        let first = world_poly[0];
        if let Some(&last) = world_poly.last() {
            if (first.0 - last.0).hypot(first.1 - last.1) < 1e-6 {
                world_poly.pop();
            }
        }
    }
    let n = world_poly.len();
    if n < 3 {
        return signed_dist_contour(world_pt, cont, tf);
    }

    #[derive(Clone, Copy, PartialEq, Eq)]
    enum OpenFace {
        None,
        NegX,
        PosX,
        NegY,
        PosY,
    }

    let (pbx0, pbx1, pby0, pby1) = polygon_bounds(&world_poly)
        .unwrap_or((stock.x_min, stock.x_max, stock.y_min, stock.y_max));
    let ref_x_min = stock.x_min.max(pbx0);
    let ref_x_max = stock.x_max.min(pbx1);
    let ref_y_min = stock.y_min.max(pby0);
    let ref_y_max = stock.y_max.min(pby1);

    let mut edge_faces = Vec::with_capacity(n);
    let mut any_open_edge = false;
    for i in 0..n {
        let a = world_poly[i];
        let b = world_poly[(i + 1) % n];
        let face = if open.neg_x
            && a.0 <= ref_x_min + OPEN_FACE_TOL_MM
            && b.0 <= ref_x_min + OPEN_FACE_TOL_MM
        {
            OpenFace::NegX
        } else if open.pos_x
            && a.0 >= ref_x_max - OPEN_FACE_TOL_MM
            && b.0 >= ref_x_max - OPEN_FACE_TOL_MM
        {
            OpenFace::PosX
        } else if open.neg_y
            && a.1 <= ref_y_min + OPEN_FACE_TOL_MM
            && b.1 <= ref_y_min + OPEN_FACE_TOL_MM
        {
            OpenFace::NegY
        } else if open.pos_y
            && a.1 >= ref_y_max - OPEN_FACE_TOL_MM
            && b.1 >= ref_y_max - OPEN_FACE_TOL_MM
        {
            OpenFace::PosY
        } else {
            OpenFace::None
        };
        if face != OpenFace::None {
            any_open_edge = true;
        }
        edge_faces.push(face);
    }
    if !any_open_edge {
        return signed_dist_contour(world_pt, cont, tf);
    }

    let project_face = |p: (f64, f64), f: OpenFace| -> (f64, f64) {
        match f {
            OpenFace::NegX => (p.0.min(stock.x_min) - ext, p.1),
            OpenFace::PosX => (p.0.max(stock.x_max) + ext, p.1),
            OpenFace::NegY => (p.0, p.1.min(stock.y_min) - ext),
            OpenFace::PosY => (p.0, p.1.max(stock.y_max) + ext),
            OpenFace::None => p,
        }
    };

    let mut ext_poly: Vec<(f64, f64)> = Vec::with_capacity(n + 8);
    let mut push_dedup = |p: (f64, f64)| {
        if ext_poly
            .last()
            .is_none_or(|&q| (p.0 - q.0).hypot(p.1 - q.1) > 1e-6)
        {
            ext_poly.push(p);
        }
    };

    for i in 0..n {
        let v = world_poly[i];
        let prev_f = edge_faces[(i + n - 1) % n];
        let next_f = edge_faces[i];
        match (prev_f, next_f) {
            (OpenFace::None, OpenFace::None) => {
                push_dedup(v);
            }
            (OpenFace::None, f) => {
                // Closed edge ends at exact `v`, then steps outward into air on face `f`
                push_dedup(v);
                push_dedup(project_face(v, f));
            }
            (f, OpenFace::None) => {
                // Open edge on face `f` returns to exact `v` where closed edge starts
                push_dedup(project_face(v, f));
                push_dedup(v);
            }
            (f1, f2) if f1 == f2 => {
                push_dedup(project_face(v, f1));
            }
            (f1, f2) => {
                let p1 = project_face(v, f1);
                let corner = project_face(p1, f2);
                // If orthogonal faces (e.g. NegY + PosX), collapse cleanly to extruded corner;
                // if opposite faces on a degenerate sliver, emit both endpoints.
                let is_opposite = matches!(
                    (f1, f2),
                    (OpenFace::NegX, OpenFace::PosX)
                        | (OpenFace::PosX, OpenFace::NegX)
                        | (OpenFace::NegY, OpenFace::PosY)
                        | (OpenFace::PosY, OpenFace::NegY)
                );
                if is_opposite {
                    push_dedup(p1);
                    push_dedup(project_face(v, f2));
                } else {
                    push_dedup(corner);
                }
            }
        }
    }
    if ext_poly.len() > 2 {
        let first = ext_poly[0];
        if let Some(&last) = ext_poly.last() {
            if (first.0 - last.0).hypot(first.1 - last.1) < 1e-6 {
                ext_poly.pop();
            }
        }
    }
    if ext_poly.len() < 3 {
        return signed_dist_contour(world_pt, cont, tf);
    }
    Some(signed_dist_poly_world(world_pt, &ext_poly))
}

/// Shared pocket wall signed-distance helper for `gouge_verify.rs`.
///
/// For closed pockets, returns exact `signed_dist_contour`. For open pockets (boundary extending
/// to or past a stock X/Y face), checks strict clearance against all CLOSED walls while allowing
/// open-air entry/sweep-off across open stock edges.
pub fn pocket_wall_signed_dist(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    op: &ExpandedOp,
    world_pt: (f64, f64),
    cont: &EvaluatedContour,
    tdia: f64,
) -> Option<f64> {
    let leave_w = q_or(op.fields.get("leave_wall"), 0.0);
    if let Some(stock) = resolve_setup_stock_box_2d(prog, setup, None) {
        let stock_poly = resolve_setup_stock_polygon_2d(prog, setup, None);
        let open = resolve_open_pocket_edges_with_poly(
            op,
            cont,
            &op.transform,
            stock,
            stock_poly.as_deref(),
            tdia,
            leave_w,
        );
        if open.any() {
            return open_pocket_signed_dist_with_poly(
                world_pt,
                cont,
                &op.transform,
                stock,
                stock_poly.as_deref(),
                open,
                tdia,
            );
        }
    }
    signed_dist_contour(world_pt, cont, &op.transform)
}

fn signed_dist_poly_world(p: (f64, f64), poly: &[(f64, f64)]) -> f64 {
    let d = point_clearance(p, poly);
    if point_inside_polygon(p, poly) {
        d
    } else {
        -d
    }
}

/// Narrow straight slot descriptor for fast center-out trochoidal peeling.
#[derive(Debug, Clone, Copy)]
struct TrochSlotSpec {
    cx: f64,
    cy: f64,
    ux: f64,
    uy: f64,
    half_c: f64,
    r_peel: f64,
    det: f64,
}

fn detect_narrow_troch_slot(
    cont: &EvaluatedContour,
    tf: &Transform2D,
    tdia: f64,
    eff_inset: f64,
) -> Option<TrochSlotSpec> {
    let det = tf.a * tf.d - tf.b * tf.c;
    if (det.abs() - 1.0).abs() >= 0.02 {
        return None;
    }
    let min_peel_r = (0.35 * tdia * 0.5).max(0.4);
    cont.items.iter().rev().find_map(|it| match it.kind.as_str() {
        "rect" => {
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let (w, h) = tuple_xy(it.fields.get("size")).unwrap_or((40.0, 40.0));
            let (hx, hy) = (w * 0.5, h * 0.5);
            let short_h = hx.min(hy);
            let long_h = hx.max(hy);
            let cr = q_or(it.fields.get("corner_rad"), 0.0).clamp(0.0, short_h);
            let r_peel = short_h - eff_inset;
            let half_c = (long_h - short_h).max(0.0);
            if cr >= short_h * 0.85
                && short_h * 2.0 <= tdia * 3.0
                && long_h >= short_h * 1.35
                && r_peel >= min_peel_r
                && half_c > 0.5
            {
                let (ux, uy) = if hy >= hx { (0.0, 1.0) } else { (1.0, 0.0) };
                Some(TrochSlotSpec {
                    cx,
                    cy,
                    ux,
                    uy,
                    half_c,
                    r_peel,
                    det,
                })
            } else {
                None
            }
        }
        "polygon" => {
            let p1 = tuple_xy(it.fields.get("from"))?;
            let p2 = tuple_xy(it.fields.get("to"))?;
            let width = q_opt(it.fields.get("width"))?;
            let rad = width * 0.5;
            let dx = p2.0 - p1.0;
            let dy = p2.1 - p1.1;
            let len = dx.hypot(dy);
            let r_peel = rad - eff_inset;
            if width <= tdia * 3.0 && len >= width && r_peel >= min_peel_r && len > 1.0 {
                Some(TrochSlotSpec {
                    cx: (p1.0 + p2.0) * 0.5,
                    cy: (p1.1 + p2.1) * 0.5,
                    ux: dx / len,
                    uy: dy / len,
                    half_c: len * 0.5,
                    r_peel,
                    det,
                })
            } else {
                None
            }
        }
        _ => None,
    })
}

/// Resolve raw programmed `step_over` in mm for a pocket operation.
fn raw_step_over_mm(op: &ExpandedOp, tdia: f64, strategy: PocketStrategy) -> (f64, bool) {
    match op.fields.get("step_over").and_then(EvalVal::as_qty) {
        Some(q) if q.dimension == Dimension::Percent => {
            let min_pct = if strategy.is_explicit_low_ae() { 2.0 } else { 10.0 };
            let pct = q.value.clamp(min_pct, 90.0);
            ((tdia * pct / 100.0).max(0.1), true)
        }
        Some(q) if q.dimension == Dimension::Length => (q.value.max(0.1), true),
        _ => {
            let def_frac = if strategy.is_explicit_adaptive() {
                0.15
            } else if strategy == PocketStrategy::Trochoidal {
                0.20
            } else {
                0.50
            };
            ((tdia * def_frac).max(0.1), false)
        }
    }
}

/// Determine whether a `pocket` uses low-engagement adaptive/trochoidal/open-pocket clearing,
/// returning its true peak radial engagement `ae` (mm) for `validator.rs` and `process_health.rs`.
///
/// Returns `None` for classic closed concentric pockets (which incur 100% full-width opening).
/// Return `true` when `op` is a `pocket` with at least one exposed open stock edge (explicit
/// `open_sides` or boundary reaching/crossing a stock X/Y face) so chips fall straight out and
/// the cutter enters from open air outside the stock.
pub(crate) fn is_geom_open_pocket(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    op: &ExpandedOp,
    tdia: f64,
) -> bool {
    if op.kind != "pocket" {
        return false;
    }
    let Some(bname) = op.fields.get("boundary").and_then(EvalVal::as_str) else {
        return false;
    };
    let Some(cont) = prog.contours.get(bname) else {
        return false;
    };
    let leave_w = q_or(op.fields.get("leave_wall"), 0.0);
    let stock_poly = resolve_setup_stock_polygon_2d(prog, setup, None);
    resolve_setup_stock_box_2d(prog, setup, None).is_some_and(|stock_box| {
        resolve_open_pocket_edges_with_poly(
            op,
            cont,
            &op.transform,
            stock_box,
            stock_poly.as_deref(),
            tdia,
            leave_w,
        )
        .any()
    })
}

/// Compute the minimum cross-sectional width (mm) of a 2D pocket contour under `tf`.
pub fn pocket_min_width_mm(cont: &EvaluatedContour, tf: &Transform2D) -> Option<f64> {
    let scale = (tf.a * tf.d - tf.b * tf.c).abs().sqrt().max(1.0);
    if let Some(prim_w) = cont.items.iter().rev().find_map(|it| match it.kind.as_str() {
        "rect" => tuple_xy(it.fields.get("size")).map(|(w, h)| w.abs().min(h.abs()) * scale),
        "circle" => q_opt(it.fields.get("dia"))
            .or_else(|| q_opt(it.fields.get("rad")).map(|r| r * 2.0))
            .map(|d| d.abs() * scale),
        "slot" => q_opt(it.fields.get("width")).map(|w| w.abs() * scale),
        "polygon" => q_opt(it.fields.get("width"))
            .or_else(|| q_opt(it.fields.get("across_flats")))
            .map(|w| w.abs() * scale),
        _ => None,
    }) {
        if prim_w > 0.1 {
            return Some(prim_w);
        }
    }

    let poly = contour_to_polygon(cont)?;
    if poly.len() < 3 {
        return None;
    }
    let wpts: Vec<(f64, f64)> = poly.into_iter().map(|(x, y)| tf.apply_xy(x, y)).collect();
    let (bx0, bx1, by0, by1) = polygon_bounds(&wpts)?;
    let mut min_span = (bx1 - bx0).min(by1 - by0);
    let n = wpts.len();
    for i in 0..n {
        let p0 = wpts[i];
        let p1 = wpts[(i + 1) % n];
        let dx = p1.0 - p0.0;
        let dy = p1.1 - p0.1;
        let len = dx.hypot(dy);
        if len <= 1e-4 {
            continue;
        }
        let nx = -dy / len;
        let ny = dx / len;
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for &(px, py) in &wpts {
            let proj = px * nx + py * ny;
            lo = lo.min(proj);
            hi = hi.max(proj);
        }
        let span = hi - lo;
        if span > 0.1 {
            min_span = min_span.min(span);
        }
    }
    (min_span > 0.1).then_some(min_span)
}

fn polygon_unsigned_area_mm2(pts: &[(f64, f64)]) -> f64 {
    if pts.len() < 3 {
        return 0.0;
    }
    let mut acc = 0.0;
    for i in 0..pts.len() {
        let (x0, y0) = pts[i];
        let (x1, y1) = pts[(i + 1) % pts.len()];
        acc += x0 * y1 - x1 * y0;
    }
    0.5 * acc.abs()
}

fn extract_hole_points_simple(prog: &ExpandedProgram, op: &ExpandedOp) -> Vec<(f64, f64)> {
    let mut raw = Vec::new();
    let push_val = |v: &EvalVal, out: &mut Vec<(f64, f64)>| match v {
        EvalVal::Tuple(t) if t.len() >= 2 => {
            if let (Some(qx), Some(qy)) = (t[0].as_qty(), t[1].as_qty()) {
                out.push((qx.value, qy.value));
            }
        }
        EvalVal::List(items) => {
            for it in items {
                if let EvalVal::Tuple(t) = it {
                    if t.len() >= 2 {
                        if let (Some(qx), Some(qy)) = (t[0].as_qty(), t[1].as_qty()) {
                            out.push((qx.value, qy.value));
                        }
                    }
                }
            }
        }
        EvalVal::Ident(name) | EvalVal::Str(name) => {
            if let Some(pts) = prog.points.get(name.as_str()) {
                out.extend(pts.iter().copied());
            }
        }
        _ => {}
    };
    if let Some(at) = op.fields.get("at") {
        push_val(at, &mut raw);
    }
    raw.into_iter()
        .map(|(x, y)| op.transform.apply_xy(x, y))
        .collect()
}

/// Return `true` whenever a closed `pocket` geometrically engages the dead-ahead cutter apex
/// (`theta = 90 deg`, peak `ae ~ tdia`, `RCT = 1.0`):
/// 1. Inscribed lateral peel clearance `r_peel < 0.35 * tool_rad`
///    (`pocket_min_width < 1.35 * tdia + 2 * leave_wall`), where longitudinal spine extension or
///    end-cap rounding buries the dead-ahead apex across `ae_peak ~ D`.
/// 2. `entry: plunge` into solid un-piloted stock, or into tight/partial pilot hole(s) leaving
///    uncovered pocket footprint where the cutter must break out and slot full-width.
pub fn pocket_incurs_full_slot_apex(
    prog: &ExpandedProgram,
    setup: Option<&ExpandedSetup>,
    op: &ExpandedOp,
    tdia: f64,
) -> bool {
    if op.kind != "pocket" || tdia <= 0.5 {
        return false;
    }
    let Some(bname) = op
        .fields
        .get("boundary")
        .or_else(|| op.fields.get("contour"))
        .and_then(EvalVal::as_str)
    else {
        return false;
    };
    let Some(cont) = prog.contours.get(bname) else {
        return false;
    };

    let owning_setup = setup.or_else(|| {
        prog.setups.iter().find(|s| {
            s.steps.iter().any(|st| {
                st.ops.iter().any(|o| {
                    o.kind == "pocket"
                        && o.span.line == op.span.line
                        && o.fields
                            .get("boundary")
                            .or_else(|| o.fields.get("contour"))
                            .and_then(EvalVal::as_str)
                            == Some(bname)
                })
            })
        })
    });

    if let Some(st) = owning_setup {
        if is_geom_open_pocket(prog, st, op, tdia) {
            return false;
        }
    }

    let leave_w = q_or(op.fields.get("leave_wall"), 0.0);
    let tool_rad = 0.5 * tdia;
    let eff_inset = if contour_is_pre_offset(cont) {
        0.0
    } else {
        tool_rad + leave_w
    };

    // 1. Narrow pocket / slot check: r_peel < 0.35 * tool_rad (min_span < 1.35 * tdia + 2 * leave_wall)
    if let Some(min_span) = pocket_min_width_mm(cont, &op.transform) {
        let r_peel = 0.5 * min_span - eff_inset;
        if r_peel < 0.35 * tool_rad - 1e-6 {
            return true;
        }
    }

    // 2. `entry: plunge` into un-piloted stock or tight/partial pilot hole(s) leaving uncovered slot length
    let is_plunge_entry = op
        .fields
        .get("entry")
        .and_then(EvalVal::as_str)
        .is_some_and(|e| e.eq_ignore_ascii_case("plunge"));
    if is_plunge_entry {
        let Some(st) = owning_setup else {
            return true;
        };
        let Some(poly_local) = contour_to_polygon(cont) else {
            return true;
        };
        let wpoly: Vec<(f64, f64)> = poly_local
            .into_iter()
            .map(|(x, y)| op.transform.apply_xy(x, y))
            .collect();
        let pocket_area = polygon_unsigned_area_mm2(&wpoly).max(1.0);

        let wp_key = op.work_plane.as_ref().map(|w| w.name.as_str());
        let mut max_pilot_dia = 0.0_f64;
        let mut covered_area = 0.0_f64;

        'scan: for step in &st.steps {
            for cand in &step.ops {
                if cand.kind == "pocket"
                    && cand.span.line == op.span.line
                    && cand
                        .fields
                        .get("boundary")
                        .or_else(|| cand.fields.get("contour"))
                        .and_then(EvalVal::as_str)
                        == Some(bname)
                {
                    break 'scan;
                }
                let cand_wp = cand.work_plane.as_ref().map(|w| w.name.as_str());
                if cand_wp != wp_key {
                    continue;
                }
                if !matches!(cand.kind.as_str(), "drill" | "bore" | "circle_mill") {
                    continue;
                }
                let pdia = q_opt(cand.fields.get("dia"))
                    .or_else(|| {
                        cand.fields
                            .get("tool")
                            .and_then(EvalVal::as_str)
                            .and_then(|tn| prog.tools.get(tn))
                            .and_then(|tm| q_opt(tm.get("dia")))
                    })
                    .unwrap_or(0.0);
                if pdia < tdia * 0.5 {
                    continue;
                }
                for pt in extract_hole_points_simple(prog, cand) {
                    if point_inside_polygon(pt, &wpoly) {
                        max_pilot_dia = max_pilot_dia.max(pdia);
                        covered_area += std::f64::consts::PI * 0.25 * pdia * pdia;
                    }
                }
            }
        }

        if max_pilot_dia <= 0.0 {
            return true;
        }
        if covered_area < 0.78 * pocket_area && max_pilot_dia < tdia + 0.50 {
            return true;
        }
    }

    false
}

pub fn effective_pocket_ae_mm(
    prog: &ExpandedProgram,
    setup: Option<&ExpandedSetup>,
    op: &ExpandedOp,
    tdia: f64,
) -> Option<f64> {
    if op.kind != "pocket" || tdia <= 0.5 {
        return None;
    }
    if pocket_incurs_full_slot_apex(prog, setup, op, tdia) {
        return None;
    }
    let strategy = parse_pocket_strategy(op.fields.get("strategy")).unwrap_or(PocketStrategy::Auto);
    let (raw_ae, explicit_so) = raw_step_over_mm(op, tdia, strategy);
    let max_eng_ae = max_engagement_to_ae_mm(op.fields.get("max_engagement"), tdia);
    let capped_ae = match max_eng_ae {
        Some(cap) => raw_ae.min(cap),
        None => raw_ae,
    };

    // 1. Explicit `strategy: adaptive | hem | trochoidal` ALWAYS uses low-engagement peeling
    if strategy.is_explicit_low_ae() {
        let strat_cap = match strategy {
            PocketStrategy::Hem | PocketStrategy::Trochoidal => tdia * 0.25,
            PocketStrategy::Adaptive => {
                if explicit_so {
                    tdia * 0.35
                } else {
                    tdia * 0.20
                }
            }
            _ => tdia * 0.50,
        };
        return Some(capped_ae.min(strat_cap).max(0.1));
    }

    if strategy == PocketStrategy::Concentric {
        // Even with concentric, an open pocket enters from outside in open air (no 100% opening)
        if let Some(st) = setup {
            if let Some(bname) = op.fields.get("boundary").and_then(EvalVal::as_str) {
                if let Some(cont) = prog.contours.get(bname) {
                    let leave_w = q_or(op.fields.get("leave_wall"), 0.0);
                    if let Some(stock) = resolve_setup_stock_box_2d(prog, st, None) {
                        if resolve_open_pocket_edges(op, cont, &op.transform, stock, tdia, leave_w).any() {
                            return Some(capped_ae.max(0.1));
                        }
                    }
                }
            }
        }
        return None;
    }

    // 2. `strategy: auto`:
    let bname = op.fields.get("boundary").and_then(EvalVal::as_str)?;
    let cont = prog.contours.get(bname)?;
    let leave_w = q_or(op.fields.get("leave_wall"), 0.0);
    let eff_inset = if contour_is_pre_offset(cont) {
        0.0
    } else {
        tdia * 0.5 + leave_w
    };

    // 2a. Open pocket (extends to/past a stock X/Y face or explicit open_sides) enters from outside in open air
    if let Some(st) = setup {
        if let Some(stock) = resolve_setup_stock_box_2d(prog, st, None) {
            if resolve_open_pocket_edges(op, cont, &op.transform, stock, tdia, leave_w).any() {
                return Some(capped_ae.max(0.1));
            }
        }
    }

    let work_hardening = crate::turning_geom::material_cutting_envelope(&prog.material).work_hardening;
    if !work_hardening {
        return None;
    }

    // 2b. Automatic 2D adaptive clearing in work-hardening alloys when `step_over <= 20%` (or max_engagement <= 20% D)
    if (explicit_so || max_eng_ae.is_some()) && capped_ae <= tdia * 0.20 + 1e-6 {
        return Some(capped_ae.max(0.1));
    }

    // 2c. Automatic narrow-slot center-out trochoidal peeling in work-hardening alloys (no islands)
    let has_islands = match op.fields.get("islands") {
        Some(EvalVal::List(l)) => !l.is_empty(),
        Some(_) => true,
        None => false,
    };
    if !has_islands && detect_narrow_troch_slot(cont, &op.transform, tdia, eff_inset).is_some() {
        return Some(capped_ae.min(tdia * 0.25).max(0.1));
    }

    None
}

/// Resolve maximum allowed cutting feed (mm/min) from tool/machine declarations.
fn resolve_max_feed_mm_min(
    prog: &ExpandedProgram,
    tool: &HashMap<String, EvalVal>,
    resolved_rpm: Option<f64>,
) -> f64 {
    let mut cap = 10000.0f64;
    let flutes = q_or(tool.get("flutes"), 4.0).max(1.0);
    let rpm = resolved_rpm.unwrap_or(4000.0).max(1.0);
    if let Some(q) = tool.get("max_feed").and_then(EvalVal::as_qty) {
        let mf = match q.dimension {
            Dimension::FeedPerMin => q.value,
            Dimension::FeedPerTooth => q.value * flutes * rpm,
            Dimension::FeedPerRev => q.value * rpm,
            _ => cap,
        };
        if mf > 10.0 {
            cap = cap.min(mf);
        }
    }
    if let Some(q) = prog.machine.get("max_feed").and_then(EvalVal::as_qty) {
        if q.dimension == Dimension::FeedPerMin && q.value > 10.0 {
            cap = cap.min(q.value);
        }
    }
    cap
}

/// Build `AdaptivePocketConfig` for a pocket op, returning `None` if it should use classic concentric/raster.
#[allow(clippy::too_many_arguments)]
pub(crate) fn resolve_adaptive_config(
    prog: &ExpandedProgram,
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    tdia: f64,
    nominal_feed: f64,
    plunge_feed: f64,
    resolved_rpm: Option<f64>,
    work_hardening: bool,
    is_open: bool,
    is_narrow_slot: bool,
) -> Option<AdaptivePocketConfig> {
    let strategy = parse_pocket_strategy(op.fields.get("strategy")).unwrap_or(PocketStrategy::Auto);
    let (raw_ae, explicit_so) = raw_step_over_mm(op, tdia, strategy);
    let max_eng_ae = max_engagement_to_ae_mm(op.fields.get("max_engagement"), tdia);
    let base_ae = match max_eng_ae {
        Some(cap) => raw_ae.min(cap),
        None => raw_ae,
    };

    let auto_low_ae_wh = strategy == PocketStrategy::Auto
        && work_hardening
        && (explicit_so || max_eng_ae.is_some())
        && base_ae <= tdia * 0.20 + 1e-6;
    let auto_narrow_slot = strategy == PocketStrategy::Auto && work_hardening && is_narrow_slot;
    let activate = strategy.is_explicit_low_ae() || is_open || auto_low_ae_wh || auto_narrow_slot;
    if !activate {
        return None;
    }

    let effective_ae_mm = if strategy == PocketStrategy::Hem || strategy == PocketStrategy::Trochoidal {
        base_ae.min(tdia * 0.25).max(0.1)
    } else if strategy == PocketStrategy::Adaptive {
        let cap = if explicit_so { tdia * 0.35 } else { tdia * 0.20 };
        base_ae.min(cap).max(0.1)
    } else if auto_narrow_slot && !is_open {
        base_ae.min(tdia * 0.25).max(0.1)
    } else {
        base_ae.max(0.1)
    };

    // Floor micro-lift: default 0.2mm when adaptive/trochoidal/open peeling is active; 0mm disables.
    let micro_lift_mm = match op.fields.get("micro_lift").and_then(EvalVal::as_qty) {
        Some(q) if q.dimension == Dimension::Length => q.value.max(0.0),
        _ => DEFAULT_MICRO_LIFT_MM,
    };
    let wall_backoff_mm = match op.fields.get("retract_backoff").and_then(EvalVal::as_qty) {
        Some(q) if q.dimension == Dimension::Length => q.value.max(0.0),
        _ => DEFAULT_WALL_BACKOFF_MM,
    };

    // Radial chip-thinning (RCT): default true on adaptive/hem or auto-adaptive <= 20% D;
    // opt-in via `chip_thinning: true` on other modes; `chip_thinning: false` disables.
    // Cancel bogus RCT whenever narrow-pocket / partial-pilot spine peeling engages the
    // dead-ahead cutter apex (`EngagementState::full_slot(tdia, 1.0).kappa_h_peak == 1.0`).
    let full_slot_apex = !is_open && pocket_incurs_full_slot_apex(prog, None, op, tdia);
    let default_rct = !full_slot_apex && (strategy.is_explicit_adaptive() || auto_low_ae_wh);
    let chip_thinning = !full_slot_apex
        && effective_ae_mm < tdia * 0.5 - 1e-6
        && op
            .fields
            .get("chip_thinning")
            .and_then(EvalVal::as_bool)
            .unwrap_or(default_rct);

    let rct_factor = if chip_thinning {
        compute_rct_factor(effective_ae_mm, tdia)
    } else {
        1.0
    };
    let max_feed_mm_min = resolve_max_feed_mm_min(prog, tool, resolved_rpm);
    let linear_cut_feed = (((nominal_feed * rct_factor).min(max_feed_mm_min)) * 10.0).round() / 10.0;
    let max_feed_cap = max_feed_mm_min.min(6000.0);
    let reposition_feed = (((nominal_feed * 3.0)
        .max(linear_cut_feed * 1.5)
        .max(3000.0)
        .min(max_feed_cap))
        * 10.0)
        .round()
        / 10.0;
    let reentry_feed = ((plunge_feed.max(nominal_feed).min(max_feed_mm_min).min(2500.0)) * 10.0).round() / 10.0;

    Some(AdaptivePocketConfig {
        strategy,
        effective_ae_mm,
        micro_lift_mm,
        wall_backoff_mm,
        chip_thinning,
        rct_factor,
        max_feed_mm_min,
        linear_cut_feed,
        reposition_feed,
        reentry_feed,
    })
}

/// Emit a floor micro-lift return chord in open air from `from` to `to` at depth `z_next`.
///
/// - If `micro_lift_mm > 0.0`, lifts in Z by `micro_lift_mm` (using `G01`, never `G00` below
///   clearance), repositions at high `reposition_feed`, and drops cleanly back to `z_next`.
/// - If `micro_lift_mm == 0.0`, repositions directly at `z_next` at `reposition_feed`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn emit_micro_lift_return(
    moves: &mut Vec<Move>,
    base: &Move,
    from: (f64, f64),
    to: (f64, f64),
    z_next: f64,
    z_cap: f64,
    cfg: &AdaptivePocketConfig,
) {
    let dist = (to.0 - from.0).hypot(to.1 - from.1);
    if dist <= 1e-3 {
        return;
    }
    if cfg.micro_lift_mm > 1e-4 {
        let z_lift = (((z_next + cfg.micro_lift_mm).min(z_cap)) * 1000.0).round() / 1000.0;
        let lift_feed = cfg.reposition_feed.min(3000.0);
        let mut m_up = Move {
            kind: "linear".into(),
            z: Some(z_lift),
            feed: Some(lift_feed),
            feed_mode: Some("mm_min".into()),
            ..base.clone()
        };
        m_up.meta = json!({ "micro_lift": true });
        moves.push(m_up);

        let mut m_xy = Move {
            kind: "linear".into(),
            x: Some(to.0),
            y: Some(to.1),
            z: Some(z_lift),
            feed: Some(cfg.reposition_feed),
            feed_mode: Some("mm_min".into()),
            ..base.clone()
        };
        m_xy.meta = json!({ "micro_lift": true, "reposition_chord": true });
        moves.push(m_xy);

        let mut m_dn = Move {
            kind: "linear".into(),
            z: Some(z_next),
            feed: Some(cfg.reentry_feed),
            feed_mode: Some("mm_min".into()),
            ..base.clone()
        };
        m_dn.meta = json!({ "micro_lift_reentry": true });
        moves.push(m_dn);
    } else {
        moves.push(Move {
            kind: "linear".into(),
            x: Some(to.0),
            y: Some(to.1),
            z: Some(z_next),
            feed: Some(cfg.reposition_feed),
            feed_mode: Some("mm_min".into()),
            ..base.clone()
        });
    }
}

/// Safe Z transfer above stock (`safe_link_z`) when a direct return chord would cross an island
/// or concave wall.
#[allow(clippy::too_many_arguments)]
/// Pulls the cutter off any nearby pocket/island wall into cleared interior space before a rapid
/// Z retract (`G00 Z...`), preventing tool deflection rubbing and chip pinching against walls.
#[allow(clippy::too_many_arguments)]
fn emit_wall_backoff_before_retract(
    moves: &mut Vec<Move>,
    base: &Move,
    region: &PocketRegion<'_>,
    cur: (f64, f64),
    z_next: f64,
    cfg: &AdaptivePocketConfig,
    tool: &HashMap<String, EvalVal>,
    active_clamps: &[StageClamp],
) -> (f64, f64) {
    let backoff = cfg.wall_backoff_mm;
    if backoff <= 1e-4 {
        return cur;
    }
    let c0 = region.clearance(cur);
    if c0 >= backoff + 0.2 {
        return cur;
    }
    let eps = 0.05;
    let gx = region.clearance((cur.0 + eps, cur.1)) - region.clearance((cur.0 - eps, cur.1));
    let gy = region.clearance((cur.0, cur.1 + eps)) - region.clearance((cur.0, cur.1 - eps));
    let glen = gx.hypot(gy);

    let mut dirs: Vec<(f64, f64)> = Vec::with_capacity(5);
    if glen > 1e-6 {
        dirs.push((gx / glen, gy / glen));
    }
    dirs.extend_from_slice(&[(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)]);

    let mut best: Option<(f64, (f64, f64))> = None;
    for &(dx, dy) in &dirs {
        for scale in [1.0, 0.6, 0.35] {
            let d = backoff * scale;
            let cand = (
                ((cur.0 + dx * d) * 1000.0).round() / 1000.0,
                ((cur.1 + dy * d) * 1000.0).round() / 1000.0,
            );
            if !region.is_valid(cand)
                || !region.segment_valid(cur, cand)
                || segment_blocked_by_clamps(cur, cand, z_next, tool, active_clamps)
            {
                continue;
            }
            let c_cand = region.clearance(cand);
            if c_cand > c0 + 0.05 {
                if best.is_none_or(|(bc, _)| c_cand > bc) {
                    best = Some((c_cand, cand));
                }
                break;
            }
        }
    }

    if let Some((_, cand)) = best {
        let mut mv = Move {
            kind: "linear".into(),
            x: Some(cand.0),
            y: Some(cand.1),
            z: Some(z_next),
            feed: Some(cfg.linear_cut_feed),
            feed_mode: Some("mm_min".into()),
            ..base.clone()
        };
        mv.meta = json!({ "wall_backoff": true });
        moves.push(mv);
        cand
    } else {
        cur
    }
}

fn emit_safe_retract_transfer(
    moves: &mut Vec<Move>,
    base: &Move,
    to: (f64, f64),
    z_cur: f64,
    z_next: f64,
    safe_link_z: f64,
    clearance_z: f64,
    plunge_feed: f64,
) {
    moves.push(Move {
        kind: "rapid".into(),
        z: Some(safe_link_z),
        ..base.clone()
    });
    moves.push(Move {
        kind: "rapid".into(),
        x: Some(to.0),
        y: Some(to.1),
        ..base.clone()
    });
    let z_app = crate::cycle_opt::live_z_cleared_approach(z_cur, clearance_z, safe_link_z);
    if (safe_link_z - z_app).abs() > 0.05 {
        moves.push(Move {
            kind: "rapid".into(),
            z: Some(z_app),
            ..base.clone()
        });
    }
    moves.push(Move {
        kind: "linear".into(),
        z: Some(z_next),
        feed: Some(plunge_feed),
        feed_mode: Some("mm_min".into()),
        ..base.clone()
    });
}

/// Inverse transform a world point back into contour-local coordinates.
fn inv_tf(tf: &Transform2D, p: (f64, f64)) -> (f64, f64) {
    let rx = p.0 - tf.tx;
    let ry = p.1 - tf.ty;
    let det = tf.a * tf.d - tf.b * tf.c;
    if det.abs() < 1e-12 {
        (rx, ry)
    } else {
        ((tf.d * rx - tf.b * ry) / det, (-tf.c * rx + tf.a * ry) / det)
    }
}

/// Exact machinable tool-center region oracle (world space).
struct PocketRegion<'a> {
    cont: &'a EvaluatedContour,
    tf: &'a Transform2D,
    islands: &'a [&'a EvaluatedContour],
    stock: Option<StockBox2D>,
    stock_poly: Option<&'a [(f64, f64)]>,
    open: OpenEdges,
    tdia: f64,
    keep: f64,
}

impl<'a> PocketRegion<'a> {
    /// Clearance of a world-space tool-center point to all closed walls & islands (`>= 0` is valid).
    fn clearance(&self, pt: (f64, f64)) -> f64 {
        let wall_sd = if let Some(st) = self.stock.filter(|_| self.open.any()) {
            open_pocket_signed_dist_with_poly(
                pt,
                self.cont,
                self.tf,
                st,
                self.stock_poly,
                self.open,
                self.tdia,
            )
        } else {
            signed_dist_contour(pt, self.cont, self.tf)
        };
        let mut clr = wall_sd.unwrap_or(-1e6) - self.keep;
        for ic in self.islands {
            if let Some(isd) = signed_dist_contour(pt, ic, self.tf) {
                // Must stay outside island by at least `keep` (so `-isd - keep >= 0`)
                clr = clr.min(-isd - self.keep);
            }
        }
        clr
    }

    fn is_valid(&self, pt: (f64, f64)) -> bool {
        self.clearance(pt) >= -1e-3
    }

    /// Verify every sample along segment `a -> b` stays strictly inside valid tool-center region.
    fn segment_valid(&self, a: (f64, f64), b: (f64, f64)) -> bool {
        let len = (b.0 - a.0).hypot(b.1 - a.1);
        let steps = ((len / 0.5).ceil() as usize).clamp(4, 160);
        for s in 0..=steps {
            let t = (s as f64) / (steps as f64);
            let p = (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t);
            if self.clearance(p) < -0.01 {
                return false;
            }
        }
        true
    }
}

/// Fast 2D in-process cleared-material bitmap for multi-lobe / island / open-pocket tracking.
struct StockGrid {
    x0: f64,
    y0: f64,
    cell: f64,
    nx: usize,
    ny: usize,
    /// `true` = uncut pocket stock still present at this cell.
    material: Vec<bool>,
}

impl StockGrid {
    fn new(region: &PocketRegion<'_>, x0: f64, x1: f64, y0: f64, y1: f64, ae_mm: f64) -> Self {
        let w = (x1 - x0).max(1.0);
        let h = (y1 - y0).max(1.0);
        let target_cell = (ae_mm * 0.45).clamp(0.35, 0.85);
        let max_dim = 180usize;
        let cell = target_cell.max(w / max_dim as f64).max(h / max_dim as f64);
        let nx = ((w / cell).ceil() as usize).clamp(4, max_dim);
        let ny = ((h / cell).ceil() as usize).clamp(4, max_dim);
        let mut material = vec![false; nx * ny];
        for iy in 0..ny {
            let cy = y0 + (iy as f64 + 0.5) * cell;
            for ix in 0..nx {
                let cx = x0 + (ix as f64 + 0.5) * cell;
                // Only cells inside actual stock AND inside pocket boundary (outside islands) start as stock
                if let Some(st) = region.stock {
                    if !st.contains_pt((cx, cy), 0.05) {
                        continue;
                    }
                }
                if let Some(spoly) = region.stock_poly {
                    if signed_dist_poly_world((cx, cy), spoly) < -0.05 {
                        continue;
                    }
                }
                let in_pocket = signed_dist_contour((cx, cy), region.cont, region.tf)
                    .is_some_and(|sd| sd >= 0.0);
                if !in_pocket {
                    continue;
                }
                let in_island = region
                    .islands
                    .iter()
                    .any(|ic| signed_dist_contour((cx, cy), ic, region.tf).is_some_and(|sd| sd > 0.0));
                if !in_island {
                    material[iy * nx + ix] = true;
                }
            }
        }
        Self {
            x0,
            y0,
            cell,
            nx,
            ny,
            material,
        }
    }

    fn clear_disk(&mut self, c: (f64, f64), r: f64) {
        let r_eff = r + self.cell * 0.35;
        let r2 = r_eff * r_eff;
        let ix0 = (((c.0 - r_eff - self.x0) / self.cell).floor() as isize).clamp(0, self.nx as isize - 1) as usize;
        let ix1 = (((c.0 + r_eff - self.x0) / self.cell).ceil() as isize).clamp(0, self.nx as isize - 1) as usize;
        let iy0 = (((c.1 - r_eff - self.y0) / self.cell).floor() as isize).clamp(0, self.ny as isize - 1) as usize;
        let iy1 = (((c.1 + r_eff - self.y0) / self.cell).ceil() as isize).clamp(0, self.ny as isize - 1) as usize;
        for iy in iy0..=iy1 {
            let py = self.y0 + (iy as f64 + 0.5) * self.cell;
            let dy2 = (py - c.1) * (py - c.1);
            for ix in ix0..=ix1 {
                let px = self.x0 + (ix as f64 + 0.5) * self.cell;
                let dx = px - c.0;
                if dx * dx + dy2 <= r2 {
                    self.material[iy * self.nx + ix] = false;
                }
            }
        }
    }

    fn clear_segment(&mut self, a: (f64, f64), b: (f64, f64), r: f64) {
        let dist = (b.0 - a.0).hypot(b.1 - a.1);
        let step = (r * 0.45).max(self.cell * 0.75).max(0.2);
        let n = ((dist / step).ceil() as usize).max(1);
        for k in 0..=n {
            let t = (k as f64) / (n as f64);
            self.clear_disk((a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t), r);
        }
    }

    fn has_material_in_disk(&self, c: (f64, f64), r: f64) -> bool {
        let r2 = r * r;
        let ix0 = (((c.0 - r - self.x0) / self.cell).floor() as isize).clamp(0, self.nx as isize - 1) as usize;
        let ix1 = (((c.0 + r - self.x0) / self.cell).ceil() as isize).clamp(0, self.nx as isize - 1) as usize;
        let iy0 = (((c.1 - r - self.y0) / self.cell).floor() as isize).clamp(0, self.ny as isize - 1) as usize;
        let iy1 = (((c.1 + r - self.y0) / self.cell).ceil() as isize).clamp(0, self.ny as isize - 1) as usize;
        for iy in iy0..=iy1 {
            let py = self.y0 + (iy as f64 + 0.5) * self.cell;
            let dy2 = (py - c.1) * (py - c.1);
            for ix in ix0..=ix1 {
                if !self.material[iy * self.nx + ix] {
                    continue;
                }
                let px = self.x0 + (ix as f64 + 0.5) * self.cell;
                let dx = px - c.0;
                if dx * dx + dy2 <= r2 {
                    return true;
                }
            }
        }
        false
    }

    fn segment_cuts_material(&self, a: (f64, f64), b: (f64, f64), r: f64) -> bool {
        let dist = (b.0 - a.0).hypot(b.1 - a.1);
        let step = (r * 0.6).max(self.cell).max(0.3);
        let n = ((dist / step).ceil() as usize).max(1);
        for k in 0..=n {
            let t = (k as f64) / (n as f64);
            if self.has_material_in_disk((a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t), r) {
                return true;
            }
        }
        false
    }

    /// Find the roomiest valid tool-center point inside an uncut region (pole of inaccessibility).
    fn find_best_uncut_entry(&self, region: &PocketRegion<'_>, tr: f64) -> Option<((f64, f64), f64)> {
        let mut best: Option<((f64, f64), f64)> = None;
        let stride = ((self.nx.max(self.ny)) / 36).max(1);
        for iy in (0..self.ny).step_by(stride) {
            let py = self.y0 + (iy as f64 + 0.5) * self.cell;
            for ix in (0..self.nx).step_by(stride) {
                if !self.material[iy * self.nx + ix] {
                    continue;
                }
                let px = self.x0 + (ix as f64 + 0.5) * self.cell;
                let clr = region.clearance((px, py));
                if clr >= 0.05 && self.has_material_in_disk((px, py), tr * 0.9) {
                    if best.is_none_or(|b| clr > b.1) {
                        best = Some(((px, py), clr));
                    }
                }
            }
        }
        best
    }
}

/// Emit a single 2D arc with combined RCT + concave-arc inverse-radius feed scaling.
#[allow(clippy::too_many_arguments)]
fn emit_scaled_arc(
    moves: &mut Vec<Move>,
    base: &Move,
    from: (f64, f64),
    to: (f64, f64),
    center: (f64, f64),
    ccw: bool,
    z_next: f64,
    linear_cut_feed: f64,
    tr: f64,
    concave_ccw: bool,
    max_feed: f64,
) {
    let r_path = (from.0 - center.0).hypot(from.1 - center.1);
    let arc_feed = if ccw == concave_ccw && tr > 0.1 {
        let scale = if r_path > 1e-4 {
            (r_path / (r_path + tr)).clamp(0.25, 1.0)
        } else {
            0.25
        };
        if scale < 0.92 {
            ((linear_cut_feed * scale).min(max_feed) * 10.0).round() / 10.0
        } else {
            linear_cut_feed
        }
    } else {
        linear_cut_feed
    };
    moves.push(Move {
        kind: if ccw { "arc_ccw".into() } else { "arc_cw".into() },
        x: Some(to.0),
        y: Some(to.1),
        z: Some(z_next),
        i: Some(center.0 - from.0),
        j: Some(center.1 - from.1),
        feed: Some(arc_feed),
        feed_mode: Some("mm_min".into()),
        ..base.clone()
    });
}

/// Open a circular cavity around `entry_c` from `opened_r` up to `target_r` via concentric
/// low-`ae` climb circles spaced by `<= ae_eff`. Returns final tool position.
#[allow(clippy::too_many_arguments)]
fn emit_spiral_circle_opening(
    moves: &mut Vec<Move>,
    base: &Move,
    entry_c: (f64, f64),
    opened_r: f64,
    target_r: f64,
    z_next: f64,
    tr: f64,
    climb_ccw: bool,
    cfg: &AdaptivePocketConfig,
    grid: Option<&mut StockGrid>,
) -> (f64, f64) {
    let mut grid = grid;
    let step = cfg.effective_ae_mm.max(0.15);
    let mut cur_r = (opened_r + step).min(target_r);
    let mut cur_pos = (entry_c.0 + opened_r, entry_c.1);
    if target_r <= opened_r + 1e-3 {
        if let Some(ref mut g) = grid {
            g.clear_disk(entry_c, target_r + tr);
        }
        return cur_pos;
    }
    loop {
        let p_pos = (entry_c.0 + cur_r, entry_c.1);
        let p_neg = (entry_c.0 - cur_r, entry_c.1);
        // Smooth radial step out at scaled concave feed
        let r_scale = (cur_r / (cur_r + tr)).clamp(0.25, 1.0);
        let r_feed = if r_scale < 0.92 {
            ((cfg.linear_cut_feed * r_scale).min(cfg.max_feed_mm_min) * 10.0).round() / 10.0
        } else {
            cfg.linear_cut_feed
        };
        if (p_pos.0 - cur_pos.0).hypot(p_pos.1 - cur_pos.1) > 1e-4 {
            moves.push(Move {
                kind: "linear".into(),
                x: Some(p_pos.0),
                y: Some(p_pos.1),
                z: Some(z_next),
                feed: Some(r_feed),
                feed_mode: Some("mm_min".into()),
                ..base.clone()
            });
        }
        emit_scaled_arc(
            moves,
            base,
            p_pos,
            p_neg,
            entry_c,
            climb_ccw,
            z_next,
            cfg.linear_cut_feed,
            tr,
            climb_ccw,
            cfg.max_feed_mm_min,
        );
        emit_scaled_arc(
            moves,
            base,
            p_neg,
            p_pos,
            entry_c,
            climb_ccw,
            z_next,
            cfg.linear_cut_feed,
            tr,
            climb_ccw,
            cfg.max_feed_mm_min,
        );
        cur_pos = p_pos;
        if let Some(ref mut g) = grid {
            g.clear_disk(entry_c, cur_r + tr);
        }
        if cur_r >= target_r - 1e-4 {
            break;
        }
        cur_r = (cur_r + step).min(target_r);
    }
    cur_pos
}

/// Emit a closed offset ring WITH automatic **micro-trochoidal corner relief** at every sharp
/// concave corner so cutter engagement angle never spikes to 90-180 deg.
#[allow(clippy::too_many_arguments)]
fn emit_ring_with_corner_relief(
    moves: &mut Vec<Move>,
    base: &Move,
    path: &ContourPath2D,
    z_next: f64,
    z_cap: f64,
    tr: f64,
    climb_ccw: bool,
    cfg: &AdaptivePocketConfig,
    region: &PocketRegion<'_>,
) -> (f64, f64) {
    let n = path.segs.len();
    if n < 2 {
        emit_contour_path_moves_scaled(
            moves,
            path,
            z_next,
            cfg.linear_cut_feed,
            if tr > 0.1 { Some((tr, climb_ccw)) } else { None },
            base,
        );
        return path.end();
    }

    // Collect start point of every segment
    let mut seg_starts = Vec::with_capacity(n);
    let mut pt = path.start;
    for seg in &path.segs {
        seg_starts.push(pt);
        pt = match *seg {
            PathSeg2D::Line { to } | PathSeg2D::Arc { to, .. } => to,
        };
    }

    let ae = cfg.effective_ae_mm.max(0.15);
    let mut cur = path.start;

    for i in 0..n {
        let seg = &path.segs[i];
        let next_idx = (i + 1) % n;
        let next_seg = &path.segs[next_idx];

        match (seg, next_seg) {
            // Two consecutive straight lines meeting at a sharp corner vertex `v`
            (&PathSeg2D::Line { to: v }, &PathSeg2D::Line { to: b }) => {
                let a = cur;
                let d1x = v.0 - a.0;
                let d1y = v.1 - a.1;
                let len1 = d1x.hypot(d1y);
                let d2x = b.0 - v.0;
                let d2y = b.1 - v.1;
                let len2 = d2x.hypot(d2y);
                let mut did_relief = false;

                if len1 > 0.4 && len2 > 0.4 {
                    let u1 = (d1x / len1, d1y / len1);
                    let u2 = (d2x / len2, d2y / len2);
                    let cross = u1.0 * u2.1 - u1.1 * u2.0;
                    let is_concave_turn = if climb_ccw { cross > 0.15 } else { cross < -0.15 };
                    let dot = (u1.0 * u2.0 + u1.1 * u2.1).clamp(-1.0, 1.0);
                    let beta = dot.acos(); // turn angle (PI/2 for 90 deg corner)
                    if is_concave_turn && beta > 25.0_f64.to_radians() && beta < 170.0_f64.to_radians() {
                        let sin_half_alpha = (0.5 * beta).cos().max(0.15);
                        let tan_half_beta = (0.5 * beta).tan().max(0.15);
                        let wedge_factor = (1.0 / sin_half_alpha) - 1.0;
                        let d_corner = (tr + ae) * wedge_factor + ae;
                        if d_corner > ae * 1.15 && wedge_factor > 0.05 {
                            let max_trim = (len1 * 0.42).min(len2 * 0.42);
                            let r_start = (d_corner / wedge_factor).min(max_trim / tan_half_beta);
                            let actual_depth = r_start * wedge_factor;
                            if r_start > 0.3 && actual_depth > ae * 0.75 {
                                let n_bites = ((actual_depth / ae).ceil() as usize).clamp(2, 6);
                                // Outward bisector pointing toward corner V
                                let bx_raw = u1.0 - u2.0;
                                let by_raw = u1.1 - u2.1;
                                let blen = bx_raw.hypot(by_raw).max(1e-9);
                                let bhat = (bx_raw / blen, by_raw / blen);

                                // Emit progressive rounded corner-relief bites marching into corner V
                                let mut all_valid = true;
                                let mut bites: Vec<((f64, f64), (f64, f64), (f64, f64))> = Vec::new();
                                for m in 1..n_bites {
                                    let frac = 1.0 - (m as f64) / (n_bites as f64);
                                    let r_m = r_start * frac;
                                    if r_m < 0.15 {
                                        continue;
                                    }
                                    let trim_m = r_m * tan_half_beta;
                                    let t1 = (v.0 - u1.0 * trim_m, v.1 - u1.1 * trim_m);
                                    let t2 = (v.0 + u2.0 * trim_m, v.1 + u2.1 * trim_m);
                                    let ctr = (
                                        v.0 - bhat.0 * (r_m / sin_half_alpha),
                                        v.1 - bhat.1 * (r_m / sin_half_alpha),
                                    );
                                    let mid = (ctr.0 + bhat.0 * r_m, ctr.1 + bhat.1 * r_m);
                                    if region.is_valid(t1) && region.is_valid(t2) && region.is_valid(mid) {
                                        bites.push((t1, t2, ctr));
                                    } else {
                                        all_valid = false;
                                        break;
                                    }
                                }
                                if all_valid && !bites.is_empty() {
                                    did_relief = true;
                                    for &(t1, t2, ctr) in &bites {
                                        if (t1.0 - cur.0).hypot(t1.1 - cur.1) > 1e-4 {
                                            moves.push(Move {
                                                kind: "linear".into(),
                                                x: Some(t1.0),
                                                y: Some(t1.1),
                                                z: Some(z_next),
                                                feed: Some(cfg.linear_cut_feed),
                                                feed_mode: Some("mm_min".into()),
                                                ..base.clone()
                                            });
                                        }
                                        // Smooth corner-relief peel arc
                                        let mut pre_len = moves.len();
                                        emit_scaled_arc(
                                            moves,
                                            base,
                                            t1,
                                            t2,
                                            ctr,
                                            climb_ccw,
                                            z_next,
                                            cfg.linear_cut_feed,
                                            tr,
                                            climb_ccw,
                                            cfg.max_feed_mm_min,
                                        );
                                        if moves.len() > pre_len {
                                            moves[pre_len].meta = json!({ "corner_relief": true });
                                        }
                                        let _ = &mut pre_len;
                                        cur = t2;
                                        // Micro-lift open-air return back toward incoming wall for deeper bite
                                        let ret_pt = (
                                            v.0 - u1.0 * (max_trim * 0.85).min((v.0 - t1.0).hypot(v.1 - t1.1) + 0.3),
                                            v.1 - u1.1 * (max_trim * 0.85).min((v.0 - t1.0).hypot(v.1 - t1.1) + 0.3),
                                        );
                                        if region.segment_valid(cur, ret_pt) {
                                            emit_micro_lift_return(moves, base, cur, ret_pt, z_next, z_cap, cfg);
                                            cur = ret_pt;
                                        } else {
                                            emit_micro_lift_return(moves, base, cur, t1, z_next, z_cap, cfg);
                                            cur = t1;
                                        }
                                    }
                                    // Final bite right into the actual corner V
                                    if (v.0 - cur.0).hypot(v.1 - cur.1) > 1e-4 {
                                        moves.push(Move {
                                            kind: "linear".into(),
                                            x: Some(v.0),
                                            y: Some(v.1),
                                            z: Some(z_next),
                                            feed: Some(cfg.linear_cut_feed),
                                            feed_mode: Some("mm_min".into()),
                                            ..base.clone()
                                        });
                                        cur = v;
                                    }
                                }
                            }
                        }
                    }
                }

                if !did_relief && (v.0 - cur.0).hypot(v.1 - cur.1) > 1e-4 {
                    moves.push(Move {
                        kind: "linear".into(),
                        x: Some(v.0),
                        y: Some(v.1),
                        z: Some(z_next),
                        feed: Some(cfg.linear_cut_feed),
                        feed_mode: Some("mm_min".into()),
                        ..base.clone()
                    });
                    cur = v;
                }
            }
            // Straight line followed by a tight concave corner fillet arc (e.g. rounded rect)
            (&PathSeg2D::Line { to: arc_start }, &PathSeg2D::Arc { to: arc_end, center, ccw }) => {
                let r_fillet = (arc_start.0 - center.0).hypot(arc_start.1 - center.1);
                let is_tight_concave = ccw == climb_ccw && r_fillet < tr * 1.25 && r_fillet > 0.05;
                let a = cur;
                let d1x = arc_start.0 - a.0;
                let d1y = arc_start.1 - a.1;
                let len1 = d1x.hypot(d1y);

                // Measure arc sweep angle
                let a0 = (arc_start.1 - center.1).atan2(arc_start.0 - center.0);
                let a1 = (arc_end.1 - center.1).atan2(arc_end.0 - center.0);
                let mut sweep = a1 - a0;
                if ccw {
                    while sweep <= 0.0 {
                        sweep += 2.0 * PI;
                    }
                } else {
                    while sweep >= 0.0 {
                        sweep -= 2.0 * PI;
                    }
                }
                let beta = sweep.abs();

                let mut did_relief = false;
                if is_tight_concave && len1 > 0.5 && beta > 35.0_f64.to_radians() && beta < 150.0_f64.to_radians() {
                    let sin_half_alpha = (0.5 * beta).cos().max(0.15);
                    let wedge_factor = (1.0 / sin_half_alpha) - 1.0;
                    let d_corner = (tr + ae - r_fillet).max(0.0) * wedge_factor + ae;
                    if d_corner > ae * 1.25 {
                        // Compute corner apex and outgoing tangent
                        let u1 = (d1x / len1, d1y / len1);
                        let tan_half = (0.5 * beta).tan().max(0.15);
                        let v_sharp = (
                            arc_start.0 + u1.0 * (r_fillet * tan_half),
                            arc_start.1 + u1.1 * (r_fillet * tan_half),
                        );
                        let mid_ang = a0 + 0.5 * sweep;
                        let bhat = (mid_ang.cos(), mid_ang.sin());
                        let next_after = &path.segs[(next_idx + 1) % n];
                        let len2 = match next_after {
                            PathSeg2D::Line { to: p2 } => (p2.0 - arc_end.0).hypot(p2.1 - arc_end.1),
                            _ => 0.0,
                        };
                        let max_extra = ((len1 * 0.4).min(len2 * 0.4)).max(0.0);
                        let r_max = (r_fillet + d_corner / wedge_factor).min(r_fillet + max_extra / tan_half);
                        let extra_depth = (r_max - r_fillet) * wedge_factor;
                        if extra_depth > ae * 0.7 && r_max > r_fillet + 0.3 {
                            let n_bites = ((extra_depth / ae).ceil() as usize).clamp(2, 5);
                            let u2 = match next_after {
                                PathSeg2D::Line { to: p2 } if len2 > 1e-4 => {
                                    ((p2.0 - arc_end.0) / len2, (p2.1 - arc_end.1) / len2)
                                }
                                _ => (0.0, 0.0),
                            };
                            if u2.0.hypot(u2.1) > 0.5 {
                                let mut bites = Vec::new();
                                let mut all_ok = true;
                                for m in 1..n_bites {
                                    let frac = 1.0 - (m as f64) / (n_bites as f64);
                                    let r_m = r_fillet + (r_max - r_fillet) * frac;
                                    let trim_m = r_m * tan_half;
                                    let t1 = (v_sharp.0 - u1.0 * trim_m, v_sharp.1 - u1.1 * trim_m);
                                    let t2 = (v_sharp.0 + u2.0 * trim_m, v_sharp.1 + u2.1 * trim_m);
                                    let ctr = (
                                        v_sharp.0 - bhat.0 * (r_m / sin_half_alpha),
                                        v_sharp.1 - bhat.1 * (r_m / sin_half_alpha),
                                    );
                                    let mid = (ctr.0 + bhat.0 * r_m, ctr.1 + bhat.1 * r_m);
                                    if region.is_valid(t1) && region.is_valid(t2) && region.is_valid(mid) {
                                        bites.push((t1, t2, ctr));
                                    } else {
                                        all_ok = false;
                                        break;
                                    }
                                }
                                if all_ok && !bites.is_empty() {
                                    did_relief = true;
                                    for &(t1, t2, ctr) in &bites {
                                        if (t1.0 - cur.0).hypot(t1.1 - cur.1) > 1e-4 {
                                            moves.push(Move {
                                                kind: "linear".into(),
                                                x: Some(t1.0),
                                                y: Some(t1.1),
                                                z: Some(z_next),
                                                feed: Some(cfg.linear_cut_feed),
                                                feed_mode: Some("mm_min".into()),
                                                ..base.clone()
                                            });
                                        }
                                        let pre_len = moves.len();
                                        emit_scaled_arc(
                                            moves,
                                            base,
                                            t1,
                                            t2,
                                            ctr,
                                            ccw,
                                            z_next,
                                            cfg.linear_cut_feed,
                                            tr,
                                            climb_ccw,
                                            cfg.max_feed_mm_min,
                                        );
                                        if moves.len() > pre_len {
                                            moves[pre_len].meta = json!({ "corner_relief": true });
                                        }
                                        cur = t2;
                                        emit_micro_lift_return(moves, base, cur, t1, z_next, z_cap, cfg);
                                        cur = t1;
                                    }
                                    if (arc_start.0 - cur.0).hypot(arc_start.1 - cur.1) > 1e-4 {
                                        moves.push(Move {
                                            kind: "linear".into(),
                                            x: Some(arc_start.0),
                                            y: Some(arc_start.1),
                                            z: Some(z_next),
                                            feed: Some(cfg.linear_cut_feed),
                                            feed_mode: Some("mm_min".into()),
                                            ..base.clone()
                                        });
                                        cur = arc_start;
                                    }
                                }
                            }
                        }
                    }
                }
                if !did_relief && (arc_start.0 - cur.0).hypot(arc_start.1 - cur.1) > 1e-4 {
                    moves.push(Move {
                        kind: "linear".into(),
                        x: Some(arc_start.0),
                        y: Some(arc_start.1),
                        z: Some(z_next),
                        feed: Some(cfg.linear_cut_feed),
                        feed_mode: Some("mm_min".into()),
                        ..base.clone()
                    });
                    cur = arc_start;
                }
            }
            (&PathSeg2D::Arc { to, center, ccw }, _) => {
                emit_scaled_arc(
                    moves,
                    base,
                    cur,
                    to,
                    center,
                    ccw,
                    z_next,
                    cfg.linear_cut_feed,
                    tr,
                    climb_ccw,
                    cfg.max_feed_mm_min,
                );
                cur = to;
            }
        }
    }
    cur
}

/// Sample valid 1D intervals along a scanline `origin + t * dir` (for `t in [t_min, t_max]`)
/// where `region.clearance(pt) >= 0`.
fn valid_scan_intervals(
    region: &PocketRegion<'_>,
    origin: (f64, f64),
    dir: (f64, f64),
    t_min: f64,
    t_max: f64,
    step: f64,
) -> Vec<(f64, f64)> {
    let span = t_max - t_min;
    if span <= 0.1 {
        return Vec::new();
    }
    let n = ((span / step).ceil() as usize).clamp(8, 512);
    let dt = span / (n as f64);
    let mut intervals = Vec::new();
    let mut in_seg = false;
    let mut seg_start = t_min;

    let refine = |t_out: f64, t_in: f64| -> f64 {
        let mut lo = t_out;
        let mut hi = t_in;
        for _ in 0..8 {
            let mid = 0.5 * (lo + hi);
            let p = (origin.0 + dir.0 * mid, origin.1 + dir.1 * mid);
            if region.clearance(p) >= 0.0 {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        hi
    };

    for i in 0..=n {
        let t = t_min + (i as f64) * dt;
        let p = (origin.0 + dir.0 * t, origin.1 + dir.1 * t);
        let ok = region.clearance(p) >= 0.0;
        if ok && !in_seg {
            seg_start = if i == 0 {
                t
            } else {
                refine(t - dt, t)
            };
            in_seg = true;
        } else if !ok && in_seg {
            let seg_end = refine(t, t - dt);
            if seg_end - seg_start >= 0.15 {
                intervals.push((seg_start, seg_end));
            }
            in_seg = false;
        }
    }
    if in_seg && t_max - seg_start >= 0.15 {
        intervals.push((seg_start, t_max));
    }
    intervals
}

/// Check whether a world XY tool-center point collides with any active strap clamp at `z_next`.
fn point_blocked_by_clamps(
    pt: (f64, f64),
    z_next: f64,
    tool: &HashMap<String, EvalVal>,
    active_clamps: &[StageClamp],
) -> bool {
    for c in active_clamps {
        if let Some(margin) = crate::workholding_stages::effective_radial_margin(tool, z_next, c.z_top, 0.5) {
            if c.blocks_xy(pt.0, pt.1, margin) {
                return true;
            }
        }
    }
    false
}

/// Check whether a straight XY segment collides with any active strap clamp at `z_next`.
fn segment_blocked_by_clamps(
    a: (f64, f64),
    b: (f64, f64),
    z_next: f64,
    tool: &HashMap<String, EvalVal>,
    active_clamps: &[StageClamp],
) -> bool {
    if active_clamps.is_empty() {
        return false;
    }
    let len = (b.0 - a.0).hypot(b.1 - a.1);
    let steps = ((len / 1.0).ceil() as usize).clamp(2, 160);
    for s in 0..=steps {
        let t = (s as f64) / (steps as f64);
        let p = (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t);
        if point_blocked_by_clamps(p, z_next, tool, active_clamps) {
            return true;
        }
    }
    false
}

/// Check whether any point along a `ContourPath2D` collides with any active strap clamp at `z_next`.
fn path_blocked_by_clamps(
    path: &ContourPath2D,
    z_next: f64,
    tool: &HashMap<String, EvalVal>,
    active_clamps: &[StageClamp],
) -> bool {
    if active_clamps.is_empty() {
        return false;
    }
    if point_blocked_by_clamps(path.start, z_next, tool, active_clamps) {
        return true;
    }
    let mut cur = path.start;
    for seg in &path.segs {
        match *seg {
            PathSeg2D::Line { to } => {
                if segment_blocked_by_clamps(cur, to, z_next, tool, active_clamps) {
                    return true;
                }
                cur = to;
            }
            PathSeg2D::Arc { to, center, ccw } => {
                let r = (cur.0 - center.0).hypot(cur.1 - center.1);
                let a0 = (cur.1 - center.1).atan2(cur.0 - center.0);
                let a1 = (to.1 - center.1).atan2(to.0 - center.0);
                let mut sweep = a1 - a0;
                if ccw {
                    while sweep <= 0.0 {
                        sweep += std::f64::consts::TAU;
                    }
                } else {
                    while sweep >= 0.0 {
                        sweep -= std::f64::consts::TAU;
                    }
                }
                let steps = ((r * sweep.abs() / 1.0).ceil() as usize).clamp(4, 96);
                for k in 0..=steps {
                    let ang = a0 + sweep * (k as f64 / steps as f64);
                    let pt = (center.0 + r * ang.cos(), center.1 + r * ang.sin());
                    if point_blocked_by_clamps(pt, z_next, tool, active_clamps) {
                        return true;
                    }
                }
                cur = to;
            }
        }
    }
    false
}

/// Liang-Barsky exact parametric clipping of segment `a -> b` to axis-aligned box `[x0, x1] x [y0, y1]`.
fn clip_segment_to_box(
    a: (f64, f64),
    b: (f64, f64),
    x0: f64,
    x1: f64,
    y0: f64,
    y1: f64,
) -> Option<((f64, f64), (f64, f64))> {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let mut t0 = 0.0_f64;
    let mut t1 = 1.0_f64;
    let checks = [
        (-dx, a.0 - x0),
        (dx, x1 - a.0),
        (-dy, a.1 - y0),
        (dy, y1 - a.1),
    ];
    for (p, q) in checks {
        if !q.is_finite() {
            continue;
        }
        if p.abs() < 1e-12 {
            if q < -1e-6 {
                return None;
            }
        } else {
            let r = q / p;
            if p < 0.0 {
                if r > t1 {
                    return None;
                }
                if r > t0 {
                    t0 = r;
                }
            } else {
                if r < t0 {
                    return None;
                }
                if r < t1 {
                    t1 = r;
                }
            }
        }
    }
    if t1 <= t0 + 1e-7 {
        return None;
    }
    let pa = (a.0 + dx * t0, a.1 + dy * t0);
    let pb = (a.0 + dx * t1, a.1 + dy * t1);
    if (pb.0 - pa.0).hypot(pb.1 - pa.1) <= 1e-4 {
        None
    } else {
        Some((pa, pb))
    }
}

/// Clip a `ContourPath2D` to `[x0, x1] x [y0, y1]`, merging wrap-around runs on closed loops
/// so closed walls stay one continuous climb-milled path extending past open edges.
fn clip_contour_path_to_box(
    path: &ContourPath2D,
    x0: f64,
    x1: f64,
    y0: f64,
    y1: f64,
) -> Vec<ContourPath2D> {
    let in_box = |p: (f64, f64)| -> bool {
        p.0 >= x0 - 1e-4 && p.0 <= x1 + 1e-4 && p.1 >= y0 - 1e-4 && p.1 <= y1 + 1e-4
    };
    let is_closed = !path.segs.is_empty() && {
        let e = path.end();
        (e.0 - path.start.0).hypot(e.1 - path.start.1) < 1e-3
    };

    let mut runs: Vec<ContourPath2D> = Vec::new();
    let mut push_seg = |start_pt: (f64, f64), seg: PathSeg2D| {
        if let Some(last) = runs.last_mut() {
            let le = last.end();
            if (le.0 - start_pt.0).hypot(le.1 - start_pt.1) < 1e-3 {
                last.segs.push(seg);
                return;
            }
        }
        runs.push(ContourPath2D {
            start: start_pt,
            segs: vec![seg],
        });
    };

    let mut cur = path.start;
    for seg in &path.segs {
        match *seg {
            PathSeg2D::Line { to } => {
                if let Some((pa, pb)) = clip_segment_to_box(cur, to, x0, x1, y0, y1) {
                    push_seg(pa, PathSeg2D::Line { to: pb });
                }
                cur = to;
            }
            PathSeg2D::Arc { to, center, ccw } => {
                let r = (cur.0 - center.0).hypot(cur.1 - center.1);
                let a0 = (cur.1 - center.1).atan2(cur.0 - center.0);
                let a1 = (to.1 - center.1).atan2(to.0 - center.0);
                let mut sweep = a1 - a0;
                if ccw {
                    while sweep <= 0.0 {
                        sweep += std::f64::consts::TAU;
                    }
                } else {
                    while sweep >= 0.0 {
                        sweep -= std::f64::consts::TAU;
                    }
                }
                let mid_ang = a0 + 0.5 * sweep;
                let mid = (center.0 + r * mid_ang.cos(), center.1 + r * mid_ang.sin());
                if in_box(cur) && in_box(to) && in_box(mid) {
                    push_seg(cur, PathSeg2D::Arc { to, center, ccw });
                }
                cur = to;
            }
        }
    }

    if is_closed && runs.len() >= 2 {
        let first_start = runs[0].start;
        let last_end = runs.last().unwrap().end();
        if (first_start.0 - last_end.0).hypot(first_start.1 - last_end.1) < 1e-3 {
            let first = runs.remove(0);
            runs.last_mut().unwrap().segs.extend(first.segs);
        }
    }
    runs
}

/// Clip a 2D `ContourPath2D` to stay within `open_ext` outside `stock_poly`
/// (`signed_dist_poly_world(p, stock_poly) >= -open_ext`), trimming dead-air segments
/// far outside sloped/polygon stock faces while keeping closed walls extending `tr + 2.0mm`
/// past the actual polygon stock boundary.
fn clip_contour_path_to_stock_poly(
    path: &ContourPath2D,
    stock_poly: &[(f64, f64)],
    open_ext: f64,
) -> Vec<ContourPath2D> {
    let inside_ext = |p: (f64, f64)| -> bool {
        signed_dist_poly_world(p, stock_poly) >= -(open_ext + 1e-3)
    };
    let mut runs: Vec<ContourPath2D> = Vec::new();
    let mut push_seg = |start_pt: (f64, f64), seg: PathSeg2D| {
        if let Some(last) = runs.last_mut() {
            let le = last.end();
            if (le.0 - start_pt.0).hypot(le.1 - start_pt.1) < 1e-3 {
                last.segs.push(seg);
                return;
            }
        }
        runs.push(ContourPath2D {
            start: start_pt,
            segs: vec![seg],
        });
    };

    let mut cur = path.start;
    for seg in &path.segs {
        match *seg {
            PathSeg2D::Line { to } => {
                let len = (to.0 - cur.0).hypot(to.1 - cur.1);
                if len <= 1e-6 {
                    cur = to;
                    continue;
                }
                if inside_ext(cur) && inside_ext(to) {
                    push_seg(cur, PathSeg2D::Line { to });
                } else {
                    let steps = ((len / 0.5).ceil() as usize).clamp(4, 240);
                    let mut active_start: Option<(f64, f64)> = None;
                    let mut prev_pt = cur;
                    let mut prev_in = inside_ext(cur);
                    if prev_in {
                        active_start = Some(cur);
                    }
                    for k in 1..=steps {
                        let t = (k as f64) / (steps as f64);
                        let pt = (cur.0 + (to.0 - cur.0) * t, cur.1 + (to.1 - cur.1) * t);
                        let cur_in = inside_ext(pt);
                        if !prev_in && cur_in {
                            // Binary refine entry point
                            let mut lo = prev_pt;
                            let mut hi = pt;
                            for _ in 0..8 {
                                let mid = (0.5 * (lo.0 + hi.0), 0.5 * (lo.1 + hi.1));
                                if inside_ext(mid) {
                                    hi = mid;
                                } else {
                                    lo = mid;
                                }
                            }
                            active_start = Some(hi);
                        } else if prev_in && !cur_in {
                            // Binary refine exit point
                            let mut lo = prev_pt;
                            let mut hi = pt;
                            for _ in 0..8 {
                                let mid = (0.5 * (lo.0 + hi.0), 0.5 * (lo.1 + hi.1));
                                if inside_ext(mid) {
                                    lo = mid;
                                } else {
                                    hi = mid;
                                }
                            }
                            if let Some(s_pt) = active_start.take() {
                                if (lo.0 - s_pt.0).hypot(lo.1 - s_pt.1) > 1e-4 {
                                    push_seg(s_pt, PathSeg2D::Line { to: lo });
                                }
                            }
                        }
                        prev_pt = pt;
                        prev_in = cur_in;
                    }
                    if let Some(s_pt) = active_start.take() {
                        if (to.0 - s_pt.0).hypot(to.1 - s_pt.1) > 1e-4 {
                            push_seg(s_pt, PathSeg2D::Line { to });
                        }
                    }
                }
                cur = to;
            }
            PathSeg2D::Arc { to, center, ccw } => {
                let r = (cur.0 - center.0).hypot(cur.1 - center.1);
                let a0 = (cur.1 - center.1).atan2(cur.0 - center.0);
                let a1 = (to.1 - center.1).atan2(to.0 - center.0);
                let mut sweep = a1 - a0;
                if ccw {
                    while sweep <= 0.0 {
                        sweep += std::f64::consts::TAU;
                    }
                } else {
                    while sweep >= 0.0 {
                        sweep -= std::f64::consts::TAU;
                    }
                }
                let mid_ang = a0 + 0.5 * sweep;
                let mid = (center.0 + r * mid_ang.cos(), center.1 + r * mid_ang.sin());
                if inside_ext(cur) && inside_ext(to) && inside_ext(mid) {
                    push_seg(cur, PathSeg2D::Arc { to, center, ccw });
                }
                cur = to;
            }
        }
    }
    runs
}

/// Build continuous climb-milled closed-wall cleanup paths for an open pocket, extending
/// `tool_r + OPEN_SIDE_EXTRA_MARGIN_MM` past every unblocked open edge (zero wall scallops,
/// exact closed-corner fillets, zero open-edge thin sliver).
#[allow(clippy::too_many_arguments)]
fn build_open_pocket_wall_cleanup_paths(
    cont: &EvaluatedContour,
    tf: &Transform2D,
    stock: StockBox2D,
    stock_poly: Option<&[(f64, f64)]>,
    open: OpenEdges,
    tr: f64,
    keep: f64,
    cut_dir: &str,
    island_keepouts: &[&IslandKeepout2D],
) -> Vec<ContourPath2D> {
    if !open.any() || contour_is_pre_offset(cont) {
        return Vec::new();
    }
    let Some((bx0, bx1, by0, by1)) = contour_world_bounds(cont, tf) else {
        return Vec::new();
    };
    let open_ext = tr + OPEN_SIDE_EXTRA_MARGIN_MM;
    let clip_x0 = if open.neg_x {
        stock.x_min - open_ext
    } else {
        f64::NEG_INFINITY
    };
    let clip_x1 = if open.pos_x {
        stock.x_max + open_ext
    } else {
        f64::INFINITY
    };
    let clip_y0 = if open.neg_y {
        stock.y_min - open_ext
    } else {
        f64::NEG_INFINITY
    };
    let clip_y1 = if open.pos_y {
        stock.y_max + open_ext
    } else {
        f64::INFINITY
    };

    let mut raw_paths: Vec<ContourPath2D> = Vec::new();

    // 1. Axis-aligned rect: exact analytic open-side extension preserving closed corner fillets!
    let is_axis_aligned = tf.b.abs() < 1e-6 && tf.c.abs() < 1e-6;
    if is_axis_aligned && cont.items.len() == 1 && cont.items[0].kind == "rect" {
        let it = &cont.items[0];
        let ang = q_or(it.fields.get("angle"), 0.0);
        if ang.abs() < 1e-6 {
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let (w, h) = tuple_xy(it.fields.get("size")).unwrap_or((0.0, 0.0));
            if w > 1e-6 && h > 1e-6 {
                let p0 = tf.apply_xy(cx - w * 0.5, cy - h * 0.5);
                let p1 = tf.apply_xy(cx + w * 0.5, cy + h * 0.5);
                let mut rx0 = p0.0.min(p1.0);
                let mut rx1 = p0.0.max(p1.0);
                let mut ry0 = p0.1.min(p1.1);
                let mut ry1 = p0.1.max(p1.1);
                let cr = q_or(it.fields.get("corner_rad"), 0.0).clamp(0.0, (w.min(h) * 0.5) - 1e-6);
                let ext_rect = open_ext + keep + cr + 1.5;
                if open.neg_x {
                    rx0 = rx0.min(stock.x_min) - ext_rect;
                }
                if open.pos_x {
                    rx1 = rx1.max(stock.x_max) + ext_rect;
                }
                if open.neg_y {
                    ry0 = ry0.min(stock.y_min) - ext_rect;
                }
                if open.pos_y {
                    ry1 = ry1.max(stock.y_max) + ext_rect;
                }
                let mut fields = HashMap::new();
                fields.insert(
                    "center".into(),
                    EvalVal::Tuple(vec![
                        EvalVal::Qty(Quantity::mm(0.5 * (rx0 + rx1))),
                        EvalVal::Qty(Quantity::mm(0.5 * (ry0 + ry1))),
                    ]),
                );
                fields.insert(
                    "size".into(),
                    EvalVal::Tuple(vec![
                        EvalVal::Qty(Quantity::mm(rx1 - rx0)),
                        EvalVal::Qty(Quantity::mm(ry1 - ry0)),
                    ]),
                );
                if cr > 1e-6 {
                    fields.insert("corner_rad".into(), EvalVal::Qty(Quantity::mm(cr)));
                }
                let ext_cont = EvaluatedContour {
                    name: cont.name.clone(),
                    items: vec![EvaluatedContourItem {
                        kind: "rect".into(),
                        fields,
                    }],
                    span: cont.span,
                };
                raw_paths = contour_paths(&ext_cont, -keep, &Transform2D::default(), true, cut_dir);
            }
        }
    }

    // 2. General polygon fallback: extrude open stock edges outward, inset, and clip to box.
    if raw_paths.is_empty() {
        if let Some(raw_poly) = contour_to_polygon(cont) {
            let mut world_poly: Vec<(f64, f64)> = raw_poly
                .into_iter()
                .map(|(lx, ly)| tf.apply_xy(lx, ly))
                .collect();
            if world_poly.len() > 2 {
                let first = world_poly[0];
                if let Some(&last) = world_poly.last() {
                    if (first.0 - last.0).hypot(first.1 - last.1) < 1e-6 {
                        world_poly.pop();
                    }
                }
            }
            let n = world_poly.len();
            if n >= 3 {
                let ext_p = open_ext + keep + 2.0;
                let poly_ext_opt = stock_poly.and_then(|spoly| {
                    extrude_open_polygon_with_stock_poly(&world_poly, stock, spoly, open, ext_p)
                });
                let ext_poly = if let Some(ep) = poly_ext_opt {
                    ep
                } else {
                    let ref_x_min = stock.x_min.max(bx0);
                    let ref_x_max = stock.x_max.min(bx1);
                    let ref_y_min = stock.y_min.max(by0);
                    let ref_y_max = stock.y_max.min(by1);

                    #[derive(Clone, Copy, PartialEq, Eq)]
                    enum OFace {
                        None,
                        NegX,
                        PosX,
                        NegY,
                        PosY,
                    }
                    let mut efaces = Vec::with_capacity(n);
                    for i in 0..n {
                        let a = world_poly[i];
                        let b = world_poly[(i + 1) % n];
                        let f = if open.neg_x && a.0 <= ref_x_min + OPEN_FACE_TOL_MM && b.0 <= ref_x_min + OPEN_FACE_TOL_MM {
                            OFace::NegX
                        } else if open.pos_x && a.0 >= ref_x_max - OPEN_FACE_TOL_MM && b.0 >= ref_x_max - OPEN_FACE_TOL_MM {
                            OFace::PosX
                        } else if open.neg_y && a.1 <= ref_y_min + OPEN_FACE_TOL_MM && b.1 <= ref_y_min + OPEN_FACE_TOL_MM {
                            OFace::NegY
                        } else if open.pos_y && a.1 >= ref_y_max - OPEN_FACE_TOL_MM && b.1 >= ref_y_max - OPEN_FACE_TOL_MM {
                            OFace::PosY
                        } else {
                            OFace::None
                        };
                        efaces.push(f);
                    }
                    let proj = |p: (f64, f64), f: OFace| -> (f64, f64) {
                        match f {
                            OFace::NegX => (p.0.min(stock.x_min) - ext_p, p.1),
                            OFace::PosX => (p.0.max(stock.x_max) + ext_p, p.1),
                            OFace::NegY => (p.0, p.1.min(stock.y_min) - ext_p),
                            OFace::PosY => (p.0, p.1.max(stock.y_max) + ext_p),
                            OFace::None => p,
                        }
                    };
                    let mut ep: Vec<(f64, f64)> = Vec::with_capacity(n + 8);
                    let mut push_d = |p: (f64, f64)| {
                        if ep.last().is_none_or(|&q| (p.0 - q.0).hypot(p.1 - q.1) > 1e-6) {
                            ep.push(p);
                        }
                    };
                    for i in 0..n {
                        let v = world_poly[i];
                        let pf = efaces[(i + n - 1) % n];
                        let nf = efaces[i];
                        match (pf, nf) {
                            (OFace::None, OFace::None) => push_d(v),
                            (OFace::None, f) => {
                                push_d(v);
                                push_d(proj(v, f));
                            }
                            (f, OFace::None) => {
                                push_d(proj(v, f));
                                push_d(v);
                            }
                            (f1, f2) if f1 == f2 => push_d(proj(v, f1)),
                            (f1, f2) => {
                                let is_opp = matches!(
                                    (f1, f2),
                                    (OFace::NegX, OFace::PosX)
                                        | (OFace::PosX, OFace::NegX)
                                        | (OFace::NegY, OFace::PosY)
                                        | (OFace::PosY, OFace::NegY)
                                );
                                if is_opp {
                                    push_d(proj(v, f1));
                                    push_d(proj(v, f2));
                                } else {
                                    push_d(proj(proj(v, f1), f2));
                                }
                            }
                        }
                    }
                    ep
                };
                if ext_poly.len() >= 3 {
                    let pts_eval = EvalVal::List(
                        ext_poly
                            .into_iter()
                            .map(|(x, y)| {
                                EvalVal::Tuple(vec![
                                    EvalVal::Qty(Quantity::mm(x)),
                                    EvalVal::Qty(Quantity::mm(y)),
                                ])
                            })
                            .collect(),
                    );
                    let mut fields = HashMap::new();
                    fields.insert("points".into(), pts_eval);
                    let ext_cont = EvaluatedContour {
                        name: cont.name.clone(),
                        items: vec![EvaluatedContourItem {
                            kind: "polygon".into(),
                            fields,
                        }],
                        span: cont.span,
                    };
                    raw_paths = contour_paths(&ext_cont, -keep, &Transform2D::default(), true, cut_dir);
                }
            }
        }
    }

    let mut out = Vec::new();
    for rp in raw_paths {
        for box_clipped in clip_contour_path_to_box(&rp, clip_x0, clip_x1, clip_y0, clip_y1) {
            let poly_clipped = match stock_poly {
                Some(spoly) => clip_contour_path_to_stock_poly(&box_clipped, spoly, open_ext),
                None => vec![box_clipped],
            };
            for clipped in poly_clipped {
                let isl_clipped = if island_keepouts.is_empty() {
                    vec![clipped]
                } else {
                    wall_loop_outside_island_refs(&clipped, island_keepouts)
                        .unwrap_or_else(|| vec![clipped])
                };
                for p in isl_clipped {
                    if !p.segs.is_empty() {
                        out.push(p);
                    }
                }
            }
        }
    }
    out
}

/// Emit climb-milled directional peel slices advancing along `n_dir` from `s_start` to `s_end`
/// in steps of `<= ae_eff`, with floor micro-lift return chords (or safe Z transfer if an
/// island/wall/clamp blocks the return chord).
#[allow(clippy::too_many_arguments)]
fn emit_directional_peel_slices(
    moves: &mut Vec<Move>,
    base: &Move,
    region: &PocketRegion<'_>,
    grid: &mut StockGrid,
    origin_ref: (f64, f64),
    n_dir: (f64, f64),
    s_start: f64,
    s_end: f64,
    t_min: f64,
    t_max: f64,
    z_cur: f64,
    z_next: f64,
    z_cap: f64,
    safe_link_z: f64,
    clearance_z: f64,
    plunge_feed: f64,
    tr: f64,
    climb: bool,
    cfg: &AdaptivePocketConfig,
    tool: &HashMap<String, EvalVal>,
    active_clamps: &[StageClamp],
    direct_horizontal_first_entry: bool,
    cur_pos: &mut Option<(f64, f64)>,
) {
    let total_s = s_end - s_start;
    if total_s <= 0.05 {
        return;
    }
    // Climb milling: uncut solid is ahead in +n_dir -> solid must be on RIGHT of travel vector `t_dir`.
    // Rotate n_dir by +90 deg CCW -> (-n_y, n_x) puts n_dir on the RIGHT of travel!
    let t_dir = if climb {
        (-n_dir.1, n_dir.0)
    } else {
        (n_dir.1, -n_dir.0)
    };
    let ae = if direct_horizontal_first_entry {
        cfg.effective_ae_mm.min(tr).max(0.15)
    } else {
        cfg.effective_ae_mm.max(0.15)
    };
    let n_steps = ((total_s / ae).ceil() as usize).max(1);
    let ds = total_s / (n_steps as f64);
    let disengage = (ae * 0.35).clamp(0.15, 0.5);
    let scan_step = (ae * 0.4).clamp(0.25, 0.6);
    let mut is_first_slice_from_open_air = direct_horizontal_first_entry;

    for k in 1..=n_steps {
        let s = s_start + (k as f64) * ds;
        let slice_origin = (origin_ref.0 + n_dir.0 * s, origin_ref.1 + n_dir.1 * s);
        let spans = valid_scan_intervals(region, slice_origin, t_dir, t_min, t_max, scan_step);
        for (ta, tb) in spans {
            let mut p_start = (slice_origin.0 + t_dir.0 * ta, slice_origin.1 + t_dir.1 * ta);
            let mut p_end = (slice_origin.0 + t_dir.0 * tb, slice_origin.1 + t_dir.1 * tb);
            // Skip air-only slices that have no uncut stock remaining
            if !grid.segment_cuts_material(p_start, p_end, tr + 0.05) {
                continue;
            }
            // Polygon / sloped stock open-air plunge margin & dead-air lead-in trim:
            // 1. If `p_start` is closer than `tr + OPEN_SIDE_EXTRA_MARGIN_MM` to `stock_poly`
            //    (or inside `stock_poly`!), back `p_start` out along `-t_dir` into open air
            //    so vertical plunges NEVER drop onto a sloped stock edge or solid corner!
            // 2. If `p_start` is far out in empty air beyond `tr + OPEN_SIDE_EXTRA_MARGIN_MM`
            //    outside `stock_poly` (e.g. rectangular or over-extended pocket over a sawed
            //    trapezoid), advance `p_start` forward along `+t_dir` up to `tr + 2.0mm`
            //    outside `stock_poly` so the cutter skips dead-air travel!
            if let Some(spoly) = region.stock_poly {
                let req_clear = tr + OPEN_SIDE_EXTRA_MARGIN_MM;
                let cur_clear = stock_polygon_outside_clearance(p_start, spoly);
                if cur_clear < req_clear - 1e-3 {
                    let max_back = (2.5 * region.tdia + 20.0).max(15.0);
                    let mut best = p_start;
                    let mut d_back = 0.5;
                    while d_back <= max_back {
                        let cand = (p_start.0 - t_dir.0 * d_back, p_start.1 - t_dir.1 * d_back);
                        if !region.is_valid(cand)
                            || point_blocked_by_clamps(cand, z_next, tool, active_clamps)
                            || !region.segment_valid(cand, p_start)
                        {
                            break;
                        }
                        best = cand;
                        if stock_polygon_outside_clearance(cand, spoly) >= req_clear {
                            break;
                        }
                        d_back += 0.5;
                    }
                    p_start = best;
                } else if cur_clear > req_clear + 1.0 {
                    let span_len = (tb - ta).max(0.0);
                    let mut best = p_start;
                    let mut d_fwd = 0.5;
                    while d_fwd + 0.5 < span_len {
                        let cand = (p_start.0 + t_dir.0 * d_fwd, p_start.1 + t_dir.1 * d_fwd);
                        if stock_polygon_outside_clearance(cand, spoly) < req_clear {
                            break;
                        }
                        if grid.segment_cuts_material(p_start, cand, tr + 0.05) {
                            break;
                        }
                        if region.is_valid(cand)
                            && !point_blocked_by_clamps(cand, z_next, tool, active_clamps)
                        {
                            best = cand;
                        } else {
                            break;
                        }
                        d_fwd += 0.5;
                    }
                    p_start = best;
                }
                // Similarly trim dead-air exit tail on `p_end` when exiting into open air past `stock_poly`
                let end_clear = stock_polygon_outside_clearance(p_end, spoly);
                if end_clear > req_clear + 1.0 {
                    let cur_len = (p_end.0 - p_start.0).hypot(p_end.1 - p_start.1);
                    let mut best_end = p_end;
                    let mut d_back_end = 0.5;
                    while d_back_end + 0.5 < cur_len {
                        let cand = (p_end.0 - t_dir.0 * d_back_end, p_end.1 - t_dir.1 * d_back_end);
                        if stock_polygon_outside_clearance(cand, spoly) < req_clear {
                            break;
                        }
                        if grid.segment_cuts_material(cand, p_end, tr + 0.05) {
                            break;
                        }
                        if region.is_valid(cand)
                            && !point_blocked_by_clamps(cand, z_next, tool, active_clamps)
                        {
                            best_end = cand;
                        } else {
                            break;
                        }
                        d_back_end += 0.5;
                    }
                    p_end = best_end;
                }
            }
            if segment_blocked_by_clamps(p_start, p_end, z_next, tool, active_clamps) {
                continue;
            }
            // Approach start point of this peel slice
            if let Some(prev) = *cur_pos {
                let d_link = (p_start.0 - prev.0).hypot(p_start.1 - prev.1);
                if d_link > 1e-3 {
                    if is_first_slice_from_open_air
                        && region.segment_valid(prev, p_start)
                        && !segment_blocked_by_clamps(prev, p_start, z_next, tool, active_clamps)
                    {
                        // Smooth horizontal feed directly from open-air drop into the first peel pass!
                        moves.push(Move {
                            kind: "linear".into(),
                            x: Some(p_start.0),
                            y: Some(p_start.1),
                            z: Some(z_next),
                            feed: Some(cfg.linear_cut_feed),
                            feed_mode: Some("mm_min".into()),
                            ..base.clone()
                        });
                        grid.clear_segment(prev, p_start, tr);
                    } else {
                        // Prefer a slightly backed-off return point in already-cleared air.
                        // Never emit a micro-lift return chord through uncut stock (which moves at
                        // 3x reposition_feed only ~0.2mm above the current floor, still below stock top).
                        let back_pt = (p_start.0 - n_dir.0 * disengage, p_start.1 - n_dir.1 * disengage);
                        let ret_target = if region.is_valid(back_pt)
                            && !point_blocked_by_clamps(back_pt, z_next, tool, active_clamps)
                        {
                            back_pt
                        } else {
                            p_start
                        };
                        let direct_clear = region.segment_valid(prev, ret_target)
                            && !segment_blocked_by_clamps(prev, ret_target, z_next, tool, active_clamps)
                            && !grid.segment_cuts_material(prev, ret_target, tr);
                        if direct_clear {
                            emit_micro_lift_return(moves, base, prev, ret_target, z_next, z_cap, cfg);
                            if (p_start.0 - ret_target.0).hypot(p_start.1 - ret_target.1) > 1e-4 {
                                moves.push(Move {
                                    kind: "linear".into(),
                                    x: Some(p_start.0),
                                    y: Some(p_start.1),
                                    z: Some(z_next),
                                    feed: Some(cfg.linear_cut_feed),
                                    feed_mode: Some("mm_min".into()),
                                    ..base.clone()
                                });
                                grid.clear_segment(ret_target, p_start, tr);
                            }
                        } else {
                            // Try routing back along the already-cleared lane behind the previous slice
                            // (projecting p_start onto prev's normal plane), then stepping in at cut feed.
                            let s_delta = (prev.0 - p_start.0) * n_dir.0 + (prev.1 - p_start.1) * n_dir.1;
                            let lane_pt = (p_start.0 + n_dir.0 * s_delta, p_start.1 + n_dir.1 * s_delta);
                            let lane_clear = s_delta < -1e-3
                                && region.is_valid(lane_pt)
                                && !point_blocked_by_clamps(lane_pt, z_next, tool, active_clamps)
                                && region.segment_valid(prev, lane_pt)
                                && !segment_blocked_by_clamps(prev, lane_pt, z_next, tool, active_clamps)
                                && !grid.segment_cuts_material(prev, lane_pt, tr)
                                && region.segment_valid(lane_pt, p_start)
                                && !segment_blocked_by_clamps(lane_pt, p_start, z_next, tool, active_clamps)
                                && (!grid.segment_cuts_material(lane_pt, p_start, tr)
                                    || (-s_delta) <= ds + disengage + 0.15);
                            if lane_clear {
                                emit_micro_lift_return(moves, base, prev, lane_pt, z_next, z_cap, cfg);
                                moves.push(Move {
                                    kind: "linear".into(),
                                    x: Some(p_start.0),
                                    y: Some(p_start.1),
                                    z: Some(z_next),
                                    feed: Some(cfg.linear_cut_feed),
                                    feed_mode: Some("mm_min".into()),
                                    ..base.clone()
                                });
                                grid.clear_segment(lane_pt, p_start, tr);
                            } else {
                                emit_wall_backoff_before_retract(
                                    moves,
                                    base,
                                    region,
                                    prev,
                                    z_next,
                                    cfg,
                                    tool,
                                    active_clamps,
                                );
                                emit_safe_retract_transfer(
                                    moves,
                                    base,
                                    p_start,
                                    z_cur,
                                    z_next,
                                    safe_link_z,
                                    clearance_z,
                                    plunge_feed,
                                );
                            }
                        }
                    }
                }
            } else {
                // First positioning move at z_next (caller already positioned or needs plunge)
                emit_safe_retract_transfer(
                    moves,
                    base,
                    p_start,
                    z_cur,
                    z_next,
                    safe_link_z,
                    clearance_z,
                    plunge_feed,
                );
            }
            is_first_slice_from_open_air = false;

            // Cutting peel stroke (climb milling, RCT-optimized feed!)
            moves.push(Move {
                kind: "linear".into(),
                x: Some(p_end.0),
                y: Some(p_end.1),
                z: Some(z_next),
                feed: Some(cfg.linear_cut_feed),
                feed_mode: Some("mm_min".into()),
                ..base.clone()
            });
            grid.clear_segment(p_start, p_end, tr);

            // Smooth disengage slightly back into cleared space so flutes clear the solid wall before lift
            let dis_pt = (p_end.0 - n_dir.0 * disengage, p_end.1 - n_dir.1 * disengage);
            if region.is_valid(dis_pt)
                && !point_blocked_by_clamps(dis_pt, z_next, tool, active_clamps)
                && (dis_pt.0 - p_end.0).hypot(dis_pt.1 - p_end.1) > 1e-3
            {
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(dis_pt.0),
                    y: Some(dis_pt.1),
                    z: Some(z_next),
                    feed: Some(cfg.linear_cut_feed),
                    feed_mode: Some("mm_min".into()),
                    ..base.clone()
                });
                *cur_pos = Some(dis_pt);
            } else {
                *cur_pos = Some(p_end);
            }
        }
    }
}

/// Entry point called by `compiler_mill3.rs` for `pocket` operations.
///
/// Returns `true` if this pocket was compiled via Open-Pocket Outside-In, Trochoidal, or
/// 2D Constant-Engagement Adaptive Clearing; returns `false` to fall through to classic
/// closed concentric / annular / raster pocketing (preserving 100% golden regression parity).
#[allow(clippy::too_many_arguments)]
pub(crate) fn try_compile_adaptive_or_open_pocket(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    setup_rot: Option<Mat3i>,
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    cont: &EvaluatedContour,
    island_contours: &[&EvaluatedContour],
    drilled_pilots: &[(f64, f64, f64, f64, f64)],
    active_clamps: &[StageClamp],
    jaw_top_z: Option<f64>,
    tdia: f64,
    z_top: f64,
    z_bottom: f64,
    step_down: f64,
    leave_w: f64,
    leave_f: f64,
    feed: f64,
    plunge_feed: f64,
    retract_z: f64,
    clearance_z: f64,
    cut_dir: &str,
    resolved_rpm: Option<f64>,
    deepest_emitted_cut_z: f64,
    base: &Move,
    moves: &mut Vec<Move>,
) -> bool {
    if op.kind != "pocket" {
        return false;
    }
    let tr = tdia * 0.5;
    let eff_inset = if contour_is_pre_offset(cont) {
        0.0
    } else {
        tr + leave_w
    };
    let mat_env = crate::turning_geom::material_cutting_envelope(&prog.material);
    let stock = resolve_setup_stock_box_2d(prog, setup, setup_rot);
    let stock_poly = resolve_setup_stock_polygon_2d(prog, setup, setup_rot);
    let open_edges = stock
        .map(|st| {
            resolve_open_pocket_edges_with_poly(
                op,
                cont,
                &op.transform,
                st,
                stock_poly.as_deref(),
                tdia,
                leave_w,
            )
        })
        .unwrap_or_default();
    let troch_slot = if island_contours.is_empty() && !open_edges.any() {
        detect_narrow_troch_slot(cont, &op.transform, tdia, eff_inset)
    } else {
        None
    };

    let Some(cfg) = resolve_adaptive_config(
        prog,
        op,
        tool,
        tdia,
        feed,
        plunge_feed,
        resolved_rpm,
        mat_env.work_hardening,
        open_edges.any(),
        troch_slot.is_some(),
    ) else {
        return false;
    };

    let target_bot = z_bottom + leave_f;
    let safe_link_z = if active_clamps.is_empty() {
        (z_top + clearance_z).max(clearance_z).min(retract_z)
    } else {
        retract_z
    };
    let climb = cut_dir != "conventional";
    let det = op.transform.a * op.transform.d - op.transform.b * op.transform.c;
    let climb_ccw = climb ^ (det < 0.0);
    let concave_arc = if tr > 0.1 { Some((tr, climb_ccw)) } else { None };
    let mut entry_strategy = parse_entry_strategy(op, tdia);
    let (mut use_helix, mut req_helix_r, mut helix_ramp_deg) = match entry_strategy {
        EntryStrategy::Helix { req_r, ramp_deg } => (true, req_r, ramp_deg),
        _ => (false, 0.0, 2.5),
    };
    let pocket_comp_mode = resolve_mill_comp_mode(op, tool);
    let crc_code = if cut_dir == "conventional" { "G42" } else { "G41" };
    let cad_boundary = contour_to_cad_json(cont, &op.transform);
    let cad_islands: Vec<serde_json::Value> = island_contours
        .iter()
        .filter_map(|ic| contour_to_cad_json(ic, &op.transform))
        .collect();

    let mut region = PocketRegion {
        cont,
        tf: &op.transform,
        islands: island_contours,
        stock,
        stock_poly: stock_poly.as_deref(),
        open: open_edges,
        tdia,
        keep: eff_inset,
    };

    let adaptive_moves_start = moves.len();
    let stamp_adaptive_rough = |ms: &mut [Move]| {
        for mv in ms {
            if matches!(mv.kind.as_str(), "linear" | "arc_cw" | "arc_ccw") {
                let mut obj = match std::mem::take(&mut mv.meta) {
                    serde_json::Value::Object(m) => m,
                    _ => serde_json::Map::new(),
                };
                obj.insert("adaptive_rough".into(), json!(true));
                mv.meta = serde_json::Value::Object(obj);
            }
        }
    };

    // =========================================================================
    // PATH 1: OPEN-POCKET OUTSIDE-IN ENTRY & PROGRESSIVE PEELING
    // =========================================================================
    if open_edges.any() {
        if let Some(st) = stock {
            if compile_open_pocket_levels(
                op,
                tool,
                cont,
                island_contours,
                &region,
                st,
                open_edges,
                active_clamps,
                jaw_top_z,
                &cfg,
                z_top,
                target_bot,
                step_down,
                leave_w,
                leave_f,
                tr,
                plunge_feed,
                retract_z,
                safe_link_z,
                clearance_z,
                cut_dir,
                climb,
                concave_arc,
                cad_boundary.as_ref(),
                &cad_islands,
                deepest_emitted_cut_z,
                base,
                moves,
            ) {
                stamp_adaptive_rough(&mut moves[adaptive_moves_start..]);
                return true;
            }
        }
        // All open sides were blocked by active clamps/vise jaws or invalid geometry:
        // fall back cleanly to closed-pocket entry (never enter from a blocked open side!).
        region.open = OpenEdges::default();
        if !op.fields.contains_key("entry") {
            let fallback_ramp = if mat_env.work_hardening { 2.0 } else { 3.0 };
            let fallback_r = (tdia * 0.325).max(0.25);
            entry_strategy = EntryStrategy::Helix {
                req_r: fallback_r,
                ramp_deg: fallback_ramp,
            };
            use_helix = true;
            req_helix_r = fallback_r;
            helix_ramp_deg = fallback_ramp;
        }
        if !cfg.strategy.is_explicit_low_ae() && !mat_env.work_hardening {
            return false;
        }
    }

    // =========================================================================
    // PATH 2: NARROW STRAIGHT SLOT CENTER-OUT TROCHOIDAL PEELING (+ MICRO-LIFT + RCT)
    // =========================================================================
    if let Some(ts) = troch_slot {
        compile_narrow_slot_trochoidal_levels(
            op,
            cont,
            drilled_pilots,
            ts,
            &cfg,
            z_top,
            target_bot,
            step_down,
            leave_w,
            leave_f,
            tdia,
            tr,
            eff_inset,
            plunge_feed,
            retract_z,
            safe_link_z,
            clearance_z,
            cut_dir,
            use_helix,
            req_helix_r,
            helix_ramp_deg,
            pocket_comp_mode,
            crc_code,
            concave_arc,
            cad_boundary.as_ref(),
            deepest_emitted_cut_z,
            base,
            moves,
        );
        stamp_adaptive_rough(&mut moves[adaptive_moves_start..]);
        return true;
    }

    // =========================================================================
    // PATH 3: FULL 2D CONSTANT-ENGAGEMENT ADAPTIVE CLEARING (GENERAL SHAPES & ISLANDS)
    // =========================================================================
    compile_general_adaptive_levels(
        op,
        tool,
        cont,
        island_contours,
        drilled_pilots,
        active_clamps,
        &region,
        &cfg,
        z_top,
        target_bot,
        step_down,
        leave_w,
        leave_f,
        tdia,
        tr,
        eff_inset,
        plunge_feed,
        retract_z,
        safe_link_z,
        clearance_z,
        cut_dir,
        climb,
        climb_ccw,
        entry_strategy,
        use_helix,
        req_helix_r,
        helix_ramp_deg,
        pocket_comp_mode,
        crc_code,
        concave_arc,
        cad_boundary.as_ref(),
        &cad_islands,
        deepest_emitted_cut_z,
        base,
        moves,
    );
    stamp_adaptive_rough(&mut moves[adaptive_moves_start..]);
    true
}

/// Compile an open pocket entering smoothly from outside the stock face in open air.
#[allow(clippy::too_many_arguments)]
fn compile_open_pocket_levels(
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    cont: &EvaluatedContour,
    island_contours: &[&EvaluatedContour],
    region: &PocketRegion<'_>,
    stock: StockBox2D,
    open: OpenEdges,
    active_clamps: &[StageClamp],
    jaw_top_z: Option<f64>,
    cfg: &AdaptivePocketConfig,
    z_top: f64,
    target_bot: f64,
    step_down: f64,
    leave_w: f64,
    leave_f: f64,
    tr: f64,
    plunge_feed: f64,
    retract_z: f64,
    safe_link_z: f64,
    clearance_z: f64,
    cut_dir: &str,
    climb: bool,
    concave_arc: Option<(f64, bool)>,
    cad_boundary: Option<&serde_json::Value>,
    cad_islands: &[serde_json::Value],
    deepest_emitted_cut_z: f64,
    base: &Move,
    moves: &mut Vec<Move>,
) -> bool {
    let Some((bx0, bx1, by0, by1)) = contour_world_bounds(cont, &op.transform) else {
        return false;
    };
    let open_ext = tr + OPEN_SIDE_EXTRA_MARGIN_MM;

    // 1. Filter out open sides blocked by active vise jaws (when cutting at/below jaw_top_z + 0.5mm)
    //    or active strap clamps along the outward open-side extension band.
    let mut eff_open = open;
    if let Some(jtz) = jaw_top_z {
        if target_bot <= jtz + 0.5 {
            // Standard vise jaws grip ±Y faces below jaw_top_z
            eff_open.pos_y = false;
            eff_open.neg_y = false;
        }
    }
    if !active_clamps.is_empty() {
        let mid_y = 0.5 * (by0 + by1);
        let mid_x = 0.5 * (bx0 + bx1);
        if eff_open.pos_x {
            let x_out = stock.x_max + open_ext;
            let y_lo_chk = (by0 + region.keep).min(mid_y);
            let y_hi_chk = (by1 - region.keep).max(mid_y);
            if segment_blocked_by_clamps((x_out, y_lo_chk), (x_out, y_hi_chk), target_bot, tool, active_clamps)
                || segment_blocked_by_clamps((stock.x_max, mid_y), (x_out, mid_y), target_bot, tool, active_clamps)
            {
                eff_open.pos_x = false;
            }
        }
        if eff_open.neg_x {
            let x_out = stock.x_min - open_ext;
            let y_lo_chk = (by0 + region.keep).min(mid_y);
            let y_hi_chk = (by1 - region.keep).max(mid_y);
            if segment_blocked_by_clamps((x_out, y_lo_chk), (x_out, y_hi_chk), target_bot, tool, active_clamps)
                || segment_blocked_by_clamps((stock.x_min, mid_y), (x_out, mid_y), target_bot, tool, active_clamps)
            {
                eff_open.neg_x = false;
            }
        }
        if eff_open.pos_y {
            let y_out = stock.y_max + open_ext;
            let x_lo_chk = (bx0 + region.keep).min(mid_x);
            let x_hi_chk = (bx1 - region.keep).max(mid_x);
            if segment_blocked_by_clamps((x_lo_chk, y_out), (x_hi_chk, y_out), target_bot, tool, active_clamps)
                || segment_blocked_by_clamps((mid_x, stock.y_max), (mid_x, y_out), target_bot, tool, active_clamps)
            {
                eff_open.pos_y = false;
            }
        }
        if eff_open.neg_y {
            let y_out = stock.y_min - open_ext;
            let x_lo_chk = (bx0 + region.keep).min(mid_x);
            let x_hi_chk = (bx1 - region.keep).max(mid_x);
            if segment_blocked_by_clamps((x_lo_chk, y_out), (x_hi_chk, y_out), target_bot, tool, active_clamps)
                || segment_blocked_by_clamps((mid_x, stock.y_min), (mid_x, y_out), target_bot, tool, active_clamps)
            {
                eff_open.neg_y = false;
            }
        }
    }
    if !eff_open.any() {
        return false;
    }

    let eff_region = PocketRegion {
        cont: region.cont,
        tf: region.tf,
        islands: region.islands,
        stock: region.stock,
        stock_poly: region.stock_poly,
        open: eff_open,
        tdia: region.tdia,
        keep: region.keep,
    };

    let x_open_lo = stock.x_min - open_ext;
    let x_open_hi = stock.x_max + open_ext;
    let y_open_lo = stock.y_min - open_ext;
    let y_open_hi = stock.y_max + open_ext;

    // Build candidate entry-face configurations:
    // Strongly prefer faces whose pass-start edge (`t_min`) is ALSO an open edge (`start_open == true`),
    // so every peel step-over happens in 100% open air outside the stock instead of plunging nose-first
    // into solid stock at a closed side wall (which would produce ~99% diameter engagement on large face mills!).
    // Within each tier, preserve ±X over ±Y preference so vise jaws on ±Y stay clear.
    let mut candidates: Vec<(bool, (f64, f64), (f64, f64), f64, f64, f64, f64, (f64, f64))> = Vec::new();
    if eff_open.pos_x {
        let x_wall_min = if eff_open.neg_x {
            x_open_lo
        } else {
            bx0 + eff_region.keep
        };
        let s_end = ((stock.x_max + tr) - x_wall_min).max(0.5);
        let y_lo = if eff_open.neg_y {
            y_open_lo
        } else {
            by0 + eff_region.keep
        };
        let y_hi = if eff_open.pos_y {
            y_open_hi
        } else {
            by1 - eff_region.keep
        };
        let (t0, t1) = if climb { (-y_hi, -y_lo) } else { (y_lo, y_hi) };
        let start_open = if climb { eff_open.pos_y } else { eff_open.neg_y };
        candidates.push((
            start_open,
            (-1.0, 0.0),
            (stock.x_max + tr, 0.0),
            0.0,
            s_end,
            t0,
            t1,
            (x_open_hi, 0.0),
        ));
    }
    if eff_open.neg_x {
        let x_wall_max = if eff_open.pos_x {
            x_open_hi
        } else {
            bx1 - eff_region.keep
        };
        let s_end = (x_wall_max - (stock.x_min - tr)).max(0.5);
        let y_lo = if eff_open.neg_y {
            y_open_lo
        } else {
            by0 + eff_region.keep
        };
        let y_hi = if eff_open.pos_y {
            y_open_hi
        } else {
            by1 - eff_region.keep
        };
        let (t0, t1) = if climb { (y_lo, y_hi) } else { (-y_hi, -y_lo) };
        let start_open = if climb { eff_open.neg_y } else { eff_open.pos_y };
        candidates.push((
            start_open,
            (1.0, 0.0),
            (stock.x_min - tr, 0.0),
            0.0,
            s_end,
            t0,
            t1,
            (x_open_lo, 0.0),
        ));
    }
    if eff_open.pos_y {
        let y_wall_min = if eff_open.neg_y {
            y_open_lo
        } else {
            by0 + eff_region.keep
        };
        let s_end = ((stock.y_max + tr) - y_wall_min).max(0.5);
        let x_lo = if eff_open.neg_x {
            x_open_lo
        } else {
            bx0 + eff_region.keep
        };
        let x_hi = if eff_open.pos_x {
            x_open_hi
        } else {
            bx1 - eff_region.keep
        };
        let (t0, t1) = if climb { (x_lo, x_hi) } else { (-x_hi, -x_lo) };
        let start_open = if climb { eff_open.neg_x } else { eff_open.pos_x };
        candidates.push((
            start_open,
            (0.0, -1.0),
            (0.0, stock.y_max + tr),
            0.0,
            s_end,
            t0,
            t1,
            (0.0, y_open_hi),
        ));
    }
    if eff_open.neg_y {
        let y_wall_max = if eff_open.pos_y {
            y_open_hi
        } else {
            by1 - eff_region.keep
        };
        let s_end = (y_wall_max - (stock.y_min - tr)).max(0.5);
        let x_lo = if eff_open.neg_x {
            x_open_lo
        } else {
            bx0 + eff_region.keep
        };
        let x_hi = if eff_open.pos_x {
            x_open_hi
        } else {
            bx1 - eff_region.keep
        };
        let (t0, t1) = if climb { (-x_hi, -x_lo) } else { (x_lo, x_hi) };
        let start_open = if climb { eff_open.pos_x } else { eff_open.neg_x };
        candidates.push((
            start_open,
            (0.0, 1.0),
            (0.0, stock.y_min - tr),
            0.0,
            s_end,
            t0,
            t1,
            (0.0, y_open_lo),
        ));
    }
    candidates.sort_by_key(|c| !c.0);

    let mut chosen = None;
    for (_start_open, n_dir, origin_ref, s_start, s_end, t_min, t_max, entry_origin) in candidates {
        let t_dir = if climb {
            (-n_dir.1, n_dir.0)
        } else {
            (n_dir.1, -n_dir.0)
        };
        let spans = valid_scan_intervals(&eff_region, entry_origin, t_dir, t_min, t_max, 0.5);
        if let Some(&(ta, tb)) = spans.first() {
            let mut t_pick = ta.clamp(t_min, t_max).min(0.5 * (ta + tb));
            if let Some(spoly) = eff_region.stock_poly {
                // Align open-air entry along `t_dir` near the actual polygon stock face (`tr + 2.0mm` clear)
                // rather than dropping way out at an empty bounding-box corner, and verify >= `tr + 2.0mm`
                // outside clearance from the actual stock polygon!
                let req_clear = tr + OPEN_SIDE_EXTRA_MARGIN_MM;
                let ae_first_chk = cfg.effective_ae_mm.min(tr).max(0.15);
                let n_steps_chk = (((s_end - s_start) / ae_first_chk).ceil() as usize).max(1);
                let ds_chk = (s_end - s_start) / (n_steps_chk as f64);
                // Scan across peel slices to find the first slice `s` that intersects `spoly`, and align `t_pick`
                // right outside `spoly` at that slice!
                'find_first_poly_hit: for k in 1..=n_steps_chk {
                    let s_k = s_start + (k as f64) * ds_chk;
                    let s_orig = (origin_ref.0 + n_dir.0 * s_k, origin_ref.1 + n_dir.1 * s_k);
                    let mut t_scan = ta;
                    while t_scan <= tb + 1e-6 {
                        let pt_k = (s_orig.0 + t_dir.0 * t_scan, s_orig.1 + t_dir.1 * t_scan);
                        if stock_polygon_outside_clearance(pt_k, spoly) <= tr + 0.05 {
                            let t_backed = (t_scan - req_clear).clamp(ta, tb);
                            let cand_e = (
                                entry_origin.0 + t_dir.0 * t_backed,
                                entry_origin.1 + t_dir.1 * t_backed,
                            );
                            if eff_region.is_valid(cand_e)
                                && stock_polygon_outside_clearance(cand_e, spoly) >= req_clear - 1e-3
                            {
                                t_pick = t_backed;
                            }
                            break 'find_first_poly_hit;
                        }
                        t_scan += 1.0;
                    }
                }
            }
            let mut cand_pt = (
                entry_origin.0 + t_dir.0 * t_pick,
                entry_origin.1 + t_dir.1 * t_pick,
            );
            if let Some(spoly) = eff_region.stock_poly {
                let req_clear = tr + OPEN_SIDE_EXTRA_MARGIN_MM;
                let mut d_push = 0.0;
                while stock_polygon_outside_clearance(cand_pt, spoly) < req_clear - 1e-3
                    && d_push < 2.5 * eff_region.tdia + 20.0
                {
                    d_push += 0.5;
                    let pushed = (cand_pt.0 - n_dir.0 * 0.5, cand_pt.1 - n_dir.1 * 0.5);
                    if eff_region.is_valid(pushed)
                        && !point_blocked_by_clamps(pushed, target_bot, tool, active_clamps)
                    {
                        cand_pt = pushed;
                    } else {
                        break;
                    }
                }
                if stock_polygon_outside_clearance(cand_pt, spoly) < tr - 1e-3 {
                    continue;
                }
            }
            let ae_first = cfg.effective_ae_mm.min(tr).max(0.15);
            let n_steps = (((s_end - s_start) / ae_first).ceil() as usize).max(1);
            let ds_first = (s_end - s_start) / (n_steps as f64);
            let first_s_origin = (
                origin_ref.0 + n_dir.0 * (s_start + ds_first),
                origin_ref.1 + n_dir.1 * (s_start + ds_first),
            );
            let first_entry_target = (
                first_s_origin.0 + t_dir.0 * t_pick,
                first_s_origin.1 + t_dir.1 * t_pick,
            );
            if eff_region.is_valid(cand_pt)
                && !point_blocked_by_clamps(cand_pt, target_bot, tool, active_clamps)
                && !segment_blocked_by_clamps(cand_pt, first_entry_target, target_bot, tool, active_clamps)
            {
                chosen = Some((n_dir, origin_ref, s_start, s_end, t_min, t_max, cand_pt));
                break;
            }
        }
    }
    let Some((n_dir, origin_ref, s_start, s_end, t_min, t_max, entry_air_pt)) = chosen else {
        return false;
    };

    // Precompute island keepouts & finish loops if islands exist
    let island_keepouts: Vec<Option<IslandKeepout2D>> = island_contours
        .iter()
        .map(|ic| {
            let exp = if contour_is_pre_offset(ic) { 0.0 } else { tr + leave_w };
            build_island_keepout(ic, exp, &op.transform, cut_dir)
        })
        .collect();
    let all_island_keepouts: Vec<&IslandKeepout2D> = island_keepouts.iter().flatten().collect();
    let wall_cleanup_paths: Vec<ContourPath2D> = build_open_pocket_wall_cleanup_paths(
        cont,
        &op.transform,
        stock,
        eff_region.stock_poly,
        eff_open,
        tr,
        eff_region.keep,
        cut_dir,
        &all_island_keepouts,
    )
    .into_iter()
    .filter(|p| !path_blocked_by_clamps(p, target_bot, tool, active_clamps))
    .collect();
    let island_paths: Vec<ContourPath2D> = island_contours
        .iter()
        .enumerate()
        .flat_map(|(idx, ic)| {
            let exp = if contour_is_pre_offset(ic) { 0.0 } else { tr + leave_w };
            let others: Vec<&IslandKeepout2D> = island_keepouts
                .iter()
                .enumerate()
                .filter(|&(j, _)| j != idx)
                .filter_map(|(_, ko)| ko.as_ref())
                .collect();
            contour_paths(ic, exp, &op.transform, false, cut_dir)
                .into_iter()
                .flat_map(|ip| {
                    wall_loop_outside_island_refs(&ip, &others).unwrap_or_else(|| vec![ip])
                })
                .collect::<Vec<_>>()
        })
        .collect();

    let is_non_jaw_open_pocket = !eff_open.pos_y
        && !eff_open.neg_y
        && by0 >= stock.y_min + 2.0
        && by1 <= stock.y_max - 2.0;
    let open_moves_start = moves.len();

    let mut deepest_cut_z = deepest_emitted_cut_z;
    let mut z_cur = z_top;
    while z_cur > target_bot + 1e-6 {
        let z_next = (z_cur - step_down).max(target_bot);
        let entry_z_top = z_cur.max(deepest_cut_z);
        let z_cap = (entry_z_top + clearance_z).min(retract_z);
        let mut grid = StockGrid::new(
            &eff_region,
            bx0.min(stock.x_min),
            bx1.max(stock.x_max),
            by0.min(stock.y_min),
            by1.max(stock.y_max),
            cfg.effective_ae_mm,
        );

        // 1. Outside-in horizontal open-air entry: rapid over open air, drop to z_next in clear air!
        moves.push(Move {
            kind: "rapid".into(),
            z: Some(retract_z),
            ..base.clone()
        });
        moves.push(Move {
            kind: "rapid".into(),
            x: Some(entry_air_pt.0),
            y: Some(entry_air_pt.1),
            ..base.clone()
        });
        moves.push(Move {
            kind: "rapid".into(),
            z: Some(crate::cycle_opt::live_z_approach(entry_z_top, z_top.max(deepest_cut_z), clearance_z, retract_z)),
            ..base.clone()
        });
        let mut air_drop = Move {
            kind: "linear".into(),
            z: Some(z_next),
            feed: Some(cfg.reentry_feed),
            feed_mode: Some("mm_min".into()),
            ..base.clone()
        };
        air_drop.meta = json!({ "open_pocket_outside_entry": true });
        moves.push(air_drop);

        let mut cur_pos = Some(entry_air_pt);

        // 2. Progressive outside-in climb-milled peel slices (zero solid helix, zero full-width slotting!)
        emit_directional_peel_slices(
            moves,
            base,
            &eff_region,
            &mut grid,
            origin_ref,
            n_dir,
            s_start,
            s_end,
            t_min,
            t_max,
            z_cur,
            z_next,
            z_cap,
            safe_link_z,
            clearance_z,
            plunge_feed,
            tr,
            climb,
            cfg,
            tool,
            active_clamps,
            true,
            &mut cur_pos,
        );

        // 3. Closed-wall climb cleanup pass extending tool_r + 2.0mm past open edges
        //    (removes 100% of closed-wall scallops, closed corner cusps, and open-edge slivers!)
        for wp in &wall_cleanup_paths {
            if let Some(prev) = cur_pos {
                if (wp.start.0 - prev.0).hypot(wp.start.1 - prev.1) > 1e-3 {
                    if eff_region.segment_valid(prev, wp.start)
                        && !segment_blocked_by_clamps(prev, wp.start, z_next, tool, active_clamps)
                        && !grid.segment_cuts_material(prev, wp.start, tr)
                    {
                        emit_micro_lift_return(moves, base, prev, wp.start, z_next, z_cap, cfg);
                    } else {
                        emit_wall_backoff_before_retract(
                            moves,
                            base,
                            &eff_region,
                            prev,
                            z_next,
                            cfg,
                            tool,
                            active_clamps,
                        );
                        emit_safe_retract_transfer(
                            moves,
                            base,
                            wp.start,
                            z_cur,
                            z_next,
                            safe_link_z,
                            clearance_z,
                            plunge_feed,
                        );
                    }
                }
            }
            emit_contour_path_moves_scaled(moves, wp, z_next, cfg.linear_cut_feed, concave_arc, base);
            cur_pos = Some(wp.end());
        }

        // 4. Island boss finish loops (if any)
        for ip in &island_paths {
            let near = cur_pos.map_or_else(|| ip.clone(), |p| ip.starting_nearest(p));
            if let Some(prev) = cur_pos {
                if eff_region.segment_valid(prev, near.start)
                    && !segment_blocked_by_clamps(prev, near.start, z_next, tool, active_clamps)
                    && !grid.segment_cuts_material(prev, near.start, tr)
                {
                    emit_micro_lift_return(moves, base, prev, near.start, z_next, z_cap, cfg);
                } else {
                    emit_wall_backoff_before_retract(
                        moves,
                        base,
                        &eff_region,
                        prev,
                        z_next,
                        cfg,
                        tool,
                        active_clamps,
                    );
                    emit_safe_retract_transfer(
                        moves,
                        base,
                        near.start,
                        z_cur,
                        z_next,
                        safe_link_z,
                        clearance_z,
                        plunge_feed,
                    );
                }
            }
            emit_contour_path_moves_scaled(moves, &near, z_next, cfg.linear_cut_feed, concave_arc, base);
            cur_pos = Some(near.end());
        }

        if let Some(cb) = cad_boundary {
            let mut open_sides_list: Vec<&str> = Vec::with_capacity(4);
            if eff_open.neg_x {
                open_sides_list.push("-x");
            }
            if eff_open.pos_x {
                open_sides_list.push("+x");
            }
            if eff_open.neg_y {
                open_sides_list.push("-y");
            }
            if eff_open.pos_y {
                open_sides_list.push("+y");
            }
            let all_open = eff_open.neg_x && eff_open.pos_x && eff_open.neg_y && eff_open.pos_y;
            let cad_tool_rad = if all_open { 0.0 } else { r2(tr) };
            attach_cad_to_last_cut(
                moves,
                json!({
                    "kind": "pocket",
                    "boundary": cb,
                    "islands": cad_islands,
                    "z_top": r2(z_top),
                    "z_bottom": r2(z_next),
                    "wall_alw": r2(leave_w),
                    "floor_alw": r2(leave_f),
                    "tool_rad": cad_tool_rad,
                    "open_sides": open_sides_list,
                }),
            );
        }
        if let Some(prev) = cur_pos {
            let _ = emit_wall_backoff_before_retract(
                moves,
                base,
                &eff_region,
                prev,
                z_next,
                cfg,
                tool,
                active_clamps,
            );
        }
        moves.push(Move {
            kind: "rapid".into(),
            z: Some(retract_z),
            ..base.clone()
        });
        deepest_cut_z = deepest_cut_z.min(z_next);
        z_cur = z_next;
    }
    if is_non_jaw_open_pocket {
        for mv in &mut moves[open_moves_start..] {
            let mut obj = match std::mem::take(&mut mv.meta) {
                serde_json::Value::Object(m) => m,
                _ => serde_json::Map::new(),
            };
            obj.insert("non_jaw_sides".into(), json!(true));
            mv.meta = serde_json::Value::Object(obj);
        }
    }
    true
}

/// Compile a narrow straight slot using fast center-out trochoidal peeling with floor micro-lift
/// return chords and radial chip-thinning (RCT) + concave-arc feed compensation.
#[allow(clippy::too_many_arguments)]
fn compile_narrow_slot_trochoidal_levels(
    op: &ExpandedOp,
    cont: &EvaluatedContour,
    drilled_pilots: &[(f64, f64, f64, f64, f64)],
    ts: TrochSlotSpec,
    cfg: &AdaptivePocketConfig,
    z_top: f64,
    target_bot: f64,
    step_down: f64,
    leave_w: f64,
    leave_f: f64,
    tdia: f64,
    tr: f64,
    eff_inset: f64,
    plunge_feed: f64,
    retract_z: f64,
    safe_link_z: f64,
    clearance_z: f64,
    cut_dir: &str,
    use_helix: bool,
    req_helix_r: f64,
    helix_ramp_deg: f64,
    pocket_comp_mode: MillCompMode,
    crc_code: &str,
    concave_arc: Option<(f64, bool)>,
    cad_boundary: Option<&serde_json::Value>,
    deepest_emitted_cut_z: f64,
    base: &Move,
    moves: &mut Vec<Move>,
) {
    let rings = build_concentric_pocket_paths(cont, eff_inset, cfg.effective_ae_mm, &op.transform, cut_dir);
    let nominal_wall_paths: Vec<ContourPath2D> = if pocket_comp_mode == MillCompMode::Controller {
        let nom_inset = if contour_is_pre_offset(cont) { 0.0 } else { leave_w };
        contour_paths(cont, -nom_inset, &op.transform, true, cut_dir)
    } else {
        Vec::new()
    };

    let vx = -ts.uy;
    let vy = ts.ux;
    let to_world = |s: f64, t: f64| -> (f64, f64) {
        op.transform
            .apply_xy(ts.cx + s * ts.ux + t * vx, ts.cy + s * ts.uy + t * vy)
    };
    let step_s = cfg.effective_ae_mm.min(tdia * 0.25).max(0.4);
    // Issue #46 Item #8: Low-ae trochoidal narrow-slot peeling (`step_s <= 16% D`)
    // should not crawl at 25% feed (`F360 -> F90`); keep a 0.50 floor.
    let peel_floor = if step_s <= tdia * 0.16 + 1e-6 { 0.50 } else { 0.35 };
    let peel_scale = (ts.r_peel / (ts.r_peel + tr)).clamp(peel_floor, 1.0);
    let peel_arc_feed = if peel_scale < 0.92 {
        ((cfg.linear_cut_feed * peel_scale).min(cfg.max_feed_mm_min) * 10.0).round() / 10.0
    } else {
        cfg.linear_cut_feed
    };
    let climb_ccw = (cut_dir != "conventional") ^ (ts.det < 0.0);
    let arc_kind = if climb_ccw { "arc_ccw" } else { "arc_cw" };
    let t_sign = if cut_dir != "conventional" { 1.0 } else { -1.0 };

    let mut deepest_cut_z = deepest_emitted_cut_z;
    let mut z_cur = z_top;
    while z_cur > target_bot + 1e-6 {
        let z_next = (z_cur - step_down).max(target_bot);
        let entry_z_top = z_cur.max(deepest_cut_z);
        let z_cap = (entry_z_top + clearance_z).min(retract_z);
        moves.push(Move {
            kind: "rapid".into(),
            z: Some(retract_z),
            ..base.clone()
        });

        // Prefer a pre-drilled pilot hole on the slot centerline covering this Z pass
        let mut s_entry = 0.0f64;
        let mut pilot_dia: Option<f64> = None;
        for &(px, py, pdia, pz_top, pz_bot) in drilled_pilots {
            if pz_top < z_cur - 0.1 || pz_bot > z_next + 0.1 || pdia < tdia * 0.5 {
                continue;
            }
            let (lx, ly) = inv_tf(&op.transform, (px, py));
            let s_p = (lx - ts.cx) * ts.ux + (ly - ts.cy) * ts.uy;
            let t_p = (lx - ts.cx) * vx + (ly - ts.cy) * vy;
            if t_p.abs() <= 0.35 && s_p.abs() <= ts.half_c + 0.1 && pilot_dia.is_none_or(|d| pdia > d) {
                s_entry = s_p.clamp(-ts.half_c, ts.half_c);
                pilot_dia = Some(pdia);
            }
        }

        // 1. Enter cleanly at (s_entry, 0) via pilot-safe helix or plunge
        let entry_c = to_world(s_entry, 0.0);
        let mut opened_r = 0.0f64;
        let pilot_clears_tool = pilot_dia.is_some_and(|d| d >= tdia + 0.5);
        if use_helix && req_helix_r > 0.2 {
            let hr = if let Some(pdia) = pilot_dia.filter(|&d| d >= tdia + 0.5) {
                let inside_p = ((pdia - tdia) * 0.5 - 0.05).max(0.0);
                if inside_p > 0.2 {
                    req_helix_r.min(inside_p).min(ts.r_peel - 0.05)
                } else {
                    req_helix_r.min(ts.r_peel - 0.05)
                }
            } else {
                req_helix_r.min(ts.r_peel - 0.05)
            };
            if hr > 0.2 {
                emit_helix_entry(
                    moves,
                    base,
                    (entry_c.0 + hr, entry_c.1),
                    entry_c,
                    entry_z_top,
                    z_next,
                    clearance_z,
                    helix_ramp_deg,
                    plunge_feed,
                );
                opened_r = hr;
            } else {
                moves.push(Move { kind: "rapid".into(), x: Some(entry_c.0), y: Some(entry_c.1), ..base.clone() });
                moves.push(Move { kind: "rapid".into(), z: Some(crate::cycle_opt::live_z_approach(entry_z_top, z_top.max(deepest_cut_z), clearance_z, retract_z)), ..base.clone() });
                moves.push(Move { kind: "linear".into(), z: Some(z_next), feed: Some(plunge_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
            }
        } else if pilot_clears_tool || !use_helix {
            moves.push(Move { kind: "rapid".into(), x: Some(entry_c.0), y: Some(entry_c.1), ..base.clone() });
            moves.push(Move { kind: "rapid".into(), z: Some(crate::cycle_opt::live_z_approach(entry_z_top, z_top.max(deepest_cut_z), clearance_z, retract_z)), ..base.clone() });
            moves.push(Move { kind: "linear".into(), z: Some(z_next), feed: Some(plunge_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
        }

        // 2. Concentrically open entry circle up to full peel radius r_peel
        let mut cur_r = (opened_r + step_s).min(ts.r_peel);
        loop {
            let r_scale = (cur_r / (cur_r + tr)).clamp(peel_floor, 1.0);
            let r_feed = if r_scale < 0.92 {
                ((cfg.linear_cut_feed * r_scale).min(cfg.max_feed_mm_min) * 10.0).round() / 10.0
            } else {
                cfg.linear_cut_feed
            };
            let p_neg = to_world(s_entry, -cur_r * t_sign);
            let p_pos = to_world(s_entry, cur_r * t_sign);
            moves.push(Move { kind: "linear".into(), x: Some(p_neg.0), y: Some(p_neg.1), z: Some(z_next), feed: Some(r_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
            moves.push(Move { kind: arc_kind.into(), x: Some(p_pos.0), y: Some(p_pos.1), z: Some(z_next), i: Some(entry_c.0 - p_neg.0), j: Some(entry_c.1 - p_neg.1), feed: Some(r_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
            moves.push(Move { kind: arc_kind.into(), x: Some(p_neg.0), y: Some(p_neg.1), z: Some(z_next), i: Some(entry_c.0 - p_pos.0), j: Some(entry_c.1 - p_pos.1), feed: Some(r_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
            if cur_r >= ts.r_peel - 1e-4 {
                break;
            }
            cur_r = (cur_r + step_s).min(ts.r_peel);
        }
        let mut cur_pos = to_world(s_entry, -ts.r_peel * t_sign);

        // 3. Peel +u side (s_entry -> +half_c) with floor micro-lift return chords
        let mut s_prev = s_entry;
        while s_prev < ts.half_c - 1e-4 {
            let s_next = (s_prev + step_s).min(ts.half_c);
            let p_back = to_world(s_prev, -ts.r_peel * t_sign);
            if (p_back.0 - cur_pos.0).hypot(p_back.1 - cur_pos.1) > 1e-3 {
                emit_micro_lift_return(moves, base, cur_pos, p_back, z_next, z_cap, cfg);
            }
            let p_start = to_world(s_next, -ts.r_peel * t_sign);
            let p_end = to_world(s_next, ts.r_peel * t_sign);
            let p_ctr = to_world(s_next, 0.0);
            moves.push(Move { kind: "linear".into(), x: Some(p_start.0), y: Some(p_start.1), z: Some(z_next), feed: Some(peel_arc_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
            moves.push(Move { kind: arc_kind.into(), x: Some(p_end.0), y: Some(p_end.1), z: Some(z_next), i: Some(p_ctr.0 - p_start.0), j: Some(p_ctr.1 - p_start.1), feed: Some(peel_arc_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
            cur_pos = p_end;
            s_prev = s_next;
        }

        // 4. Peel -u side (s_entry -> -half_c) with floor micro-lift return chords
        if s_entry > -ts.half_c + 1e-4 {
            let p_mid = to_world(s_prev, 0.0);
            emit_micro_lift_return(moves, base, cur_pos, p_mid, z_next, z_cap, cfg);
            emit_micro_lift_return(moves, base, p_mid, entry_c, z_next, z_cap, cfg);
            cur_pos = entry_c;
            let mut s_prev_n = s_entry;
            while s_prev_n > -ts.half_c + 1e-4 {
                let s_next_n = (s_prev_n - step_s).max(-ts.half_c);
                let p_back = to_world(s_prev_n, ts.r_peel * t_sign);
                if (p_back.0 - cur_pos.0).hypot(p_back.1 - cur_pos.1) > 1e-3 {
                    emit_micro_lift_return(moves, base, cur_pos, p_back, z_next, z_cap, cfg);
                }
                let p_start = to_world(s_next_n, ts.r_peel * t_sign);
                let p_end = to_world(s_next_n, -ts.r_peel * t_sign);
                let p_ctr = to_world(s_next_n, 0.0);
                moves.push(Move { kind: "linear".into(), x: Some(p_start.0), y: Some(p_start.1), z: Some(z_next), feed: Some(peel_arc_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                moves.push(Move { kind: arc_kind.into(), x: Some(p_end.0), y: Some(p_end.1), z: Some(z_next), i: Some(p_ctr.0 - p_start.0), j: Some(p_ctr.1 - p_start.1), feed: Some(peel_arc_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                cur_pos = p_end;
                s_prev_n = s_next_n;
            }
        }

        // 5. Final perimeter wall cleanup pass (end caps already cleared by center-out trochoidal peels,
        //    so enforce at least `peel_arc_feed` on the spring-cleanup end-cap arcs).
        let mut at: Option<(f64, f64)> = Some(cur_pos);
        if pocket_comp_mode == MillCompMode::Cam {
            if let Some(outer_ring) = rings.last() {
                let near_wall = outer_ring.starting_nearest(cur_pos);
                emit_micro_lift_return(moves, base, cur_pos, near_wall.start, z_next, z_cap, cfg);
                let cleanup_start = moves.len();
                emit_contour_path_moves_scaled(moves, &near_wall, z_next, cfg.linear_cut_feed, concave_arc, base);
                for mv in &mut moves[cleanup_start..] {
                    if matches!(mv.kind.as_str(), "arc_cw" | "arc_ccw") {
                        if let Some(f) = mv.feed.as_mut() {
                            if *f < peel_arc_feed {
                                *f = peel_arc_feed;
                            }
                        }
                    }
                }
            }
        } else {
            let finish_paths: Vec<ContourPath2D> =
                if pocket_comp_mode == MillCompMode::Controller && !nominal_wall_paths.is_empty() {
                    nominal_wall_paths.clone()
                } else if let Some(outer_ring) = rings.last() {
                    vec![outer_ring.clone()]
                } else {
                    Vec::new()
                };
            let lead_arc_r = parse_lead_arc_rad(op.fields.get("lead_in"));
            let lead_d = if pocket_comp_mode == MillCompMode::Controller {
                q_opt(op.fields.get("lead_in")).unwrap_or(tr + 2.0).max(tr + 1.5)
            } else {
                q_opt(op.fields.get("lead_in")).unwrap_or(2.0).max(1.5)
            };
            let lead_out_d = if pocket_comp_mode == MillCompMode::Controller {
                q_opt(op.fields.get("lead_out")).unwrap_or(lead_d).max(tr + 1.5)
            } else {
                q_opt(op.fields.get("lead_out")).unwrap_or(lead_d).max(1.5)
            };
            for fp in &finish_paths {
                emit_crc_contour_pass(
                    moves,
                    fp,
                    z_cur,
                    z_next,
                    safe_link_z,
                    clearance_z,
                    plunge_feed,
                    cfg.linear_cut_feed,
                    crc_code,
                    pocket_comp_mode,
                    lead_d,
                    lead_out_d,
                    lead_arc_r,
                    true,
                    tr,
                    at.is_some(),
                    base,
                );
                at = None;
            }
        }

        if let Some(cb) = cad_boundary {
            attach_cad_to_last_cut(
                moves,
                json!({
                    "kind": "pocket",
                    "boundary": cb,
                    "islands": [],
                    "z_top": r2(z_top),
                    "z_bottom": r2(z_next),
                    "wall_alw": r2(leave_w),
                    "floor_alw": r2(leave_f),
                    "tool_rad": r2(tr),
                }),
            );
        }
        moves.push(Move {
            kind: "rapid".into(),
            z: Some(retract_z),
            ..base.clone()
        });
        deepest_cut_z = deepest_cut_z.min(z_next);
        z_cur = z_next;
    }
}

/// Compile a general closed 2D pocket (rect, rounded rect, circle, polygon, with or without
/// islands) using true constant-engagement adaptive clearing, corner relief, floor micro-lift,
/// and radial chip-thinning feed optimization.
#[allow(clippy::too_many_arguments)]
fn compile_general_adaptive_levels(
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    cont: &EvaluatedContour,
    island_contours: &[&EvaluatedContour],
    drilled_pilots: &[(f64, f64, f64, f64, f64)],
    active_clamps: &[StageClamp],
    region: &PocketRegion<'_>,
    cfg: &AdaptivePocketConfig,
    z_top: f64,
    target_bot: f64,
    step_down: f64,
    leave_w: f64,
    leave_f: f64,
    tdia: f64,
    tr: f64,
    eff_inset: f64,
    plunge_feed: f64,
    retract_z: f64,
    safe_link_z: f64,
    clearance_z: f64,
    cut_dir: &str,
    climb: bool,
    climb_ccw: bool,
    entry_strategy: EntryStrategy,
    use_helix: bool,
    req_helix_r: f64,
    helix_ramp_deg: f64,
    pocket_comp_mode: MillCompMode,
    crc_code: &str,
    concave_arc: Option<(f64, bool)>,
    cad_boundary: Option<&serde_json::Value>,
    cad_islands: &[serde_json::Value],
    deepest_emitted_cut_z: f64,
    base: &Move,
    moves: &mut Vec<Move>,
) {
    // Detect simple closed circle (no islands): smooth outward spiral is exact constant-ae!
    let simple_circle: Option<((f64, f64), f64)> = if island_contours.is_empty() && cont.items.len() == 1 {
        let it = &cont.items[0];
        if it.kind == "circle" {
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let rad = q_opt(it.fields.get("dia"))
                .map(|d| d * 0.5)
                .or_else(|| q_opt(it.fields.get("rad")))
                .unwrap_or(0.0);
            let r_eff = rad - eff_inset;
            if r_eff > 0.1 {
                Some((op.transform.apply_xy(cx, cy), r_eff))
            } else {
                None
            }
        } else {
            None
        }
    } else {
        None
    };

    if let Some((center_xy, r_outer)) = simple_circle {
        let mut deepest_cut_z = deepest_emitted_cut_z;
        let mut z_cur = z_top;
        while z_cur > target_bot + 1e-6 {
            let z_next = (z_cur - step_down).max(target_bot);
            let entry_z_top = z_cur.max(deepest_cut_z);
            moves.push(Move {
                kind: "rapid".into(),
                z: Some(retract_z),
                ..base.clone()
            });
            let hr = if use_helix && req_helix_r > 0.2 {
                req_helix_r.min((r_outer - 0.05).max(0.0))
            } else {
                0.0
            };
            let opened_r = if hr > 0.2 {
                emit_helix_entry(
                    moves,
                    base,
                    (center_xy.0 + hr, center_xy.1),
                    center_xy,
                    entry_z_top,
                    z_next,
                    clearance_z,
                    helix_ramp_deg,
                    plunge_feed,
                );
                hr
            } else {
                moves.push(Move { kind: "rapid".into(), x: Some(center_xy.0), y: Some(center_xy.1), ..base.clone() });
                moves.push(Move { kind: "rapid".into(), z: Some(crate::cycle_opt::live_z_approach(entry_z_top, z_top.max(deepest_cut_z), clearance_z, retract_z)), ..base.clone() });
                moves.push(Move { kind: "linear".into(), z: Some(z_next), feed: Some(plunge_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                0.0
            };
            emit_spiral_circle_opening(
                moves,
                base,
                center_xy,
                opened_r,
                r_outer,
                z_next,
                tr,
                climb_ccw,
                cfg,
                None,
            );
            if let Some(cb) = cad_boundary {
                attach_cad_to_last_cut(
                    moves,
                    json!({
                        "kind": "pocket",
                        "boundary": cb,
                        "islands": [],
                        "z_top": r2(z_top),
                        "z_bottom": r2(z_next),
                        "wall_alw": r2(leave_w),
                        "floor_alw": r2(leave_f),
                        "tool_rad": r2(tr),
                    }),
                );
            }
            moves.push(Move {
                kind: "rapid".into(),
                z: Some(retract_z),
                ..base.clone()
            });
            deepest_cut_z = deepest_cut_z.min(z_next);
            z_cur = z_next;
        }
        return;
    }

    // Check if convex / simple closed pocket without islands -> Offset Rings + Corner Relief!
    let is_convex_no_islands = island_contours.is_empty() && {
        if let Some(raw) = plain_polygon(cont) {
            crate::geom2d::is_convex(&raw)
        } else {
            cont.items.iter().all(|it| matches!(it.kind.as_str(), "rect" | "circle"))
        }
    };

    if is_convex_no_islands {
        let rings = build_concentric_pocket_paths(cont, eff_inset, cfg.effective_ae_mm, &op.transform, cut_dir);
        if !rings.is_empty() {
            let wall_poly: Option<Vec<(f64, f64)>> = plain_polygon(cont)
                .map(|raw| raw.iter().map(|&(x, y)| op.transform.apply_xy(x, y)).collect());
            let nominal_wall_paths: Vec<ContourPath2D> = if pocket_comp_mode == MillCompMode::Controller {
                let nom_inset = if contour_is_pre_offset(cont) { 0.0 } else { leave_w };
                contour_paths(cont, -nom_inset, &op.transform, true, cut_dir)
            } else {
                Vec::new()
            };

            let mut deepest_cut_z = deepest_emitted_cut_z;
            let mut z_cur = z_top;
            while z_cur > target_bot + 1e-6 {
                let z_next = (z_cur - step_down).max(target_bot);
                let entry_z_top = z_cur.max(deepest_cut_z);
                let z_cap = (entry_z_top + clearance_z).min(retract_z);
                moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });

                // Find best entry center: pre-drilled pilot inside pocket, else centroid of innermost ring
                let inner_ring = &rings[0];
                let inner_c = inner_ring.centroid();
                let mut entry_c = inner_c;
                let mut best_pilot_dia: Option<f64> = None;
                for &(px, py, pdia, pz_top, pz_bot) in drilled_pilots {
                    if pz_top < z_cur - 0.1 || pz_bot > z_next + 0.1 || pdia < tdia * 0.5 {
                        continue;
                    }
                    if region.clearance((px, py)) > 0.25 && best_pilot_dia.is_none_or(|d| pdia > d) {
                        entry_c = (px, py);
                        best_pilot_dia = Some(pdia);
                    }
                }
                let entry_clr = region.clearance(entry_c).max(0.0);
                let entry_c = if entry_clr < 0.25 {
                    let rp = inner_ring.outline();
                    let (spot, _) = helix_spot(inner_ring, wall_poly.as_deref().unwrap_or(&rp));
                    spot
                } else {
                    entry_c
                };
                let entry_clr = region.clearance(entry_c).max(0.0);

                // 1. Safe helical / ramp / plunge entry at entry_c
                let mut opened_r = 0.0f64;
                if use_helix && req_helix_r > 0.2 {
                    let hr = if let Some(pdia) = best_pilot_dia.filter(|&d| d >= tdia + 0.5) {
                        let inside_p = ((pdia - tdia) * 0.5 - 0.05).max(0.0);
                        if inside_p > 0.2 {
                            req_helix_r.min(inside_p).min((entry_clr - 0.05).max(0.0))
                        } else {
                            req_helix_r.min((entry_clr - 0.05).max(0.0))
                        }
                    } else {
                        req_helix_r.min((entry_clr - 0.05).max(0.0))
                    };
                    if hr > 0.2 {
                        emit_helix_entry(
                            moves,
                            base,
                            (entry_c.0 + hr, entry_c.1),
                            entry_c,
                            entry_z_top,
                            z_next,
                            clearance_z,
                            helix_ramp_deg,
                            plunge_feed,
                        );
                        opened_r = hr;
                    } else {
                        moves.push(Move { kind: "rapid".into(), x: Some(entry_c.0), y: Some(entry_c.1), ..base.clone() });
                        moves.push(Move { kind: "rapid".into(), z: Some(crate::cycle_opt::live_z_approach(entry_z_top, z_top.max(deepest_cut_z), clearance_z, retract_z)), ..base.clone() });
                        moves.push(Move { kind: "linear".into(), z: Some(z_next), feed: Some(plunge_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                    }
                } else if let EntryStrategy::Ramp { angle_deg } = entry_strategy {
                    emit_path_ramp_entry(
                        moves,
                        base,
                        inner_ring,
                        entry_z_top,
                        z_next,
                        clearance_z,
                        angle_deg,
                        plunge_feed,
                        cfg.linear_cut_feed,
                    );
                } else {
                    moves.push(Move { kind: "rapid".into(), x: Some(entry_c.0), y: Some(entry_c.1), ..base.clone() });
                    moves.push(Move { kind: "rapid".into(), z: Some(crate::cycle_opt::live_z_approach(entry_z_top, z_top.max(deepest_cut_z), clearance_z, retract_z)), ..base.clone() });
                    moves.push(Move { kind: "linear".into(), z: Some(z_next), feed: Some(plunge_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                }

                // 2. Spiral-open circular bore up to inner ring radius (avoiding 100% full-width opening!)
                let inner_pts = inner_ring.outline();
                let inner_r_est = inner_pts
                    .iter()
                    .map(|p| (p.0 - entry_c.0).hypot(p.1 - entry_c.1))
                    .fold(f64::INFINITY, f64::min)
                    .min(entry_clr);
                let mut cur_pos = if inner_r_est > opened_r + 0.2 {
                    emit_spiral_circle_opening(
                        moves,
                        base,
                        entry_c,
                        opened_r,
                        inner_r_est,
                        z_next,
                        tr,
                        climb_ccw,
                        cfg,
                        None,
                    )
                } else {
                    (entry_c.0 + opened_r, entry_c.1)
                };

                // If innermost ring is elongated (e.g. wide rectangle), open its spine with
                // center-out trochoidal peels before expanding the outer rings so we never plow
                // a 100% full-width slot!
                if let Some((ix0, ix1, iy0, iy1)) = polygon_bounds(&inner_pts) {
                    let sx = ix1 - ix0;
                    let sy = iy1 - iy0;
                    let (major_span, minor_span, u_axis) = if sx >= sy {
                        (sx, sy, (1.0, 0.0))
                    } else {
                        (sy, sx, (0.0, 1.0))
                    };
                    let half_r = (minor_span * 0.5).max(0.35).min(entry_clr);
                    if major_span > 2.0 * inner_r_est + cfg.effective_ae_mm && half_r >= 0.35 {
                        let v_axis = (-u_axis.1, u_axis.0);
                        let t_sign = if climb { 1.0 } else { -1.0 };
                        let step_s = cfg.effective_ae_mm.max(0.3);
                        let (s_lo, s_hi) = if sx >= sy {
                            (ix0 - entry_c.0, ix1 - entry_c.0)
                        } else {
                            (iy0 - entry_c.1, iy1 - entry_c.1)
                        };
                        let to_spine = |s: f64, t: f64| -> (f64, f64) {
                            (
                                entry_c.0 + s * u_axis.0 + t * v_axis.0,
                                entry_c.1 + s * u_axis.1 + t * v_axis.1,
                            )
                        };
                        // Peel +u spine
                        let mut s_prev = inner_r_est.min(s_hi);
                        while s_prev < s_hi - 1e-3 {
                            let s_next = (s_prev + step_s).min(s_hi);
                            let p_back = to_spine(s_prev, -half_r * t_sign);
                            let p_start = to_spine(s_next, -half_r * t_sign);
                            let p_end = to_spine(s_next, half_r * t_sign);
                            let p_ctr = to_spine(s_next, 0.0);
                            if region.is_valid(p_back) && region.is_valid(p_start) && region.is_valid(p_end) {
                                emit_micro_lift_return(moves, base, cur_pos, p_back, z_next, z_cap, cfg);
                                moves.push(Move {
                                    kind: "linear".into(),
                                    x: Some(p_start.0),
                                    y: Some(p_start.1),
                                    z: Some(z_next),
                                    feed: Some(cfg.linear_cut_feed),
                                    feed_mode: Some("mm_min".into()),
                                    ..base.clone()
                                });
                                emit_scaled_arc(
                                    moves,
                                    base,
                                    p_start,
                                    p_end,
                                    p_ctr,
                                    climb_ccw,
                                    z_next,
                                    cfg.linear_cut_feed,
                                    tr,
                                    climb_ccw,
                                    cfg.max_feed_mm_min,
                                );
                                cur_pos = p_end;
                            }
                            s_prev = s_next;
                        }
                        // Peel -u spine
                        let mut s_prev_n = (-inner_r_est).max(s_lo);
                        while s_prev_n > s_lo + 1e-3 {
                            let s_next_n = (s_prev_n - step_s).max(s_lo);
                            let p_back = to_spine(s_prev_n, half_r * t_sign);
                            let p_start = to_spine(s_next_n, half_r * t_sign);
                            let p_end = to_spine(s_next_n, -half_r * t_sign);
                            let p_ctr = to_spine(s_next_n, 0.0);
                            if region.is_valid(p_back) && region.is_valid(p_start) && region.is_valid(p_end) {
                                emit_micro_lift_return(moves, base, cur_pos, p_back, z_next, z_cap, cfg);
                                moves.push(Move {
                                    kind: "linear".into(),
                                    x: Some(p_start.0),
                                    y: Some(p_start.1),
                                    z: Some(z_next),
                                    feed: Some(cfg.linear_cut_feed),
                                    feed_mode: Some("mm_min".into()),
                                    ..base.clone()
                                });
                                emit_scaled_arc(
                                    moves,
                                    base,
                                    p_start,
                                    p_end,
                                    p_ctr,
                                    climb_ccw,
                                    z_next,
                                    cfg.linear_cut_feed,
                                    tr,
                                    climb_ccw,
                                    cfg.max_feed_mm_min,
                                );
                                cur_pos = p_end;
                            }
                            s_prev_n = s_next_n;
                        }
                    }
                }

                // 3. Expand outward ring-by-ring with micro-trochoidal corner relief + micro-lift + RCT
                let rough_end = if pocket_comp_mode != MillCompMode::Cam && rings.len() > 1 {
                    rings.len() - 1
                } else if pocket_comp_mode != MillCompMode::Cam {
                    0
                } else {
                    rings.len()
                };
                for ring in &rings[..rough_end] {
                    let near = ring.starting_nearest(cur_pos);
                    let link_ok = wall_poly
                        .as_deref()
                        .map_or_else(|| region.segment_valid(cur_pos, near.start), |w| link_keeps_clear(cur_pos, near.start, w, eff_inset));
                    if link_ok {
                        moves.push(Move {
                            kind: "linear".into(),
                            x: Some(near.start.0),
                            y: Some(near.start.1),
                            z: Some(z_next),
                            feed: Some(cfg.linear_cut_feed),
                            feed_mode: Some("mm_min".into()),
                            ..base.clone()
                        });
                    } else {
                        emit_safe_retract_transfer(
                            moves,
                            base,
                            near.start,
                            z_cur,
                            z_next,
                            safe_link_z,
                            clearance_z,
                            plunge_feed,
                        );
                    }
                    cur_pos = emit_ring_with_corner_relief(
                        moves,
                        base,
                        &near,
                        z_next,
                        z_cap,
                        tr,
                        climb_ccw,
                        cfg,
                        region,
                    );
                }

                // Optional CRC finish wall pass
                if pocket_comp_mode != MillCompMode::Cam {
                    let finish_paths: Vec<ContourPath2D> =
                        if pocket_comp_mode == MillCompMode::Controller && !nominal_wall_paths.is_empty() {
                            nominal_wall_paths.clone()
                        } else {
                            vec![rings.last().unwrap().clone()]
                        };
                    let lead_arc_r = parse_lead_arc_rad(op.fields.get("lead_in"));
                    let lead_d = if pocket_comp_mode == MillCompMode::Controller {
                        q_opt(op.fields.get("lead_in")).unwrap_or(tr + 2.0).max(tr + 1.5)
                    } else {
                        q_opt(op.fields.get("lead_in")).unwrap_or(2.0).max(1.5)
                    };
                    let lead_out_d = if pocket_comp_mode == MillCompMode::Controller {
                        q_opt(op.fields.get("lead_out")).unwrap_or(lead_d).max(tr + 1.5)
                    } else {
                        q_opt(op.fields.get("lead_out")).unwrap_or(lead_d).max(1.5)
                    };
                    let mut on_floor = true;
                    for fp in &finish_paths {
                        emit_crc_contour_pass(
                            moves,
                            fp,
                            z_cur,
                            z_next,
                            safe_link_z,
                            clearance_z,
                            plunge_feed,
                            cfg.linear_cut_feed,
                            crc_code,
                            pocket_comp_mode,
                            lead_d,
                            lead_out_d,
                            lead_arc_r,
                            true,
                            tr,
                            on_floor,
                            base,
                        );
                        on_floor = false;
                    }
                }

                if let Some(cb) = cad_boundary {
                    attach_cad_to_last_cut(
                        moves,
                        json!({
                            "kind": "pocket",
                            "boundary": cb,
                            "islands": [],
                            "z_top": r2(z_top),
                            "z_bottom": r2(z_next),
                            "wall_alw": r2(leave_w),
                            "floor_alw": r2(leave_f),
                            "tool_rad": r2(tr),
                        }),
                    );
                }
                moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                deepest_cut_z = deepest_cut_z.min(z_next);
                z_cur = z_next;
            }
            return;
        }
    }

    // =========================================================================
    // GENERAL NON-CONVEX POLYGON OR ISLAND POCKET:
    // Stock-aware multi-lobe outward directional constant-engagement peeling
    // =========================================================================
    let Some((bx0, bx1, by0, by1)) = contour_world_bounds(cont, &op.transform) else {
        return;
    };
    let island_keepouts: Vec<Option<IslandKeepout2D>> = island_contours
        .iter()
        .map(|ic| {
            let exp = if contour_is_pre_offset(ic) { 0.0 } else { tr + leave_w };
            build_island_keepout(ic, exp, &op.transform, cut_dir)
        })
        .collect();
    let all_island_keepouts: Vec<&IslandKeepout2D> = island_keepouts.iter().flatten().collect();
    let wall_paths: Vec<ContourPath2D> = contour_paths(cont, -eff_inset, &op.transform, true, cut_dir)
        .into_iter()
        .flat_map(|wp| {
            wall_loop_outside_island_refs(&wp, &all_island_keepouts).unwrap_or_else(|| vec![wp])
        })
        .collect();
    let island_paths: Vec<ContourPath2D> = island_contours
        .iter()
        .enumerate()
        .flat_map(|(idx, ic)| {
            let exp = if contour_is_pre_offset(ic) { 0.0 } else { tr + leave_w };
            let others: Vec<&IslandKeepout2D> = island_keepouts
                .iter()
                .enumerate()
                .filter(|&(j, _)| j != idx)
                .filter_map(|(_, ko)| ko.as_ref())
                .collect();
            contour_paths(ic, exp, &op.transform, false, cut_dir)
                .into_iter()
                .flat_map(|ip| {
                    wall_loop_outside_island_refs(&ip, &others).unwrap_or_else(|| vec![ip])
                })
                .collect::<Vec<_>>()
        })
        .collect();

    let mut deepest_cut_z = deepest_emitted_cut_z;
    let mut z_cur = z_top;
    while z_cur > target_bot + 1e-6 {
        let z_next = (z_cur - step_down).max(target_bot);
        let entry_z_top = z_cur.max(deepest_cut_z);
        let z_cap = (entry_z_top + clearance_z).min(retract_z);
        let mut grid = StockGrid::new(region, bx0, bx1, by0, by1, cfg.effective_ae_mm);
        let mut cur_pos: Option<(f64, f64)> = None;

        // Clear up to 6 disconnected pocket lobes/bays if islands or non-convex geometry splits the pocket
        for lobe_iter in 0..6 {
            let entry_opt = if lobe_iter == 0 {
                // Check pre-drilled pilot first
                let mut best_pilot: Option<((f64, f64), f64)> = None;
                for &(px, py, pdia, pz_top, pz_bot) in drilled_pilots {
                    if pz_top < z_cur - 0.1 || pz_bot > z_next + 0.1 || pdia < tdia * 0.5 {
                        continue;
                    }
                    let clr = region.clearance((px, py));
                    if clr >= 0.25 && best_pilot.is_none_or(|b| clr > b.1) {
                        best_pilot = Some(((px, py), clr));
                    }
                }
                best_pilot.or_else(|| grid.find_best_uncut_entry(region, tr))
            } else {
                grid.find_best_uncut_entry(region, tr)
            };

            let Some((entry_c, entry_clr)) = entry_opt else {
                break;
            };
            if cur_pos.is_some() {
                moves.push(Move {
                    kind: "rapid".into(),
                    z: Some(safe_link_z),
                    ..base.clone()
                });
            } else {
                moves.push(Move {
                    kind: "rapid".into(),
                    z: Some(retract_z),
                    ..base.clone()
                });
            }

            // Helical or plunge entry at lobe's roomiest valid spot
            let hr = if use_helix && req_helix_r > 0.2 {
                req_helix_r.min((entry_clr - 0.05).max(0.0))
            } else {
                0.0
            };
            let opened_r = if hr > 0.2 {
                emit_helix_entry(
                    moves,
                    base,
                    (entry_c.0 + hr, entry_c.1),
                    entry_c,
                    entry_z_top,
                    z_next,
                    clearance_z,
                    helix_ramp_deg,
                    plunge_feed,
                );
                hr
            } else {
                moves.push(Move { kind: "rapid".into(), x: Some(entry_c.0), y: Some(entry_c.1), ..base.clone() });
                moves.push(Move { kind: "rapid".into(), z: Some(crate::cycle_opt::live_z_approach(entry_z_top, z_top.max(deepest_cut_z), clearance_z, retract_z)), ..base.clone() });
                moves.push(Move { kind: "linear".into(), z: Some(z_next), feed: Some(plunge_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                0.0
            };

            // Outward low-ae circular opening up to local clearance (capped to keep opening compact)
            let target_open_r = entry_clr.min(tr * 2.5);
            let pos_after_open = emit_spiral_circle_opening(
                moves,
                base,
                entry_c,
                opened_r,
                target_open_r,
                z_next,
                tr,
                climb_ccw,
                cfg,
                Some(&mut grid),
            );
            cur_pos = Some(pos_after_open);

            // Peel outward from opened cavity in +X, -X, +Y, -Y at <= ae_eff with micro-lift returns
            let y_lo = by0 + eff_inset;
            let y_hi = by1 - eff_inset;
            let x_lo = bx0 + eff_inset;
            let x_hi = bx1 - eff_inset;

            // +X slices (t_dir = (0, +1) for climb)
            let (ty0_px, ty1_px) = if climb { (y_lo, y_hi) } else { (-y_hi, -y_lo) };
            emit_directional_peel_slices(
                moves,
                base,
                region,
                &mut grid,
                (entry_c.0, 0.0),
                (1.0, 0.0),
                target_open_r.max(0.0),
                (x_hi - entry_c.0).max(0.0),
                ty0_px,
                ty1_px,
                z_cur,
                z_next,
                z_cap,
                safe_link_z,
                clearance_z,
                plunge_feed,
                tr,
                climb,
                cfg,
                tool,
                active_clamps,
                false,
                &mut cur_pos,
            );
            // -X slices (t_dir = (0, -1) for climb)
            let (ty0_nx, ty1_nx) = if climb { (-y_hi, -y_lo) } else { (y_lo, y_hi) };
            emit_directional_peel_slices(
                moves,
                base,
                region,
                &mut grid,
                (entry_c.0, 0.0),
                (-1.0, 0.0),
                target_open_r.max(0.0),
                (entry_c.0 - x_lo).max(0.0),
                ty0_nx,
                ty1_nx,
                z_cur,
                z_next,
                z_cap,
                safe_link_z,
                clearance_z,
                plunge_feed,
                tr,
                climb,
                cfg,
                tool,
                active_clamps,
                false,
                &mut cur_pos,
            );
            // +Y slices (t_dir = (-1, 0) for climb)
            let (tx0_py, tx1_py) = if climb { (-x_hi, -x_lo) } else { (x_lo, x_hi) };
            emit_directional_peel_slices(
                moves,
                base,
                region,
                &mut grid,
                (0.0, entry_c.1),
                (0.0, 1.0),
                target_open_r.max(0.0),
                (y_hi - entry_c.1).max(0.0),
                tx0_py,
                tx1_py,
                z_cur,
                z_next,
                z_cap,
                safe_link_z,
                clearance_z,
                plunge_feed,
                tr,
                climb,
                cfg,
                tool,
                active_clamps,
                false,
                &mut cur_pos,
            );
            // -Y slices (t_dir = (+1, 0) for climb)
            let (tx0_ny, tx1_ny) = if climb { (x_lo, x_hi) } else { (-x_hi, -x_lo) };
            emit_directional_peel_slices(
                moves,
                base,
                region,
                &mut grid,
                (0.0, entry_c.1),
                (0.0, -1.0),
                target_open_r.max(0.0),
                (entry_c.1 - y_lo).max(0.0),
                tx0_ny,
                tx1_ny,
                z_cur,
                z_next,
                z_cap,
                safe_link_z,
                clearance_z,
                plunge_feed,
                tr,
                climb,
                cfg,
                tool,
                active_clamps,
                false,
                &mut cur_pos,
            );
        }

        // Final perimeter wall cleanup pass (clipped around islands)
        for wp in &wall_paths {
            let near = cur_pos.map_or_else(|| wp.clone(), |p| wp.starting_nearest(p));
            if let Some(prev) = cur_pos {
                if region.segment_valid(prev, near.start)
                    && !segment_blocked_by_clamps(prev, near.start, z_next, tool, active_clamps)
                    && !grid.segment_cuts_material(prev, near.start, tr)
                {
                    emit_micro_lift_return(moves, base, prev, near.start, z_next, z_cap, cfg);
                } else {
                    emit_safe_retract_transfer(
                        moves,
                        base,
                        near.start,
                        z_cur,
                        z_next,
                        safe_link_z,
                        clearance_z,
                        plunge_feed,
                    );
                }
            } else {
                emit_safe_retract_transfer(
                    moves,
                    base,
                    near.start,
                    z_cur,
                    z_next,
                    safe_link_z,
                    clearance_z,
                    plunge_feed,
                );
            }
            emit_contour_path_moves_scaled(moves, &near, z_next, cfg.linear_cut_feed, concave_arc, base);
            cur_pos = Some(near.end());
        }

        // Final island boss cleanup passes
        for ip in &island_paths {
            let near = cur_pos.map_or_else(|| ip.clone(), |p| ip.starting_nearest(p));
            if let Some(prev) = cur_pos {
                if region.segment_valid(prev, near.start)
                    && !segment_blocked_by_clamps(prev, near.start, z_next, tool, active_clamps)
                    && !grid.segment_cuts_material(prev, near.start, tr)
                {
                    emit_micro_lift_return(moves, base, prev, near.start, z_next, z_cap, cfg);
                } else {
                    emit_wall_backoff_before_retract(
                        moves,
                        base,
                        &region,
                        prev,
                        z_next,
                        cfg,
                        tool,
                        active_clamps,
                    );
                    emit_safe_retract_transfer(
                        moves,
                        base,
                        near.start,
                        z_cur,
                        z_next,
                        safe_link_z,
                        clearance_z,
                        plunge_feed,
                    );
                }
            } else {
                emit_safe_retract_transfer(
                    moves,
                    base,
                    near.start,
                    z_cur,
                    z_next,
                    safe_link_z,
                    clearance_z,
                    plunge_feed,
                );
            }
            emit_contour_path_moves_scaled(moves, &near, z_next, cfg.linear_cut_feed, concave_arc, base);
            cur_pos = Some(near.end());
        }

        if let Some(cb) = cad_boundary {
            attach_cad_to_last_cut(
                moves,
                json!({
                    "kind": "pocket",
                    "boundary": cb,
                    "islands": cad_islands,
                    "z_top": r2(z_top),
                    "z_bottom": r2(z_next),
                    "wall_alw": r2(leave_w),
                    "floor_alw": r2(leave_f),
                    "tool_rad": r2(tr),
                }),
            );
        }
        if let Some(prev) = cur_pos {
            let _ = emit_wall_backoff_before_retract(
                moves,
                base,
                &region,
                prev,
                z_next,
                cfg,
                tool,
                active_clamps,
            );
        }
        moves.push(Move {
            kind: "rapid".into(),
            z: Some(retract_z),
            ..base.clone()
        });
        deepest_cut_z = deepest_cut_z.min(z_next);
        z_cur = z_next;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn resolve_setup_stock_box_2d_always_uses_internal_stock_center_frame() {
        let cases = [
            ("stock_center", "stock_center", "stock_center", "stock_center"),
            ("stock_left", "stock_rear", "part_left", "part_front"),
            ("stock_left", "stock_front", "part_right", "part_rear"),
            ("stock_right", "stock_rear", "part_left", "part_rear"),
        ];
        for (op1_x, op1_y, op2_x, op2_y) in cases {
            let src = format!(
                r#"clearnc v1
program "StockBoxFrameTest" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}}
stock {{ form: block, size: (120mm, 80mm, 30mm) }}
tools {{
  tool em10 {{ pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 30mm, center_cutting: true }}
}}
contour outer {{ rect center: (0mm, 0mm), size: (100mm, 64mm), corner_rad: 5mm }}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 6mm, jaw_top_z: -24mm }}
  datum {{ work_offset: "G54", x_zero: {op1_x}, y_zero: {op1_y}, z_zero: stock_top }}
  safety {{ retract_z: 30mm, clearance_z: 3mm }}
  step "Outer" {{
    profile_outside {{ tool: em10, contour: outer, z_top: 0mm, z_bottom: -16mm, step_down: 4mm, speed: 6000 rpm, feed: 1000 mm/min }}
  }}
}}
setup "Op 2 Back -Z" (axis: -Z) {{
  workholding {{ type: vise, from_setup: 1, flip: flip_front_to_back, jaw_top_z: -14mm, parallels_top_z: -24mm }}
  datum {{ work_offset: "G55", part_thickness: 24mm, x_zero: {op2_x}, y_zero: {op2_y}, z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 3mm }}
  step "No-op" {{
    dwell {{ seconds: 0.5 }}
  }}
}}
setup "Op 3 Side +Y" (axis: +Y) {{
  workholding {{ type: vise, from_setup: 1, flip: stand_back_up, jaw_top_z: -45mm }}
  datum {{ work_offset: "G56", x_zero: stock_left, y_zero: stock_rear, z_zero: stock_top }}
  safety {{ retract_z: 30mm, clearance_z: 3mm }}
  step "No-op" {{
    dwell {{ seconds: 0.5 }}
  }}
}}
"#
            );
            let (_, expanded) = crate::validate_source(&src);
            let prog = expanded.expect("expanded program");

            // Op 1 (+Z): local stock extents are 120 x 80 -> always [-60, 60] x [-40, 40]
            let b1 = resolve_setup_stock_box_2d(&prog, &prog.setups[0], None)
                .expect("Op 1 StockBox2D");
            assert!(
                (b1.x_min - (-60.0)).abs() < 1e-6
                    && (b1.x_max - 60.0).abs() < 1e-6
                    && (b1.y_min - (-40.0)).abs() < 1e-6
                    && (b1.y_max - 40.0).abs() < 1e-6,
                "Op 1 ({op1_x}/{op1_y}) returned shifted stock box: {b1:?}"
            );

            // Op 2 (-Z finished part walls): local stock extents are 120 x 80 -> always [-60, 60] x [-40, 40]
            let b2 = resolve_setup_stock_box_2d(&prog, &prog.setups[1], None)
                .expect("Op 2 StockBox2D");
            assert!(
                (b2.x_min - (-60.0)).abs() < 1e-6
                    && (b2.x_max - 60.0).abs() < 1e-6
                    && (b2.y_min - (-40.0)).abs() < 1e-6
                    && (b2.y_max - 40.0).abs() < 1e-6,
                "Op 2 ({op2_x}/{op2_y}) returned shifted stock box: {b2:?}"
            );

            // Op 3 (+Y side flip): local stock extents are 120 x 30 -> always [-60, 60] x [-15, 15]
            let b3 = resolve_setup_stock_box_2d(&prog, &prog.setups[2], None)
                .expect("Op 3 StockBox2D");
            assert!(
                (b3.x_min - (-60.0)).abs() < 1e-6
                    && (b3.x_max - 60.0).abs() < 1e-6
                    && (b3.y_min - (-15.0)).abs() < 1e-6
                    && (b3.y_max - 15.0).abs() < 1e-6,
                "Op 3 (+Y side flip) returned shifted stock box: {b3:?}"
            );
        }
    }
}
