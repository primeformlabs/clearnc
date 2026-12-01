//! Compile-time static safety validator for ClearNC v1.
//! Enforces universal rules, all 10 Lathe safety rules, and all 11 3-Axis Milling safety rules.

use std::collections::HashMap;

use crate::diagnostics::ValidationReport;
use crate::expander::{EvalVal, EvaluatedContour, EvaluatedProfile, ExpandedOp, ExpandedProgram, ExpandedSetup};
use crate::geom2d::{
    contour_to_polygon, parse_eval_vertices, point_in_polygon, polygon_min_span, tessellate_loop,
    DEFAULT_ARC_SEGS,
};
use crate::units::Dimension;

const LATHE_OPS: &[&str] = &[
    "face", "turn_rough", "turn_finish", "bore_rough", "bore_finish",
    "groove", "thread", "center_drill", "drill", "ream", "tap",
    "corner_break", "part_off", "tailstock", "dwell", "raw_toolpath",
];

const MILL3_OPS: &[&str] = &[
    "face_mill", "level_rough", "pocket", "rest_pocket",
    "profile_outside", "profile_inside", "slot",
    "spot_drill", "drill", "countersink", "ream", "bore", "tap",
    "edge_break", "surface_finish", "sampled_surface", "raw_toolpath",
    "dwell", "clamp_swap", "datum_pickup", "reclamp", "locate_datum",
];

const MILL5_OPS: &[&str] = &[
    "face_mill", "level_rough", "pocket", "rest_pocket",
    "profile_outside", "profile_inside", "slot",
    "spot_drill", "drill", "countersink", "ream", "bore", "tap",
    "edge_break", "surface_finish", "sampled_surface", "raw_toolpath",
    "dwell", "clamp_swap", "datum_pickup", "reclamp", "locate_datum",
    "sampled_5axis",
];

const MILLTURN_TURN_OPS: &[&str] = &[
    "face", "back_face", "turn_rough", "turn_finish", "bore_rough", "bore_finish",
    "groove", "thread", "corner_break", "part_off",
];

const MILLTURN_MILL_OPS: &[&str] = &[
    "face_mill", "level_rough", "pocket", "rest_pocket",
    "profile_outside", "profile_inside", "slot",
    "spot_drill", "countersink", "edge_break", "surface_finish", "bore",
];

const MILLTURN_HOLE_OPS: &[&str] = &[
    "center_drill", "drill", "ream", "tap",
];

const TURN_TOOL_TYPES: &[&str] = &[
    "od_turn", "id_bore", "od_groove", "id_groove", "od_thread", "id_thread", "part_off",
];

const HOLE_TOOL_TYPES: &[&str] = &[
    "center_drill", "spot_drill", "twist_drill", "rigid_tap", "reamer", "bore_head",
];

const MILL_TOOL_TYPES: &[&str] = &[
    "face_mill", "flat_end_mill", "ball_end_mill", "chamfer_mill",
    "spot_drill", "twist_drill", "rigid_tap", "reamer", "bore_head",
    "touch_probe",
];

pub fn parse_iso_metric(spec: &str) -> Option<(f64, f64)> {
    let s = spec.trim();
    let rest = s.strip_prefix('M').or_else(|| s.strip_prefix('m'))?;
    let (d_str, p_str) = rest.split_once('x').or_else(|| rest.split_once('X'))?;
    let d = d_str.parse::<f64>().ok()?;
    let p = p_str.parse::<f64>().ok()?;
    if d > 0.0 && p > 0.0 {
        Some((d, p))
    } else {
        None
    }
}

pub fn iso_metric_minor_band(spec: &str) -> Option<(f64, f64, f64)> {
    let (d, p) = parse_iso_metric(spec)?;
    let d1 = d - 1.082532 * p;
    let td1 = (0.25 * p.powf(0.7)).max(0.15);
    Some((d, d1 - 0.05, d1 + td1 + 0.05))
}

pub fn validate_program(prog: &ExpandedProgram, report: &mut ValidationReport) {
    if !matches!(prog.flavor.as_str(), "lathe" | "mill_3axis" | "mill_5axis" | "mill_turn") {
        report.add_error(
            "CNC-U00",
            "invalid_flavor",
            format!(
                "Unknown flavor '{}'. Expected 'lathe', 'mill_3axis', 'mill_5axis', or 'mill_turn'.",
                prog.flavor
            ),
            None,
            None,
            None,
            None,
        );
        return;
    }
    if prog.units != "metric" {
        report.add_error(
            "CNC-U01",
            "units_metric_only",
            format!("ClearNC v1 requires 'units: metric', got '{}'.", prog.units),
            None,
            None,
            None,
            None,
        );
    }
    if prog.setups.is_empty() {
        report.add_error("CNC-U02", "no_setups", "Program must define at least one setup.", None, None, None, None);
        return;
    }

    if let Some(ref to) = prog.tool_order {
        if !matches!(to.as_str(), "batched" | "strict") {
            report.add_error(
                "CNC-U00",
                "invalid_tool_order",
                format!("Unknown tool_order '{to}'. Expected 'batched' or 'strict'."),
                None,
                None,
                None,
                None,
            );
        }
    }
    for setup in &prog.setups {
        if let Some(val) = setup.safety.get("tool_order") {
            let s = val.as_str().unwrap_or("");
            if !matches!(s, "batched" | "strict") {
                report.add_error(
                    "CNC-U00",
                    "invalid_tool_order",
                    format!("Unknown safety tool_order '{s}'. Expected 'batched' or 'strict'."),
                    Some(setup.span),
                    Some(&setup.title),
                    None,
                    None,
                );
            }
        }
        for step in &setup.steps {
            if let Some(ref ord) = step.order {
                if !matches!(ord.as_str(), "batched" | "strict") {
                    report.add_error(
                        "CNC-U00",
                        "invalid_step_order",
                        format!("Unknown step order '{ord}'. Expected 'batched' or 'strict'."),
                        Some(step.span),
                        Some(&setup.title),
                        Some(&step.title),
                        None,
                    );
                }
            }
        }
    }

    validate_stock_forms(prog, report);

    if prog.flavor == "lathe" {
        validate_lathe(prog, report);
    } else if prog.flavor == "mill_5axis" {
        validate_mill5(prog, report);
    } else if prog.flavor == "mill_turn" {
        validate_millturn(prog, report);
    } else {
        validate_mill3(prog, report);
    }
}

/// Whether a lathe setup flips the workpiece end-for-end (180°) relative to the prior setup.
pub(crate) fn lathe_setup_flipped(setup: &ExpandedSetup) -> bool {
    setup
        .workholding
        .get("flipped")
        .and_then(EvalVal::as_bool)
        .unwrap_or(setup.index > 1)
}

/// Infer the finished axial flip length `L_fin` (mm) between `prev_setup` and `cur_setup`
/// such that `z_prev = -L_fin - z_cur` (i.e. `cur_setup`'s Z=0 finished front face lies at
/// `z_prev = -L_fin`).
pub(crate) fn infer_lathe_flip_length(
    prog: &ExpandedProgram,
    prev_setup: &ExpandedSetup,
    cur_setup: &ExpandedSetup,
) -> Option<f64> {
    let mut op2_face_from: Option<f64> = None;
    let mut op2_face_to: Option<f64> = None;
    for step in &cur_setup.steps {
        for op in &step.ops {
            if op.kind == "face" {
                if let Some(fz) = q_val(op.fields.get("from_z"), &[Dimension::Length]) {
                    op2_face_from = Some(op2_face_from.map_or(fz, |cur| cur.max(fz)));
                }
                if let Some(tz) = q_val(op.fields.get("to_z"), &[Dimension::Length]) {
                    op2_face_to = Some(op2_face_to.map_or(tz, |cur| cur.min(tz)));
                }
            }
        }
    }
    let op2_face_alw = match (op2_face_from, op2_face_to) {
        (Some(f), Some(t)) if f > t => f - t,
        _ => 0.0,
    };

    // 1. Explicit part_length if declared on workholding or stock
    if let Some(pl) = q_val(cur_setup.workholding.get("part_length"), &[Dimension::Length])
        .or_else(|| q_val(prog.stock.get("part_length"), &[Dimension::Length]))
    {
        if pl > 1e-3 {
            return Some(pl);
        }
    }

    // 2. Exact part_off plane from previous setup: parted blank spans [at_z, 0]
    let mut prev_part_off_z: Option<f64> = None;
    for step in &prev_setup.steps {
        for op in &step.ops {
            if op.kind == "part_off" {
                if let Some(az) = q_val(op.fields.get("at_z"), &[Dimension::Length]) {
                    prev_part_off_z = Some(az);
                }
            }
        }
    }
    if let Some(az) = prev_part_off_z {
        let raw_len = (-az).max(0.0);
        if raw_len > 1e-3 {
            return Some((raw_len - op2_face_alw).max(0.5));
        }
    }

    // 3. Op 2 chuck workholding envelope: (-jaw_face_z) + grip_len == flipped workpiece length from Z=0
    let cur_jfz = q_val(cur_setup.workholding.get("jaw_face_z"), &[Dimension::Length]);
    let cur_grip = q_val(cur_setup.workholding.get("grip_len"), &[Dimension::Length]);
    if let (Some(jfz), Some(grip)) = (cur_jfz, cur_grip) {
        let len = (-jfz).max(0.0) + grip.max(0.0);
        if len > 1e-3 {
            return Some(len);
        }
    }

    // 4. Fallback when no part_off or Op 2 workholding length: declared stock length, prev workholding, or stick_out
    if let Some(sl) = q_val(prog.stock.get("length"), &[Dimension::Length]) {
        if sl > 1e-3 {
            return Some((sl - op2_face_alw).max(0.5));
        }
    }
    let prev_jfz = q_val(prev_setup.workholding.get("jaw_face_z"), &[Dimension::Length]);
    let prev_grip = q_val(prev_setup.workholding.get("grip_len"), &[Dimension::Length]);
    if let (Some(jfz), Some(grip)) = (prev_jfz, prev_grip) {
        let len = (-jfz).max(0.0) + grip.max(0.0);
        if len > 1e-3 {
            return Some((len - op2_face_alw).max(0.5));
        }
    }
    q_val(prog.stock.get("stick_out"), &[Dimension::Length])
        .filter(|&v| v > 1e-3)
        .map(|v| (v - op2_face_alw).max(0.5))
}

#[derive(Debug, Clone)]
struct BoreSegment {
    z_lo: f64,
    z_hi: f64,
    dia_at_lo: f64,
    dia_at_hi: f64,
}

#[derive(Debug, Clone)]
struct LatheBoreProfile {
    base_dia: f64,
    cuts: Vec<BoreSegment>,
}

impl LatheBoreProfile {
    fn new(base_dia: f64) -> Self {
        Self {
            base_dia: base_dia.max(0.0),
            cuts: Vec::new(),
        }
    }

    fn add_axial_hole(&mut self, z_a: f64, z_b: f64, dia: f64) {
        if dia <= 0.0 {
            return;
        }
        self.cuts.push(BoreSegment {
            z_lo: z_a.min(z_b),
            z_hi: z_a.max(z_b),
            dia_at_lo: dia,
            dia_at_hi: dia,
        });
    }

    fn add_bore_profile(&mut self, prof: &EvaluatedProfile) {
        if prof.segments.len() == 1 {
            let s = &prof.segments[0];
            self.add_axial_hole(s.z_mm, 0.0, s.dia_mm);
            return;
        }
        for w in prof.segments.windows(2) {
            let (a, b) = (&w[0], &w[1]);
            let (z_lo, dia_at_lo, z_hi, dia_at_hi) = if a.z_mm <= b.z_mm {
                (a.z_mm, a.dia_mm, b.z_mm, b.dia_mm)
            } else {
                (b.z_mm, b.dia_mm, a.z_mm, a.dia_mm)
            };
            self.cuts.push(BoreSegment {
                z_lo,
                z_hi,
                dia_at_lo,
                dia_at_hi,
            });
        }
    }

    fn dia_at_z(&self, z: f64) -> f64 {
        let mut best = self.base_dia;
        for seg in &self.cuts {
            if z >= seg.z_lo - 1e-4 && z <= seg.z_hi + 1e-4 {
                let d = if (seg.z_hi - seg.z_lo).abs() > 1e-6 {
                    let t = ((z - seg.z_lo) / (seg.z_hi - seg.z_lo)).clamp(0.0, 1.0);
                    seg.dia_at_lo + t * (seg.dia_at_hi - seg.dia_at_lo)
                } else {
                    seg.dia_at_lo.max(seg.dia_at_hi)
                };
                if d > best {
                    best = d;
                }
            }
        }
        best
    }

    /// Exact minimum pre-existing bore diameter across the boring bar entry path `[z_a, z_b]`.
    fn min_dia_on_range(&self, z_a: f64, z_b: f64) -> f64 {
        let lo = z_a.min(z_b);
        let hi = z_a.max(z_b);
        if (hi - lo).abs() < 1e-6 {
            return self.dia_at_z(lo);
        }
        let mut pts = vec![lo, hi];
        for seg in &self.cuts {
            if seg.z_lo > lo + 1e-5 && seg.z_lo < hi - 1e-5 {
                pts.push(seg.z_lo);
            }
            if seg.z_hi > lo + 1e-5 && seg.z_hi < hi - 1e-5 {
                pts.push(seg.z_hi);
            }
        }
        pts.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        pts.dedup_by(|a, b| (*a - *b).abs() < 1e-5);

        let mut min_d = f64::INFINITY;
        for &z in &pts {
            min_d = min_d.min(self.dia_at_z(z));
        }
        for w in pts.windows(2) {
            let mid = 0.5 * (w[0] + w[1]);
            min_d = min_d.min(self.dia_at_z(mid));
        }
        if min_d.is_finite() { min_d } else { self.base_dia }
    }

    /// Map bore segments from previous setup to a flipped (180°) setup via `z_new = -flip_len - z_old`.
    fn flip(&self, flip_len: f64) -> Self {
        let cuts = self
            .cuts
            .iter()
            .map(|seg| BoreSegment {
                z_lo: -flip_len - seg.z_hi,
                z_hi: -flip_len - seg.z_lo,
                dia_at_lo: seg.dia_at_hi,
                dia_at_hi: seg.dia_at_lo,
            })
            .collect();
        Self {
            base_dia: self.base_dia,
            cuts,
        }
    }
}

fn validate_lathe(prog: &ExpandedProgram, report: &mut ValidationReport) {
    let stock_dia = q_val(prog.stock.get("dia"), &[Dimension::Length, Dimension::Diameter]);
    let stock_bore = q_val(prog.stock.get("pre_bore"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(0.0);
    let mut prev_setup_bore: Option<(&ExpandedSetup, LatheBoreProfile)> = None;

    for setup in &prog.setups {
        let s_title = setup.title.as_str();
        // Rule L02: Mandatory safe_index
        match setup.safety.get("safe_index") {
            Some(EvalVal::Tuple(items)) if items.len() == 2 => {
                let si_dia = q_val(Some(&items[0]), &[Dimension::Diameter]);
                let si_z = q_val(Some(&items[1]), &[Dimension::Length]);
                if si_dia.is_none() || si_z.is_none() {
                    report.add_error(
                        "CNC-L09",
                        "lathe_explicit_diameter",
                        "safe_index must specify explicit (dia ... mm, z ... mm).",
                        Some(setup.span),
                        Some(s_title),
                        None,
                        None,
                    );
                } else if let (Some(sd), Some(sid)) = (stock_dia, si_dia) {
                    if sid <= sd {
                        report.add_error(
                            "CNC-L02",
                            "lathe_safe_index",
                            format!("safe_index diameter ({sid}mm) must exceed raw bar diameter ({sd}mm)."),
                            Some(setup.span),
                            Some(s_title),
                            None,
                            None,
                        );
                    }
                }
            }
            _ => {
                report.add_error(
                    "CNC-L02",
                    "lathe_safe_index",
                    "Lathe setup must declare 'safe_index: (dia ... mm, z ... mm)' in safety block.",
                    Some(setup.span),
                    Some(s_title),
                    None,
                    Some("Add safe_index clear of bar diameter and stick-out before turret indexing."),
                );
            }
        }

        let max_spindle = q_val(setup.safety.get("max_spindle"), &[Dimension::SpindleSpeed]);
        let jaw_face_z = q_val(setup.workholding.get("jaw_face_z"), &[Dimension::Length]);
        let jaw_margin = q_val(setup.safety.get("jaw_margin"), &[Dimension::Length]).unwrap_or(2.0);
        let mut tailstock_active = setup.workholding.get("tailstock_active").and_then(EvalVal::as_bool).unwrap_or(false);
        let mut tailstock_z = q_val(setup.workholding.get("tailstock_center_z"), &[Dimension::Length]);

        let mut bore_profile = match &prev_setup_bore {
            Some((prev_setup, prev_bore)) => {
                if lathe_setup_flipped(setup) {
                    if let Some(flip_len) = infer_lathe_flip_length(prog, prev_setup, setup) {
                        prev_bore.flip(flip_len)
                    } else {
                        LatheBoreProfile::new(stock_bore)
                    }
                } else {
                    prev_bore.clone()
                }
            }
            None => LatheBoreProfile::new(stock_bore),
        };
        let mut current_front_z = 0.0f64;
        for st in &setup.steps {
            for op in &st.ops {
                if op.kind == "face" {
                    if let Some(fz) = q_val(op.fields.get("from_z"), &[Dimension::Length]) {
                        current_front_z = current_front_z.max(fz);
                    }
                }
            }
        }
        let mut turned_od_profile: Option<&EvaluatedProfile> = None;
        let mut part_off_seen = false;

        for step in &setup.steps {
            for op in &step.ops {
                let st_title = op.step_title.as_str();
                if !LATHE_OPS.contains(&op.kind.as_str()) {
                    report.add_error(
                        "CNC-U09",
                        "flavor_operation_mismatch",
                        format!("Operation '{}' is not valid in 'lathe' flavor.", op.kind),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                    continue;
                }
                if op.kind == "tailstock" {
                    let act = op.fields.get("action").and_then(EvalVal::as_str).unwrap_or("retract");
                    match act {
                        "engage" | "advance" | "in" => {
                            tailstock_active = true;
                            if let Some(cz) = q_val(op.fields.get("center_z"), &[Dimension::Length]) {
                                tailstock_z = Some(cz);
                            }
                        }
                        "retract" | "out" => {
                            tailstock_active = false;
                        }
                        other => {
                            report.add_error(
                                "CNC-U00",
                                "invalid_tailstock_action",
                                format!("Unknown tailstock action '{other}'. Expected 'engage' or 'retract'."),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                None,
                            );
                        }
                    }
                    continue;
                }
                if op.kind == "dwell" {
                    continue;
                }
                if part_off_seen {
                    report.add_error(
                        "CNC-L06",
                        "lathe_part_off_last",
                        format!("Operation '{}' appears after 'part_off'. Nothing may cut after parting off.", op.kind),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                }

                let tool_name = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("");
                let Some(tool) = prog.tools.get(tool_name) else {
                    report.add_error(
                        "CNC-U10",
                        "unknown_tool",
                        format!("Tool '{tool_name}' referenced by '{}' is not declared in 'tools'.", op.kind),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                    continue;
                };

                // Rule L01: CSS requires max_spindle
                let speed = op.fields.get("speed").and_then(EvalVal::as_qty);
                if let Some(sp) = speed {
                    if sp.dimension == Dimension::SurfaceSpeed && max_spindle.map_or(true, |m| m <= 0.0) {
                        report.add_error(
                            "CNC-L01",
                            "lathe_css_max_rpm",
                            format!("Operation '{}' uses Constant Surface Speed ({sp}) without 'max_spindle' in safety.", op.kind),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Add 'max_spindle: <N> rpm' to the setup safety block."),
                        );
                    }
                }

                if let Some(fv) = op.fields.get("feed") {
                    let ok_feed = fv
                        .as_qty()
                        .is_some_and(|q| matches!(q.dimension, Dimension::FeedPerRev | Dimension::FeedPerMin));
                    if !ok_feed {
                        report.add_error(
                            "CNC-U01",
                            "unit_mismatch",
                            format!("Lathe operation '{}' feed must be in mm/rev or mm/min.", op.kind),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            None,
                        );
                    }
                }

                match op.kind.as_str() {
                    "face" => {
                        if let Some(tz) = q_val(op.fields.get("to_z"), &[Dimension::Length]) {
                            current_front_z = current_front_z.min(tz);
                        }
                    }
                    "turn_rough" | "turn_finish" | "bore_rough" | "bore_finish" => {
                        let pname = op.fields.get("profile").and_then(EvalVal::as_str).unwrap_or("");
                        let Some(prof) = prog.profiles.get(pname) else {
                            report.add_error(
                                "CNC-U11",
                                "unknown_profile",
                                format!("Profile '{pname}' is not defined."),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                None,
                            );
                            continue;
                        };
                        let expected_side = if op.kind.starts_with("turn_") { "od" } else { "id" };
                        if prof.side != expected_side {
                            report.add_error(
                                "CNC-L09",
                                "lathe_profile_side",
                                format!("Operation '{}' expects a '{expected_side}' profile, but '{pname}' is '{}'.", op.kind, prof.side),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                None,
                            );
                        } else if expected_side == "od" {
                            turned_od_profile = Some(prof);
                        }
                        if let Some(jfz) = jaw_face_z {
                            if let Some(min_z) = prof.segments.iter().map(|s| s.z_mm).reduce(f64::min) {
                                if min_z <= jfz + jaw_margin {
                                    report.add_error(
                                        "CNC-L03",
                                        "lathe_chuck_collision",
                                        format!("Profile '{pname}' reaches Z={min_z}mm, violating chuck jaw face at Z={jfz}mm (+{jaw_margin}mm margin)."),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        None,
                                    );
                                }
                            }
                        }
                        if op.kind.starts_with("bore_") {
                            let min_bore = q_val(tool.get("min_bore"), &[Dimension::Length, Dimension::Diameter]);
                            let max_reach = q_val(tool.get("max_reach"), &[Dimension::Length]);
                            let bore_z_lo = prof.segments.iter().map(|s| s.z_mm).reduce(f64::min).unwrap_or(0.0);
                            let bore_z_hi = prof
                                .segments
                                .iter()
                                .map(|s| s.z_mm)
                                .reduce(f64::max)
                                .unwrap_or(0.0)
                                .max(current_front_z);
                            let available_bore_dia = bore_profile.min_dia_on_range(bore_z_lo, bore_z_hi);
                            if let Some(mb) = min_bore {
                                if available_bore_dia < mb - 1e-6 {
                                    report.add_error(
                                        "CNC-L04",
                                        "lathe_boring_bar_fit",
                                        format!("Boring bar '{tool_name}' requires pre-existing bore >= {mb}mm, but current bore is {available_bore_dia}mm."),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Add a prior centerline 'drill' step wider than min_bore before boring."),
                                    );
                                }
                            }
                            if let Some(mr) = max_reach {
                                let depth = bore_z_lo.abs();
                                if depth > mr + 1e-6 {
                                    report.add_error(
                                        "CNC-L04",
                                        "lathe_boring_bar_reach",
                                        format!("Bore depth ({depth}mm) exceeds boring bar '{tool_name}' max_reach ({mr}mm)."),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        None,
                                    );
                                }
                            }
                            bore_profile.add_bore_profile(prof);
                        }
                    }
                    "center_drill" | "drill" | "ream" | "tap" => {
                        if let Some(sp) = speed {
                            if sp.dimension != Dimension::SpindleSpeed {
                                report.add_error(
                                    "CNC-L08",
                                    "lathe_axial_fixed_rpm",
                                    format!("Centerline '{}' must use fixed 'rpm', not Constant Surface Speed ({sp}).", op.kind),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    None,
                                );
                            }
                        }
                        if tailstock_active {
                            report.add_error(
                                "CNC-L03",
                                "lathe_tailstock_collision",
                                format!("Cannot run centerline '{}' while tailstock live center is active.", op.kind),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                None,
                            );
                        }
                        let depth = q_val(op.fields.get("depth"), &[Dimension::Length]);
                        let eff_depth = depth.unwrap_or(20.0).max(0.0);
                        let max_depth = q_val(tool.get("max_depth"), &[Dimension::Length]);
                        if let Some(md) = max_depth {
                            if eff_depth > md + 1e-6 {
                                report.add_error(
                                    "CNC-L08",
                                    "tool_depth_exceeded",
                                    format!("'{}' depth ({eff_depth:.2}mm) exceeds tool '{tool_name}' max_depth ({md:.2}mm).", op.kind),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Use a deeper-rated hole tool or reduce hole depth."),
                                );
                            }
                        }
                        let reach = q_val(tool.get("reach"), &[Dimension::Length])
                            .or_else(|| q_val(tool.get("max_reach"), &[Dimension::Length]));
                        if let Some(r) = reach {
                            if eff_depth > r + 1e-6 {
                                report.add_error(
                                    "CNC-L08",
                                    "tool_reach_exceeded",
                                    format!("'{}' depth ({eff_depth:.2}mm) exceeds tool '{tool_name}' reach ({r:.2}mm).", op.kind),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Use a longer-reach tool or reduce hole depth."),
                                );
                            }
                        }
                        if let Some(td) = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]) {
                            if op.kind != "tap" {
                                bore_profile.add_axial_hole(current_front_z.max(0.0), -eff_depth, td);
                            }
                        }
                    }
                    "groove" => {
                        let gw = q_val(op.fields.get("width"), &[Dimension::Length]);
                        let tw = q_val(tool.get("width"), &[Dimension::Length]);
                        let tmd = q_val(tool.get("max_depth"), &[Dimension::Length]);
                        let to_dia = q_val(op.fields.get("to_dia"), &[Dimension::Length, Dimension::Diameter]);
                        let z_start = q_val(op.fields.get("z_start"), &[Dimension::Length]).map(|z| z + op.transform.dz);
                        let tool_type = tool.get("type").and_then(EvalVal::as_str).unwrap_or("");
                        let side = op
                            .fields
                            .get("side")
                            .and_then(EvalVal::as_str)
                            .unwrap_or(if tool_type == "id_groove" { "id" } else { "od" });
                        let is_id = side == "id" || tool_type == "id_groove";
                        if let (Some(g), Some(t)) = (gw, tw) {
                            if g + 1e-6 < t {
                                report.add_error(
                                    "CNC-L07",
                                    "lathe_groove_width",
                                    format!("Groove width ({g}mm) is narrower than groove insert '{tool_name}' width ({t}mm)."),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    None,
                                );
                            }
                        }
                        if is_id {
                            let groove_z_hi = z_start.unwrap_or(0.0);
                            let groove_z_lo = groove_z_hi - gw.or(tw).unwrap_or(0.0).max(0.0);
                            let available_bore_dia =
                                bore_profile.min_dia_on_range(groove_z_lo, current_front_z.max(0.0));
                            if let Some(mb) = q_val(tool.get("min_bore"), &[Dimension::Length, Dimension::Diameter]) {
                                if available_bore_dia < mb - 1e-6 {
                                    report.add_error(
                                        "CNC-L04",
                                        "lathe_boring_bar_fit",
                                        format!("ID grooving bar '{tool_name}' requires pre-existing bore >= {mb}mm, but current bore is {available_bore_dia}mm."),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Add a prior centerline 'drill' or 'bore' step wider than min_bore before ID grooving."),
                                    );
                                }
                            }
                            if let Some(mr) = q_val(tool.get("max_reach"), &[Dimension::Length]) {
                                let depth = groove_z_lo.abs();
                                if depth > mr + 1e-6 {
                                    report.add_error(
                                        "CNC-L04",
                                        "lathe_boring_bar_reach",
                                        format!("ID groove depth ({depth}mm) exceeds grooving bar '{tool_name}' max_reach ({mr}mm)."),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        None,
                                    );
                                }
                            }
                            if let (Some(td), Some(md)) = (to_dia, tmd) {
                                let local_id = bore_profile.min_dia_on_range(groove_z_lo, groove_z_hi);
                                let radial_depth = (td - local_id).max(0.0) / 2.0;
                                if radial_depth > md + 1e-6 {
                                    report.add_error(
                                        "CNC-L07",
                                        "lathe_groove_depth",
                                        format!("ID groove radial depth ({radial_depth}mm from local Ø{local_id}mm to Ø{td}mm) exceeds insert '{tool_name}' max_depth ({md}mm)."),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        None,
                                    );
                                }
                            }
                            if let Some(td) = to_dia {
                                bore_profile.add_axial_hole(groove_z_hi, groove_z_lo, td);
                            }
                        } else if let (Some(sd), Some(td), Some(md)) = (stock_dia, to_dia, tmd) {
                            let local_od = od_dia_at_z(turned_od_profile, z_start, sd);
                            let radial_depth = (local_od - td).abs() / 2.0;
                            if radial_depth > md + 1e-6 {
                                report.add_error(
                                    "CNC-L07",
                                    "lathe_groove_depth",
                                    format!("Groove radial depth ({radial_depth}mm from local Ø{local_od}mm to Ø{td}mm) exceeds insert '{tool_name}' max_depth ({md}mm)."),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    None,
                                );
                            }
                        }
                        if let (Some(jfz), Some(zs), Some(g)) = (jaw_face_z, z_start, gw) {
                            if zs - g <= jfz + jaw_margin {
                                report.add_error(
                                    "CNC-L03",
                                    "lathe_chuck_collision",
                                    format!("Groove at Z={zs}mm violates chuck jaw clearance (jaw_face_z={jfz}mm)."),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    None,
                                );
                            }
                        }
                    }
                    "thread" => {
                        if speed.map_or(true, |sp| sp.dimension != Dimension::SpindleSpeed) {
                            report.add_error(
                                "CNC-L05",
                                "lathe_thread_fixed_rpm",
                                "Threading MUST use fixed 'rpm' (Constant Surface Speed is forbidden during synchronized threading).",
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                None,
                            );
                        }
                        let z_start = q_val(op.fields.get("z_start"), &[Dimension::Length]);
                        let z_end = q_val(op.fields.get("z_end"), &[Dimension::Length]);
                        if let (Some(jfz), Some(ze)) = (jaw_face_z, z_end) {
                            if ze <= jfz + jaw_margin {
                                report.add_error(
                                    "CNC-L05",
                                    "lathe_thread_clearance",
                                    format!("Thread end Z={ze}mm leaves insufficient run-out before chuck jaws (Z={jfz}mm)."),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    None,
                                );
                            }
                        }
                        if tailstock_active {
                            if let (Some(tz), Some(zs)) = (tailstock_z, z_start) {
                                if zs >= tz {
                                    report.add_error(
                                        "CNC-L03",
                                        "lathe_tailstock_collision",
                                        format!("Thread lead-in at Z={zs}mm collides with tailstock at Z={tz}mm."),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        None,
                                    );
                                }
                            }
                        }
                    }
                    "part_off" => {
                        part_off_seen = true;
                        let at_z = q_val(op.fields.get("at_z"), &[Dimension::Length]);
                        let bw = q_val(tool.get("width"), &[Dimension::Length]).unwrap_or(3.0);
                        if let (Some(jfz), Some(az)) = (jaw_face_z, at_z) {
                            if az - bw <= jfz + jaw_margin {
                                report.add_error(
                                    "CNC-L06",
                                    "lathe_part_off_jaw_clearance",
                                    format!("Part-off at Z={az}mm (blade {bw}mm) violates chuck jaw face at Z={jfz}mm (+{jaw_margin}mm margin)."),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    None,
                                );
                            }
                        }
                        if let (Some(sd), Some(md)) = (stock_dia, q_val(tool.get("max_dia"), &[Dimension::Length, Dimension::Diameter])) {
                            if sd > md + 1e-6 {
                                report.add_error(
                                    "CNC-L06",
                                    "lathe_part_off_reach",
                                    format!("Bar diameter ({sd}mm) exceeds part-off blade '{tool_name}' max_dia ({md}mm)."),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    None,
                                );
                            }
                        }
                    }
                    _ => {}
                }
            }
        }
        prev_setup_bore = Some((setup, bore_profile));
    }
}

#[derive(Debug, Clone)]
enum ClampZone {
    Box {
        x_min: f64,
        x_max: f64,
        y_min: f64,
        y_max: f64,
        z_top: f64,
    },
    Polygon {
        pts: Vec<(f64, f64)>,
        z_top: f64,
    },
}

impl ClampZone {
    fn z_top(&self) -> f64 {
        match self {
            Self::Box { z_top, .. } | Self::Polygon { z_top, .. } => *z_top,
        }
    }

    fn contains_xy(&self, x: f64, y: f64) -> bool {
        match self {
            Self::Box {
                x_min,
                x_max,
                y_min,
                y_max,
                ..
            } => x >= *x_min && x <= *x_max && y >= *y_min && y <= *y_max,
            Self::Polygon { pts, .. } => point_in_polygon(x, y, pts),
        }
    }
}

#[allow(dead_code)]
#[derive(Debug, Clone)]
struct DatumFeatureInfo {
    setup_index: usize,
    cx: f64,
    cy: f64,
    dia: Option<f64>,
    z_top: f64,
    z_bottom: f64,
}

#[derive(Debug, Clone)]
struct SetupPocketBBox {
    name: String,
    x_min: f64,
    x_max: f64,
    y_min: f64,
    y_max: f64,
    depth_mm: f64,
}

#[derive(Debug, Clone)]
struct SetupOuterSummary {
    w: f64,
    h: f64,
    depth_mm: f64,
    removed_top_alw: f64,
}

fn call_name_and_kwargs(v: Option<&EvalVal>) -> Option<(&str, Option<&HashMap<String, EvalVal>>)> {
    match v {
        Some(EvalVal::Call { name, kwargs, .. }) => Some((name.as_str(), Some(kwargs))),
        Some(EvalVal::Ident(s)) | Some(EvalVal::Str(s)) => Some((s.as_str(), None)),
        _ => None,
    }
}

fn collect_datum_refs_from_val(v: Option<&EvalVal>, out: &mut Vec<String>) {
    if let Some(EvalVal::Call { kwargs, .. }) = v {
        for key in ["datum", "x_datum", "y_datum", "datum_a", "datum_b", "feature"] {
            if let Some(tag) = kwargs.get(key).and_then(EvalVal::as_str) {
                if !tag.is_empty() {
                    out.push(tag.to_string());
                }
            }
        }
    }
}

fn contour_is_centered_circle(cont: &EvaluatedContour, tr: &crate::expander::Transform2D) -> bool {
    for it in &cont.items {
        if it.kind == "circle" {
            let (cx, cy) = match it.fields.get("center") {
                Some(EvalVal::Tuple(t)) if t.len() == 2 => (
                    t[0].as_qty().map(|q| q.value).unwrap_or(0.0),
                    t[1].as_qty().map(|q| q.value).unwrap_or(0.0),
                ),
                _ => (0.0, 0.0),
            };
            let (wcx, wcy) = tr.apply_xy(cx, cy);
            return wcx.hypot(wcy) <= 0.05;
        }
        return false;
    }
    false
}

fn op_is_axisymmetric_about_origin(op: &ExpandedOp, prog: &ExpandedProgram) -> bool {
    match op.kind.as_str() {
        "face_mill" | "clamp_swap" | "reclamp" | "locate_datum" | "datum_pickup" => true,
        "pocket" | "rest_pocket" | "profile_outside" | "profile_inside" | "edge_break" => {
            if op.fields.contains_key("path") {
                return false;
            }
            let Some(cname) = op
                .fields
                .get("boundary")
                .or_else(|| op.fields.get("contour"))
                .and_then(EvalVal::as_str)
            else {
                return false;
            };
            let Some(cont) = prog.contours.get(cname) else {
                return false;
            };
            if !contour_is_centered_circle(cont, &op.transform) {
                return false;
            }
            if let Some(EvalVal::List(isls)) = op.fields.get("islands") {
                for iv in isls {
                    if let Some(iname) = iv.as_str() {
                        if let Some(ic) = prog.contours.get(iname) {
                            if !contour_is_centered_circle(ic, &op.transform) {
                                return false;
                            }
                        }
                    }
                }
            }
            true
        }
        "spot_drill" | "drill" | "countersink" | "ream" | "bore" | "tap" => {
            let pts = resolve_op_points(op, prog);
            !pts.is_empty() && pts.iter().all(|&(x, y)| x.hypot(y) <= 0.05)
        }
        _ => false,
    }
}

/// The compiler and both simulators place block stock centred on X0 Y0, and only a locating step
/// (`datum_pickup`, `locate_datum`, `xy_from_datum`) moves it. These are the names a setup without
/// one may give that centre.
const XY_DATUMS_FROM_CENTRE: &[&str] = &["stock_center", "center", "part_center", "datum_bore"];

/// Rule M15: refuse an `x_zero` / `y_zero` that names another origin (an edge, a jaw) rather than
/// ignore it. The G-code would still be cut from the stock's centre, so a machinist who touches
/// off where the datum block says would cut every feature from the wrong origin: half the stock
/// off, for an edge.
fn check_xy_datum(
    setup: &ExpandedSetup,
    stock: &HashMap<String, EvalVal>,
    report: &mut ValidationReport,
) {
    let Some((sx, sy, _)) = stock_xyz_opt(stock) else {
        return; // stock from another program keeps that program's coordinates
    };
    let located = setup.datum.contains_key("xy_from_datum")
        || setup
            .steps
            .iter()
            .flat_map(|st| &st.ops)
            .any(|op| matches!(op.kind.as_str(), "datum_pickup" | "locate_datum"));
    if located {
        return; // X0 Y0 is set on a feature (a probed bore, dowel pins), and x_zero / y_zero name it
    }
    for (key, axis, half) in [("x_zero", "X", sx / 2.0), ("y_zero", "Y", sy / 2.0)] {
        let named = match setup.datum.get(key) {
            None => continue,
            Some(EvalVal::Ident(v) | EvalVal::Str(v)) => v.clone(),
            Some(EvalVal::Call { name, .. }) => name.clone(), // touch_center(outer_profile)
            Some(_) => "that value".to_string(),
        };
        if named == "touch_center" || XY_DATUMS_FROM_CENTRE.contains(&named.as_str()) {
            continue;
        }
        let off = if named.ends_with("_edge") {
            format!("{half:.1}mm off in {axis}")
        } else {
            "from the wrong origin".to_string()
        };
        report.add_error(
            "CNC-M15",
            "xy_datum_not_supported",
            format!(
                "Datum {key}: {named} is not supported: ClearNC programs block stock from its centre, so this G-code puts {axis}0 \
                 at the stock's centre, not at {named}. A machinist touching off at {named} would cut every feature {off}."
            ),
            Some(setup.span),
            Some(setup.title.as_str()),
            None,
            Some("Write the coordinates from the stock's centre with x_zero: stock_center / y_zero: stock_center, or set X0 Y0 on a feature with datum_pickup or locate_datum."),
        );
    }
}

fn stock_xyz_opt(stock: &HashMap<String, EvalVal>) -> Option<(f64, f64, f64)> {
    if let Some(EvalVal::Tuple(t)) = stock.get("size") {
        if t.len() == 3 {
            return Some((t[0].as_qty()?.value, t[1].as_qty()?.value, t[2].as_qty()?.value));
        }
    }
    None
}

fn contour_xy_bbox(cont: &EvaluatedContour, tr: &crate::expander::Transform2D) -> Option<(f64, f64, f64, f64)> {
    for it in &cont.items {
        if it.kind == "rect" {
            let (cx, cy) = match it.fields.get("center") {
                Some(EvalVal::Tuple(t)) if t.len() == 2 => (
                    t[0].as_qty().map(|q| q.value).unwrap_or(0.0),
                    t[1].as_qty().map(|q| q.value).unwrap_or(0.0),
                ),
                _ => (0.0, 0.0),
            };
            let (w, h) = match it.fields.get("size") {
                Some(EvalVal::Tuple(t)) if t.len() == 2 => (
                    t[0].as_qty().map(|q| q.value).unwrap_or(0.0),
                    t[1].as_qty().map(|q| q.value).unwrap_or(0.0),
                ),
                _ => return None,
            };
            let corners = [
                tr.apply_xy(cx - w / 2.0, cy - h / 2.0),
                tr.apply_xy(cx + w / 2.0, cy - h / 2.0),
                tr.apply_xy(cx + w / 2.0, cy + h / 2.0),
                tr.apply_xy(cx - w / 2.0, cy + h / 2.0),
            ];
            let x_min = corners.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
            let x_max = corners.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
            let y_min = corners.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
            let y_max = corners.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
            return Some((x_min, x_max, y_min, y_max));
        } else if it.kind == "circle" {
            let (cx, cy) = match it.fields.get("center") {
                Some(EvalVal::Tuple(t)) if t.len() == 2 => (
                    t[0].as_qty().map(|q| q.value).unwrap_or(0.0),
                    t[1].as_qty().map(|q| q.value).unwrap_or(0.0),
                ),
                _ => (0.0, 0.0),
            };
            let dia = it.fields.get("dia").and_then(EvalVal::as_qty)?.value;
            let (wcx, wcy) = tr.apply_xy(cx, cy);
            let r = dia / 2.0;
            return Some((wcx - r, wcx + r, wcy - r, wcy + r));
        }
    }
    None
}

fn flip_bbox(b: &SetupPocketBBox, flip: &str) -> (f64, f64, f64, f64) {
    if flip == "180deg_about_y" {
        (-b.x_max, -b.x_min, b.y_min, b.y_max)
    } else {
        // Default: 180deg_about_x (y -> -y)
        (b.x_min, b.x_max, -b.y_max, -b.y_min)
    }
}

/// Compute `(local_cut_depth, effective_z_top, effective_z_bottom, total_immersion)` for a
/// milling or hole operation.
///
/// - `local_cut_depth` is the axial depth of the feature itself (checked against `max_depth` and `flute_len`).
/// - `total_immersion` is `(0.0 - effective_z_bottom).max(local_cut_depth)` (checked against `reach`
///   to catch tool-holder collisions when machining or drilling inside recessed pockets where `z_top < 0`).
fn compute_op_depth_and_immersion(
    op: &ExpandedOp,
    default_hole_depth: f64,
) -> (f64, f64, f64, f64) {
    let z_top = q_val(op.fields.get("z_top"), &[Dimension::Length]);
    let z_bot = q_val(op.fields.get("z_bottom"), &[Dimension::Length]);
    let depth_f = q_val(op.fields.get("depth"), &[Dimension::Length]);
    let is_hole_op = matches!(
        op.kind.as_str(),
        "spot_drill" | "center_drill" | "drill" | "countersink" | "ream" | "bore" | "tap"
    );

    if op.kind == "face_mill" {
        let from_z = q_val(op.fields.get("from_z"), &[Dimension::Length]).unwrap_or(0.0) + op.transform.dz;
        let to_z = q_val(op.fields.get("to_z"), &[Dimension::Length]).unwrap_or(0.0) + op.transform.dz;
        let cut_depth = (from_z - to_z).max(0.0);
        let immersion = (0.0 - to_z).max(cut_depth);
        return (cut_depth, from_z, to_z, immersion);
    }

    let cut_depth = match (z_top, z_bot) {
        (Some(zt), Some(zb)) => (zt - zb).max(0.0),
        (None, Some(zb)) => (0.0 - zb).max(0.0),
        _ => match depth_f {
            Some(d) => d.max(0.0),
            None if is_hole_op => default_hole_depth,
            None => 0.0,
        },
    };
    let eff_z_top = z_top.unwrap_or(0.0) + op.transform.dz;
    let eff_z_bot = match z_bot {
        Some(zb) => zb + op.transform.dz,
        None => eff_z_top - cut_depth,
    };
    let total_immersion = (0.0 - eff_z_bot).max(cut_depth);
    (cut_depth, eff_z_top, eff_z_bot, total_immersion)
}

fn validate_mill3(prog: &ExpandedProgram, report: &mut ValidationReport) {
    let mut published_datums: HashMap<String, DatumFeatureInfo> = HashMap::new();
    let mut setup_pockets: HashMap<usize, Vec<SetupPocketBBox>> = HashMap::new();
    let mut setup_outers: HashMap<usize, SetupOuterSummary> = HashMap::new();
    let stock_dims = stock_xyz_opt(&prog.stock);

    for setup in &prog.setups {
        let s_title = setup.title.as_str();
        if setup.datum.is_empty() {
            report.add_error(
                "CNC-M11",
                "mill_datum_required",
                "3-Axis milling setup must declare a 'datum' block (x_zero, y_zero, z_zero).",
                Some(setup.span),
                Some(s_title),
                None,
                None,
            );
        }
        check_xy_datum(setup, &prog.stock, report);

        // Rule M10: Check setup.datum.xy_from_datum references an earlier setup's published datum_tag
        if let Some(dtag) = setup.datum.get("xy_from_datum").and_then(EvalVal::as_str) {
            if !published_datums.contains_key(dtag) {
                report.add_error(
                    "CNC-M10",
                    "missing_datum_reference",
                    format!(
                        "Setup datum references xy_from_datum '{dtag}', which was not published by any earlier setup via 'datum_tag'."
                    ),
                    Some(setup.span),
                    Some(s_title),
                    None,
                    Some("Add datum_tag: \"...\" on the machined feature in an earlier setup."),
                );
            }
        }

        let from_setup_idx = setup
            .workholding
            .get("from_setup")
            .and_then(EvalVal::as_qty)
            .map(|q| q.value.round() as usize)
            .or_else(|| {
                if setup.orientation == "-Z" && setup.index > 1 {
                    Some(setup.index - 1)
                } else {
                    None
                }
            });
        let flip_mode = setup
            .workholding
            .get("flip")
            .and_then(EvalVal::as_str)
            .unwrap_or("180deg_about_x");
        let wh_type = setup
            .workholding
            .get("type")
            .and_then(EvalVal::as_str)
            .unwrap_or("");
        let part_thickness = q_val(setup.datum.get("part_thickness"), &[Dimension::Length])
            .or_else(|| {
                q_val(setup.workholding.get("parallels_top_z"), &[Dimension::Length])
                    .filter(|&z| z < 0.0)
                    .map(f64::abs)
            });

        let prev_outer = from_setup_idx.and_then(|i| setup_outers.get(&i));
        let remaining_billet_h = match (stock_dims, prev_outer) {
            (Some((_, _, sz)), Some(po)) => Some((sz - po.removed_top_alw).max(0.0)),
            (Some((_, _, sz)), None) => Some(sz),
            _ => None,
        };
        let has_overhang_tab = if wh_type == "vise" {
            match (stock_dims, prev_outer, remaining_billet_h) {
                (Some((sx, sy, _)), Some(po), Some(rem_h)) => {
                    (sx > po.w + 0.5 || sy > po.h + 0.5) && po.depth_mm < rem_h - 0.1
                }
                _ => false,
            }
        } else {
            false
        };

        let retract_z = q_val(setup.safety.get("retract_z"), &[Dimension::Length]);
        if retract_z.map_or(true, |r| r <= 0.0) {
            report.add_error(
                "CNC-M07",
                "mill_retract_z",
                "3-Axis milling setup must declare a positive 'retract_z' in safety.",
                Some(setup.span),
                Some(s_title),
                None,
                None,
            );
        }

        let mut active_clamps = extract_clamps(&setup.workholding);
        if let Some(rz) = retract_z {
            for (cname, czone) in &active_clamps {
                if rz <= czone.z_top() {
                    report.add_error(
                        "CNC-M07",
                        "mill_retract_below_clamp",
                        format!("retract_z ({rz}mm) is at or below clamp '{cname}' top (Z={}mm).", czone.z_top()),
                        Some(setup.span),
                        Some(s_title),
                        None,
                        None,
                    );
                }
            }
        }

        let jaw_top_z = q_val(setup.workholding.get("jaw_top_z"), &[Dimension::Length]);
        let parallels_top_z = q_val(setup.workholding.get("parallels_top_z"), &[Dimension::Length]);
        // (round(x*100), round(y*100)) -> (dia_mm, depth_mm)
        let mut drilled_holes: HashMap<(i64, i64), (f64, f64)> = HashMap::new();
        let mut seen_cutting_op = false;
        let mut seen_precision_op = false;
        let mut decked_to_zero = false;
        let mut rotation_none_axisymmetric = false;
        let mut cur_setup_datums: HashMap<String, DatumFeatureInfo> = HashMap::new();
        let mut cur_setup_pockets: Vec<SetupPocketBBox> = Vec::new();
        let mut cur_outer_info: Option<(f64, f64, f64)> = None;
        let mut cur_removed_top_alw = 0.0f64;

        for step in &setup.steps {
            let st_title = step.title.as_str();
            for op in &step.ops {
                if !MILL3_OPS.contains(&op.kind.as_str()) {
                    report.add_error(
                        "CNC-U09",
                        "flavor_operation_mismatch",
                        format!("Operation '{}' is not valid in 'mill_3axis' flavor.", op.kind),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                    continue;
                }

                if op.kind == "clamp_swap" {
                    if let Some(EvalVal::List(names)) = op.fields.get("release_clamps") {
                        for n in names {
                            if let Some(s) = n.as_str() {
                                active_clamps.remove(s);
                            }
                        }
                    } else {
                        active_clamps.clear();
                    }
                    continue;
                }

                if op.kind == "dwell" {
                    continue;
                }

                if op.kind == "reclamp" {
                    let action = op.fields.get("action").and_then(EvalVal::as_str).unwrap_or("");
                    if let Some(EvalVal::List(names)) = op.fields.get("release").or_else(|| op.fields.get("release_clamps")) {
                        for n in names {
                            if let Some(s) = n.as_str() {
                                active_clamps.remove(s);
                            }
                        }
                    } else if action == "clamp_swap" {
                        active_clamps.clear();
                    }
                    if let Some(EvalVal::List(seats)) = op.fields.get("seats") {
                        for sv in seats {
                            let mut refs = Vec::new();
                            collect_datum_refs_from_val(Some(sv), &mut refs);
                            for tag in refs {
                                if !published_datums.contains_key(&tag) {
                                    report.add_error(
                                        "CNC-M10",
                                        "missing_datum_reference",
                                        format!(
                                            "reclamp seat references feature '{tag}', which was not published by any earlier setup."
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Add datum_tag or datum_tags on the Op 1 feature."),
                                    );
                                }
                            }
                        }
                    }
                    if action == "reseat_on_finished_walls" && has_overhang_tab && !decked_to_zero {
                        report.add_error(
                            "CNC-M13",
                            "datum_not_accessible_or_overhang",
                            "Cannot run 'reclamp(action: reseat_on_finished_walls)' before decking off the overhanging raw carrier tab in a hard vise.",
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Add a 'face_mill' step to deck the carrier tab to Z0 before re-seating on Op 1 finished walls."),
                        );
                    }
                    continue;
                }

                if op.kind == "locate_datum" {
                    if seen_precision_op {
                        report.add_error(
                            "CNC-M12",
                            "datum_pickup_order_or_probe",
                            "Operation 'locate_datum' must appear before precision cutting operations (only pre-decking 'face_mill' and 'reclamp' may precede it).",
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Move 'locate_datum' before pockets, profiles, holes, or edge breaks."),
                        );
                    }
                    if let Some(pt_name) = op.fields.get("probe_tool").and_then(EvalVal::as_str) {
                        if !pt_name.is_empty() {
                            match prog.tools.get(pt_name) {
                                None => {
                                    report.add_error(
                                        "CNC-M12",
                                        "datum_pickup_order_or_probe",
                                        format!("locate_datum probe_tool '{pt_name}' is not declared in 'tools'."),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Declare a tool with `type: touch_probe` in the tools block."),
                                    );
                                }
                                Some(pt_fields) => {
                                    let ttype = pt_fields.get("type").and_then(EvalVal::as_str).unwrap_or("");
                                    if ttype != "touch_probe" {
                                        report.add_error(
                                            "CNC-M12",
                                            "datum_pickup_order_or_probe",
                                            format!(
                                                "locate_datum probe_tool '{pt_name}' has type '{ttype}', expected 'touch_probe'."
                                            ),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            Some("Assign a tool declared with `type: touch_probe`."),
                                        );
                                    }
                                }
                            }
                        }
                    }

                    let mut datum_refs = Vec::new();
                    collect_datum_refs_from_val(op.fields.get("xy"), &mut datum_refs);
                    collect_datum_refs_from_val(op.fields.get("rotation"), &mut datum_refs);
                    collect_datum_refs_from_val(op.fields.get("z"), &mut datum_refs);
                    collect_datum_refs_from_val(op.fields.get("seed"), &mut datum_refs);
                    for tag in &datum_refs {
                        if !published_datums.contains_key(tag) {
                            report.add_error(
                                "CNC-M10",
                                "missing_datum_reference",
                                format!(
                                    "locate_datum references datum '{tag}', which was not published by any earlier setup."
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Add datum_tag or datum_tags on the reference feature in an earlier setup."),
                            );
                        }
                    }

                    let xy_call = call_name_and_kwargs(op.fields.get("xy"));
                    let rot_call = call_name_and_kwargs(op.fields.get("rotation"));

                    // Rule M13: overhanging carrier tab blocks fixed_jaw / corner / vise_stop before decking,
                    // and buried bore(s) block bore / two_holes / two_bores pickup before decking.
                    if has_overhang_tab && !decked_to_zero {
                        let xy_uses_wall = xy_call.is_some_and(|(n, _)| matches!(n, "corner" | "vise_stop"));
                        let rot_uses_jaw = rot_call.is_some_and(|(n, _)| n == "fixed_jaw");
                        if xy_uses_wall || rot_uses_jaw {
                            report.add_error(
                                "CNC-M13",
                                "datum_not_accessible_or_overhang",
                                "Cannot locate datum against Op 1 finished walls (fixed_jaw/corner/vise_stop) while the wider raw carrier tab is still un-decked in a hard vise.",
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Deck off the carrier tab with 'face_mill' and 'reclamp(action: reseat_on_finished_walls)' first, or use stepped soft_jaws."),
                            );
                        }
                    }
                    if !decked_to_zero {
                        let mut bore_tags_to_check: Vec<String> = Vec::new();
                        if let Some((xname, Some(kw))) = xy_call {
                            if xname == "bore" {
                                if let Some(t) = kw.get("datum").and_then(EvalVal::as_str) {
                                    bore_tags_to_check.push(t.to_string());
                                }
                            } else if xname == "two_holes" {
                                for k in ["datum_a", "datum_b"] {
                                    if let Some(t) = kw.get(k).and_then(EvalVal::as_str) {
                                        bore_tags_to_check.push(t.to_string());
                                    }
                                }
                            }
                        }
                        if let Some(("two_bores", Some(kw))) = rot_call {
                            for k in ["datum_a", "datum_b"] {
                                if let Some(t) = kw.get(k).and_then(EvalVal::as_str) {
                                    if !bore_tags_to_check.iter().any(|x| x == t) {
                                        bore_tags_to_check.push(t.to_string());
                                    }
                                }
                            }
                        }
                        for tag in &bore_tags_to_check {
                            if let (Some(info), Some(rem_h)) = (published_datums.get(tag), remaining_billet_h) {
                                let bore_depth = (info.z_top - info.z_bottom).abs();
                                let has_top_alw_cap = part_thickness.is_some_and(|pt| rem_h > pt + 0.25);
                                if has_top_alw_cap && bore_depth < rem_h - 0.1 {
                                    report.add_error(
                                        "CNC-M13",
                                        "datum_not_accessible_or_overhang",
                                        format!(
                                            "Datum bore '{tag}' (Op 1 depth {bore_depth:.1}mm) is buried beneath the un-faced Op 2 carrier tab ({rem_h:.1}mm billet height) and cannot be probed or indicated yet."
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Either bore all the way through the billet in Op 1, or deck off the carrier tab before calling locate_datum."),
                                    );
                                }
                            }
                        }
                    }

                    if rot_call.is_some_and(|(n, _)| n == "none_axisymmetric") {
                        rotation_none_axisymmetric = true;
                    }
                    continue;
                }

                if op.kind == "datum_pickup" {
                    if seen_cutting_op {
                        report.add_error(
                            "CNC-M12",
                            "datum_pickup_order_or_probe",
                            "Operation 'datum_pickup' must appear before any cutting operations in the setup.",
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Move the 'datum_pickup' step to the beginning of the setup before facing or milling."),
                        );
                    }
                    if let Some(dtag) = op.fields.get("from_datum").and_then(EvalVal::as_str) {
                        if !published_datums.contains_key(dtag) {
                            report.add_error(
                                "CNC-M10",
                                "missing_datum_reference",
                                format!(
                                    "datum_pickup references from_datum '{dtag}', which was not published by any earlier setup."
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Add datum_tag: \"...\" to the reference feature in an earlier setup."),
                            );
                        }
                    }
                    if let Some(pt_name) = op.fields.get("probe_tool").and_then(EvalVal::as_str) {
                        if !pt_name.is_empty() {
                            match prog.tools.get(pt_name) {
                                None => {
                                    report.add_error(
                                        "CNC-M12",
                                        "datum_pickup_order_or_probe",
                                        format!("datum_pickup probe_tool '{pt_name}' is not declared in 'tools'."),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Declare a tool with `type: touch_probe` in the tools block."),
                                    );
                                }
                                Some(pt_fields) => {
                                    let ttype = pt_fields.get("type").and_then(EvalVal::as_str).unwrap_or("");
                                    if ttype != "touch_probe" {
                                        report.add_error(
                                            "CNC-M12",
                                            "datum_pickup_order_or_probe",
                                            format!(
                                                "datum_pickup probe_tool '{pt_name}' has type '{ttype}', expected 'touch_probe'."
                                            ),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            Some("Assign a tool declared with `type: touch_probe`."),
                                        );
                                    }
                                }
                            }
                        }
                    }
                    continue;
                }

                seen_cutting_op = true;
                if op.kind == "face_mill" {
                    let from_z = q_val(op.fields.get("from_z"), &[Dimension::Length]).unwrap_or(0.0);
                    let to_z = q_val(op.fields.get("to_z"), &[Dimension::Length]).unwrap_or(0.0);
                    if to_z <= 0.05 {
                        decked_to_zero = true;
                    }
                    cur_removed_top_alw = cur_removed_top_alw.max((from_z - to_z).max(0.0));
                } else {
                    seen_precision_op = true;
                    if rotation_none_axisymmetric && !op_is_axisymmetric_about_origin(op, prog) {
                        report.add_error(
                            "CNC-M14",
                            "rotation_not_locked",
                            format!(
                                "Operation '{}' cuts a non-axisymmetric or off-center feature while locate_datum declared 'rotation: none_axisymmetric' (Z-rotation is unlocked!).",
                                op.kind
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Lock Z-rotation via fixed_jaw(...), edge_two_point(...), two_bores(...), dowel_pins(...), or soft_jaw_pocket(...)."),
                        );
                    }
                }

                let tool_name = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("");
                let Some(tool) = prog.tools.get(tool_name) else {
                    report.add_error(
                        "CNC-U10",
                        "unknown_tool",
                        format!("Tool '{tool_name}' referenced by '{}' is not declared in 'tools'.", op.kind),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                    continue;
                };

                let z_top = q_val(op.fields.get("z_top"), &[Dimension::Length]);
                let z_bot = q_val(op.fields.get("z_bottom"), &[Dimension::Length]);
                let depth_f = q_val(op.fields.get("depth"), &[Dimension::Length]);
                let (mut cut_depth, eff_z_top, mut eff_z_bot, mut total_immersion) =
                    compute_op_depth_and_immersion(op, 10.0);
                if matches!(op.kind.as_str(), "sampled_surface" | "raw_toolpath") {
                    if let Some(op_rz) = q_val(op.fields.get("retract_z"), &[Dimension::Length]) {
                        for (cname, czone) in &active_clamps {
                            if op_rz <= czone.z_top() {
                                report.add_error(
                                    "CNC-M07",
                                    "mill_retract_below_clamp",
                                    format!("{} retract_z ({op_rz}mm) is at or below clamp '{cname}' top (Z={}mm).", op.kind, czone.z_top()),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    None,
                                );
                            }
                        }
                    }
                    if let Some((min_z, max_z, pts)) = inspect_raw_moves(op) {
                        if cut_depth <= 0.0 {
                            cut_depth = (max_z.min(0.0) - min_z).max(-min_z).max(0.0);
                        }
                        eff_z_bot = min_z;
                        total_immersion = (0.0 - min_z).max(cut_depth);
                        for (mx, my, mz) in pts {
                            for (cname, czone) in &active_clamps {
                                if mz < czone.z_top() - 0.05 && czone.contains_xy(mx, my) {
                                    report.add_error(
                                        "CNC-M06",
                                        "mill_clamp_collision",
                                        format!("{} move at ({mx:.1}mm, {my:.1}mm, {mz:.1}mm) collides with active clamp '{cname}'.", op.kind),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Insert a 'clamp_swap' step or clear clamp keep-out before this 3D toolpath."),
                                    );
                                    break;
                                }
                            }
                        }
                    }
                }

                // Track Op 1 outer_profile envelope for CNC-M13 carrier-tab overhang detection
                if op.kind == "profile_outside" {
                    if let Some(cname) = op.fields.get("contour").and_then(EvalVal::as_str) {
                        if let Some(cont) = prog.contours.get(cname) {
                            if let Some((x0, x1, y0, y1)) = contour_xy_bbox(cont, &op.transform) {
                                let w = (x1 - x0).abs();
                                let h = (y1 - y0).abs();
                                let is_larger = cur_outer_info.map_or(true, |(cw, ch, _)| w * h >= cw * ch - 1.0);
                                if is_larger {
                                    let prev_d = cur_outer_info.map(|(_, _, d)| d).unwrap_or(0.0);
                                    cur_outer_info = Some((w, h, prev_d.max(cut_depth)));
                                }
                            }
                        }
                    }
                }

                // Track published cross-setup datum_tag / datum_tags features
                let mut pub_tags: Vec<String> = Vec::new();
                if let Some(dtag) = op.fields.get("datum_tag").and_then(EvalVal::as_str) {
                    if !dtag.is_empty() {
                        pub_tags.push(dtag.to_string());
                    }
                }
                if let Some(EvalVal::List(tags)) = op.fields.get("datum_tags") {
                    for tv in tags {
                        if let Some(ts) = tv.as_str() {
                            if !ts.is_empty() {
                                pub_tags.push(ts.to_string());
                            }
                        }
                    }
                }
                if !pub_tags.is_empty() {
                    let (cx, cy, dia_opt) = if let Some(cname) = op
                        .fields
                        .get("boundary")
                        .or_else(|| op.fields.get("contour"))
                        .and_then(EvalVal::as_str)
                    {
                        if let Some(cont) = prog.contours.get(cname) {
                            let bb = contour_xy_bbox(cont, &op.transform);
                            let dia = cont.items.iter().find_map(|it| {
                                if it.kind == "circle" {
                                    it.fields.get("dia").and_then(EvalVal::as_qty).map(|q| q.value)
                                } else {
                                    None
                                }
                            });
                            bb.map(|(x0, x1, y0, y1)| ((x0 + x1) / 2.0, (y0 + y1) / 2.0, dia))
                                .unwrap_or((0.0, 0.0, dia))
                        } else {
                            (0.0, 0.0, None)
                        }
                    } else if let Some(EvalVal::LinePath { start, end }) = op.fields.get("path") {
                        let p1 = op.transform.apply_xy(start.0, start.1);
                        let p2 = op.transform.apply_xy(end.0, end.1);
                        ((p1.0 + p2.0) / 2.0, (p1.1 + p2.1) / 2.0, None)
                    } else {
                        let pts = resolve_op_points(op, prog);
                        let td = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]);
                        pts.first().map(|&(x, y)| (x, y, td)).unwrap_or((0.0, 0.0, td))
                    };
                    let zt = z_top.unwrap_or(0.0);
                    let zb = z_bot.unwrap_or(zt - cut_depth);
                    for dtag in pub_tags {
                        cur_setup_datums.insert(
                            dtag,
                            DatumFeatureInfo {
                                setup_index: setup.index,
                                cx,
                                cy,
                                dia: dia_opt,
                                z_top: zt,
                                z_bottom: zb,
                            },
                        );
                    }
                }

                // Track pockets for cross-setup breakthrough detection (CNC-M11)
                if op.kind == "pocket" {
                    let bname = op.fields.get("boundary").and_then(EvalVal::as_str).unwrap_or("");
                    if let Some(cont) = prog.contours.get(bname) {
                        if let Some((x_min, x_max, y_min, y_max)) = contour_xy_bbox(cont, &op.transform) {
                            let cur_bbox = SetupPocketBBox {
                                name: bname.to_string(),
                                x_min,
                                x_max,
                                y_min,
                                y_max,
                                depth_mm: cut_depth,
                            };
                            if let (Some(src_idx), Some(pt_h)) = (from_setup_idx, part_thickness) {
                                // Only check accidental breakthrough between two blind pockets
                                // (intentional through-bores have depth >= part_thickness).
                                if cut_depth < pt_h - 0.05 {
                                    if let Some(prev_pockets) = setup_pockets.get(&src_idx) {
                                        for prev in prev_pockets {
                                            if prev.depth_mm >= pt_h - 0.05 {
                                                continue;
                                            }
                                            let (px0, px1, py0, py1) = flip_bbox(prev, flip_mode);
                                            let overlaps_xy = x_min < px1 - 1e-3
                                                && x_max > px0 + 1e-3
                                                && y_min < py1 - 1e-3
                                                && y_max > py0 + 1e-3;
                                            if overlaps_xy && (prev.depth_mm + cut_depth) >= pt_h - 0.5 {
                                                report.add_error(
                                                    "CNC-M11",
                                                    "cross_setup_breakthrough",
                                                    format!(
                                                        "Pocket '{bname}' (depth {cut_depth:.2}mm) overlaps flipped Setup {src_idx} pocket '{}' (depth {:.2}mm) on {pt_h:.2}mm plate (combined {:.2}mm leaves < 0.5mm web — breakthrough risk!).",
                                                        prev.name,
                                                        prev.depth_mm,
                                                        prev.depth_mm + cut_depth
                                                    ),
                                                    Some(op.span),
                                                    Some(s_title),
                                                    Some(st_title),
                                                    Some("Reduce pocket depth or separate XY zones to preserve at least 0.5mm floor thickness."),
                                                );
                                            }
                                        }
                                    }
                                }
                            }
                            cur_setup_pockets.push(cur_bbox);
                        }
                    }
                }

                // Check tool max_depth independently of reach (critical for drills/taps/reamers
                // that declare both `reach` and a shorter `max_depth`).
                let max_depth = q_val(tool.get("max_depth"), &[Dimension::Length]);
                if let Some(md) = max_depth {
                    if cut_depth > md + 1e-6 {
                        report.add_error(
                            "CNC-M05",
                            "mill_tool_max_depth",
                            format!(
                                "Operation '{}' depth ({cut_depth:.2}mm) exceeds tool '{tool_name}' max_depth ({md:.2}mm).",
                                op.kind
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Use a deeper-rated hole tool or reduce operation depth."),
                        );
                    }
                }
                // Check total immersion below Z=0 against tool reach (catches recessed pocket holder collisions).
                let reach = q_val(tool.get("reach"), &[Dimension::Length]);
                if let Some(r) = reach {
                    if total_immersion > r + 1e-6 {
                        let msg = if total_immersion > cut_depth + 1e-4 {
                            format!(
                                "Operation '{}' total immersion depth ({total_immersion:.2}mm, cutting from Z={eff_z_top:.2}mm to Z={eff_z_bot:.2}mm) exceeds tool '{tool_name}' reach ({r:.2}mm) — tool holder will interfere with stock top.",
                                op.kind
                            )
                        } else {
                            format!(
                                "Operation '{}' depth ({cut_depth:.2}mm) exceeds tool '{tool_name}' reach ({r:.2}mm).",
                                op.kind
                            )
                        };
                        report.add_error(
                            "CNC-M05",
                            "mill_tool_reach",
                            msg,
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Use a longer-reach tool or reduce cut/immersion depth."),
                        );
                    }
                }
                let flute_len = q_val(tool.get("flute_len"), &[Dimension::Length]);
                if let Some(fl) = flute_len {
                    if matches!(op.kind.as_str(), "pocket" | "rest_pocket" | "profile_outside" | "profile_inside" | "slot")
                        && cut_depth > fl + 1e-6
                    {
                        report.add_error(
                            "CNC-M05",
                            "mill_flute_length",
                            format!("Operation '{}' full wall depth ({cut_depth}mm) exceeds '{tool_name}' flute_len ({fl}mm).", op.kind),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Use a longer-flute cutter or split into stepped clearance passes."),
                        );
                    }
                }

                if op.kind == "profile_outside" {
                    if let (Some(jtz), Some(zb)) = (jaw_top_z, z_bot) {
                        if zb <= jtz + 0.5 {
                            report.add_error(
                                "CNC-M06",
                                "mill_vise_jaw_collision",
                                format!("Outer profile cuts to Z={zb}mm, colliding with vise jaw top at Z={jtz}mm."),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                None,
                            );
                        }
                    }
                }

                if op.kind == "face_mill" {
                    let so = q_val(op.fields.get("step_over"), &[Dimension::Percent]);
                    let max_so = q_val(tool.get("max_step_over"), &[Dimension::Percent]).unwrap_or(80.0);
                    if let Some(s) = so {
                        if s > max_so + 1e-6 {
                            report.add_error(
                                "CNC-M09",
                                "mill_face_step_over",
                                format!("Face mill step_over ({s}%) exceeds cutter maximum ({max_so}%)."),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                None,
                            );
                        }
                    }
                }

                if matches!(op.kind.as_str(), "pocket" | "slot" | "level_rough") {
                    let cc = tool.get("center_cutting").and_then(EvalVal::as_bool).unwrap_or(true);
                    let entry_kind = match op.fields.get("entry") {
                        Some(EvalVal::Call { name, .. }) => name.as_str(),
                        Some(v) => v.as_str().unwrap_or("plunge"),
                        None => "plunge",
                    };
                    if !cc && entry_kind == "plunge" {
                        report.add_error(
                            "CNC-M01",
                            "mill_non_center_plunge",
                            format!("Tool '{tool_name}' is not center-cutting and cannot plunge vertically in '{}'.", op.kind),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Specify entry: helix(...), ramp(...), or pre_drill."),
                        );
                    }
                }

                if op.kind == "pocket" {
                    let bname = op.fields.get("boundary").and_then(EvalVal::as_str).unwrap_or("");
                    if let (Some(cont), Some(tdia)) = (
                        prog.contours.get(bname),
                        q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]),
                    ) {
                        if let Some(min_span) = contour_min_span_mm(cont) {
                            if tdia >= min_span - 1e-6 {
                                report.add_error(
                                    "CNC-M10",
                                    "mill_pocket_tool_fit",
                                    format!("Cutter '{tool_name}' (Ø{tdia}mm) does not fit inside pocket '{bname}' (min width {min_span}mm)."),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    None,
                                );
                            }
                        }
                    }
                }

                if matches!(op.kind.as_str(), "spot_drill" | "drill" | "countersink" | "ream" | "bore" | "tap") {
                    let pts = resolve_op_points(op, prog);
                    for (px, py) in &pts {
                        for (cname, czone) in &active_clamps {
                            if czone.contains_xy(*px, *py) {
                                report.add_error(
                                    "CNC-M06",
                                    "mill_clamp_collision",
                                    format!("Operation '{}' at ({px}mm, {py}mm) collides with active clamp '{cname}'.", op.kind),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Insert a 'clamp_swap' step to move the clamp before cutting this zone."),
                                );
                            }
                        }
                    }

                    if op.kind == "drill" {
                        let tdia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(0.0);
                        let htop = z_top.unwrap_or(0.0);
                        let hdep = depth_f.unwrap_or(0.0);
                        if let Some(ptz) = parallels_top_z {
                            if htop - hdep < ptz {
                                report.add_warning(
                                    "CNC-M04",
                                    "mill_through_hole_clearance",
                                    format!("Drill reaches Z={}mm (below parallels Z={ptz}mm); confirm parallels clear hole exits.", htop - hdep),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    None,
                                );
                            }
                        }
                        for (px, py) in pts {
                            let key = ((px * 100.0).round() as i64, (py * 100.0).round() as i64);
                            drilled_holes
                                .entry(key)
                                .and_modify(|e| {
                                    if tdia >= e.0 {
                                        *e = (tdia, hdep);
                                    }
                                })
                                .or_insert((tdia, hdep));
                        }
                    } else if matches!(op.kind.as_str(), "tap" | "ream" | "bore") {
                        for (px, py) in pts {
                            let key = ((px * 100.0).round() as i64, (py * 100.0).round() as i64);
                            let Some(&(pilot_dia, pilot_depth)) = drilled_holes.get(&key) else {
                                report.add_error(
                                    "CNC-M02",
                                    "mill_hole_sequence",
                                    format!("'{}' at ({px}mm, {py}mm) has no prior drilled pilot hole in this setup.", op.kind),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Drill the pilot hole before tapping, reaming, or boring."),
                                );
                                continue;
                            };
                            if op.kind == "tap" {
                                let spec = tool.get("spec").and_then(EvalVal::as_str).unwrap_or("");
                                if let Some((_, p_min, p_max)) = iso_metric_minor_band(spec) {
                                    if pilot_dia < p_min || pilot_dia > p_max {
                                        report.add_error(
                                            "CNC-M02",
                                            "mill_tap_pilot_band",
                                            format!("Tap '{spec}' at ({px}mm, {py}mm) has pilot Ø{pilot_dia}mm outside ISO minor-diameter band ({p_min:.2}..{p_max:.2}mm)."),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            None,
                                        );
                                    }
                                }
                                let tap_depth = depth_f.unwrap_or(0.0);
                                let pitch = parse_iso_metric(spec).map(|(_, p)| p).unwrap_or(1.0);
                                let lead = tool.get("lead_threads").and_then(EvalVal::as_qty).map(|q| q.value).unwrap_or(2.5);
                                let req_hole = tap_depth + (lead + 1.0) * pitch;
                                let is_through = op.fields.get("through").and_then(EvalVal::as_bool).unwrap_or(false);
                                if !is_through && pilot_depth + 1e-6 < req_hole {
                                    report.add_error(
                                        "CNC-M03",
                                        "mill_blind_tap_clearance",
                                        format!("Blind tap '{spec}' depth ({tap_depth}mm) + lead/tip clearance needs hole depth >= {req_hole:.2}mm, but drilled hole is {pilot_depth}mm."),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        None,
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }
        for (k, v) in cur_setup_datums {
            published_datums.insert(k, v);
        }
        setup_pockets.insert(setup.index, cur_setup_pockets);
        if let Some((w, h, depth_mm)) = cur_outer_info {
            setup_outers.insert(
                setup.index,
                SetupOuterSummary {
                    w,
                    h,
                    depth_mm,
                    removed_top_alw: cur_removed_top_alw,
                },
            );
        } else if let Some((sx, sy, sz)) = stock_dims {
            setup_outers.insert(
                setup.index,
                SetupOuterSummary {
                    w: sx,
                    h: sy,
                    depth_mm: sz,
                    removed_top_alw: cur_removed_top_alw,
                },
            );
        }
    }
}

pub fn od_dia_at_z(prof: Option<&EvaluatedProfile>, z_mm: Option<f64>, fallback: f64) -> f64 {
    let (Some(p), Some(z)) = (prof, z_mm) else {
        return fallback;
    };
    let mut best: Option<f64> = None;
    for pair in p.segments.windows(2) {
        let (prev, curr) = (&pair[0], &pair[1]);
        let z_hi = prev.z_mm.max(curr.z_mm);
        let z_lo = prev.z_mm.min(curr.z_mm);
        if z >= z_lo - 1e-6 && z <= z_hi + 1e-6 {
            let d = if (prev.z_mm - curr.z_mm).abs() > 1e-6 {
                let t = ((z - prev.z_mm) / (curr.z_mm - prev.z_mm)).clamp(0.0, 1.0);
                prev.dia_mm + t * (curr.dia_mm - prev.dia_mm)
            } else {
                prev.dia_mm.max(curr.dia_mm)
            };
            best = Some(best.map_or(d, |b| b.max(d)));
        }
    }
    best.unwrap_or(fallback)
}

fn q_val(v: Option<&EvalVal>, allowed: &[Dimension]) -> Option<f64> {
    v.and_then(EvalVal::as_qty)
        .filter(|q| allowed.contains(&q.dimension))
        .map(|q| q.value)
}

fn inspect_raw_moves(op: &ExpandedOp) -> Option<(f64, f64, Vec<(f64, f64, f64)>)> {
    let EvalVal::List(items) = op.fields.get("moves")? else {
        return None;
    };
    let mut min_z = f64::INFINITY;
    let mut max_z = f64::NEG_INFINITY;
    let mut cur_x = 0.0f64;
    let mut cur_y = 0.0f64;
    let mut cur_z = 25.0f64;
    let mut pts = Vec::new();
    for item in items {
        let EvalVal::Call { name, args, kwargs } = item else {
            continue;
        };
        if !matches!(name.as_str(), "rapid" | "line" | "linear" | "cut" | "arc_cw" | "arc_ccw") {
            continue;
        }
        if let Some(x) = kwargs.get("x").or_else(|| args.first()).and_then(EvalVal::as_qty) {
            cur_x = x.value;
        }
        if let Some(y) = kwargs.get("y").or_else(|| args.get(1)).and_then(EvalVal::as_qty) {
            cur_y = y.value;
        }
        if let Some(z) = kwargs.get("z").or_else(|| args.get(2)).and_then(EvalVal::as_qty) {
            cur_z = z.value + op.transform.dz;
            if name != "rapid" {
                min_z = min_z.min(cur_z);
                max_z = max_z.max(cur_z);
            }
        }
        let (wx, wy) = op.transform.apply_xy(cur_x, cur_y);
        pts.push((wx, wy, cur_z));
    }
    if min_z.is_finite() {
        Some((min_z, max_z, pts))
    } else {
        Some((0.0, 0.0, pts))
    }
}

fn extract_clamps(wh: &HashMap<String, EvalVal>) -> HashMap<String, ClampZone> {
    let mut out = HashMap::new();
    if let Some(EvalVal::List(items)) = wh.get("keep_out") {
        for (idx, it) in items.iter().enumerate() {
            if let EvalVal::Call { name, kwargs, .. } = it {
                if name == "clamp" || name == "polygon_clamp" {
                    let cname = kwargs
                        .get("name")
                        .and_then(EvalVal::as_str)
                        .map(str::to_owned)
                        .unwrap_or_else(|| format!("clamp_{}", idx + 1));
                    let zt = q_val(kwargs.get("z_top"), &[Dimension::Length]);
                    if let Some(poly_val) = kwargs.get("polygon").or_else(|| kwargs.get("points")) {
                        let verts = parse_eval_vertices(Some(poly_val), kwargs.get("bulges"));
                        let pts = tessellate_loop(&verts, DEFAULT_ARC_SEGS);
                        if let (true, Some(z_top)) = (pts.len() >= 3, zt) {
                            out.insert(cname, ClampZone::Polygon { pts, z_top });
                            continue;
                        }
                    }
                    let center = match kwargs.get("center") {
                        Some(EvalVal::Tuple(t)) if t.len() == 2 => {
                            match (t[0].as_qty(), t[1].as_qty()) {
                                (Some(x), Some(y)) => Some((x.value, y.value)),
                                _ => None,
                            }
                        }
                        _ => None,
                    };
                    let size = match kwargs.get("size") {
                        Some(EvalVal::Tuple(t)) if t.len() == 2 => {
                            match (t[0].as_qty(), t[1].as_qty()) {
                                (Some(x), Some(y)) => Some((x.value, y.value)),
                                _ => None,
                            }
                        }
                        _ => None,
                    };
                    if let (Some((cx, cy)), Some((sx, sy)), Some(z_top)) = (center, size, zt) {
                        out.insert(
                            cname,
                            ClampZone::Box {
                                x_min: cx - sx / 2.0,
                                x_max: cx + sx / 2.0,
                                y_min: cy - sy / 2.0,
                                y_max: cy + sy / 2.0,
                                z_top,
                            },
                        );
                    }
                }
            }
        }
    }
    out
}

fn contour_min_span_mm(cont: &EvaluatedContour) -> Option<f64> {
    for it in &cont.items {
        if it.kind == "rect" {
            if let Some(EvalVal::Tuple(sz)) = it.fields.get("size") {
                if sz.len() == 2 {
                    let w = sz[0].as_qty()?.value;
                    let h = sz[1].as_qty()?.value;
                    return Some(w.min(h));
                }
            }
        } else if it.kind == "circle" {
            return it.fields.get("dia").and_then(EvalVal::as_qty).map(|q| q.value);
        }
    }
    let poly = contour_to_polygon(cont)?;
    polygon_min_span(&poly)
}

pub fn resolve_op_points(op: &ExpandedOp, prog: &ExpandedProgram) -> Vec<(f64, f64)> {
    let mut raw = Vec::new();
    match op.fields.get("at") {
        Some(EvalVal::Ident(name)) | Some(EvalVal::Str(name)) => {
            if let Some(pts) = prog.points.get(name) {
                raw.extend_from_slice(pts);
            }
        }
        Some(EvalVal::List(items)) => {
            for it in items {
                if let EvalVal::Tuple(t) = it {
                    if t.len() == 2 {
                        if let (Some(x), Some(y)) = (t[0].as_qty(), t[1].as_qty()) {
                            raw.push((x.value, y.value));
                        }
                    }
                }
            }
        }
        Some(EvalVal::Tuple(t)) if t.len() == 2 => {
            if let (Some(x), Some(y)) = (t[0].as_qty(), t[1].as_qty()) {
                raw.push((x.value, y.value));
            }
        }
        _ => {}
    }
    raw.into_iter().map(|(x, y)| op.transform.apply_xy(x, y)).collect()
}

fn eval_range_deg(v: Option<&EvalVal>) -> Option<(f64, f64)> {
    if let Some(EvalVal::Range(a, b)) = v {
        let lo = a.as_qty()?.value;
        let hi = b.as_qty()?.value;
        return Some((lo.min(hi), lo.max(hi)));
    }
    None
}

fn validate_stock_forms(prog: &ExpandedProgram, report: &mut ValidationReport) {
    let form = prog.stock.get("form").and_then(EvalVal::as_str).unwrap_or("");
    match form {
        "tube" => {
            let od = q_val(prog.stock.get("od"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(0.0);
            let id = q_val(prog.stock.get("id"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(-1.0);
            let len = q_val(prog.stock.get("length"), &[Dimension::Length])
                .or_else(|| q_val(prog.stock.get("height"), &[Dimension::Length]))
                .unwrap_or(0.0);
            if od <= 0.0 || id < 0.0 || id >= od {
                report.add_error(
                    "CNC-5X04",
                    "invalid_tube_stock",
                    format!("Tube stock requires 0 <= id < od (got id={id:.2}mm, od={od:.2}mm)."),
                    None,
                    None,
                    None,
                    Some("Set `id` strictly smaller than `od` (e.g., `od: 90mm, id: 50mm`)."),
                );
            }
            if len <= 0.0 {
                report.add_error(
                    "CNC-5X04",
                    "invalid_tube_stock",
                    "Tube stock requires a positive `length` (or `height`).",
                    None,
                    None,
                    None,
                    None,
                );
            }
        }
        "cylinder" => {
            let dia = q_val(prog.stock.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(0.0);
            let h = q_val(prog.stock.get("height"), &[Dimension::Length])
                .or_else(|| q_val(prog.stock.get("length"), &[Dimension::Length]))
                .unwrap_or(0.0);
            if dia <= 0.0 || h <= 0.0 {
                report.add_error(
                    "CNC-5X04",
                    "invalid_cylinder_stock",
                    format!("Cylinder stock requires positive `dia` and `height`/`length` (got dia={dia:.2}mm, height={h:.2}mm)."),
                    None,
                    None,
                    None,
                    None,
                );
            }
        }
        "dovetail_block" => {
            let sz = if let Some(EvalVal::Tuple(t)) = prog.stock.get("size") {
                if t.len() == 3 { t[2].as_qty().map(|q| q.value).unwrap_or(0.0) } else { 0.0 }
            } else {
                0.0
            };
            let dh = q_val(prog.stock.get("dovetail_height"), &[Dimension::Length]).unwrap_or(0.0);
            if sz <= 0.0 || dh <= 0.0 || dh >= sz {
                report.add_error(
                    "CNC-5X04",
                    "invalid_dovetail_stock",
                    format!("Dovetail block requires 0 < dovetail_height < stock Z size (got dovetail_height={dh:.2}mm, stock_z={sz:.2}mm)."),
                    None,
                    None,
                    None,
                    Some("Make sure `dovetail_height` (grip stub) is strictly less than the total block height."),
                );
            }
        }
        _ => {}
    }
}

fn validate_mill5(prog: &ExpandedProgram, report: &mut ValidationReport) {
    let kin = prog
        .machine
        .get("kinematics")
        .and_then(EvalVal::as_str)
        .unwrap_or("trunnion_ac");
    if !matches!(kin, "trunnion_ac" | "trunnion_bc" | "head_table_bc") {
        report.add_error(
            "CNC-5X01",
            "invalid_kinematics",
            format!("Unknown 5-axis kinematics '{kin}'. Expected 'trunnion_ac', 'trunnion_bc', or 'head_table_bc'."),
            None,
            None,
            None,
            None,
        );
    }

    let a_lim = eval_range_deg(prog.machine.get("a_limits")).unwrap_or((-120.0, 120.0));
    let b_lim = eval_range_deg(prog.machine.get("b_limits")).unwrap_or((-120.0, 120.0));
    let c_lim = eval_range_deg(prog.machine.get("c_limits")).unwrap_or((-360.0, 360.0));
    let clr_sphere = q_val(prog.machine.get("clearance_sphere_rad"), &[Dimension::Length]);
    if let Some(r) = clr_sphere {
        if r <= 0.0 {
            report.add_error(
                "CNC-5X02",
                "invalid_clearance_sphere",
                format!("Machine clearance_sphere_rad must be positive (got {r:.2}mm)."),
                None,
                None,
                None,
                None,
            );
        }
    }

    // Approximate stock bounding radius from stock top-center
    let stock_rad = {
        let form = prog.stock.get("form").and_then(EvalVal::as_str).unwrap_or("block");
        match form {
            "tube" => {
                let od = q_val(prog.stock.get("od"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(80.0);
                let len = q_val(prog.stock.get("length"), &[Dimension::Length])
                    .or_else(|| q_val(prog.stock.get("height"), &[Dimension::Length]))
                    .unwrap_or(60.0);
                (od * 0.5).hypot(len)
            }
            "cylinder" => {
                let dia = q_val(prog.stock.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(80.0);
                let h = q_val(prog.stock.get("height"), &[Dimension::Length])
                    .or_else(|| q_val(prog.stock.get("length"), &[Dimension::Length]))
                    .unwrap_or(60.0);
                (dia * 0.5).hypot(h)
            }
            _ => {
                if let Some(EvalVal::Tuple(t)) = prog.stock.get("size") {
                    if t.len() == 3 {
                        let sx = t[0].as_qty().map(|q| q.value).unwrap_or(100.0);
                        let sy = t[1].as_qty().map(|q| q.value).unwrap_or(100.0);
                        let sz = t[2].as_qty().map(|q| q.value).unwrap_or(50.0);
                        ((sx * 0.5).powi(2) + (sy * 0.5).powi(2) + sz.powi(2)).sqrt()
                    } else {
                        50.0
                    }
                } else {
                    50.0
                }
            }
        }
    };

    for setup in &prog.setups {
        let s_title = setup.title.as_str();
        check_xy_datum(setup, &prog.stock, report);
        let retract_z = q_val(setup.safety.get("retract_z"), &[Dimension::Length]);
        let clearance_z = q_val(setup.safety.get("clearance_z"), &[Dimension::Length]).unwrap_or(2.0);
        if retract_z.map_or(true, |r| r <= 0.0 || r < clearance_z) {
            report.add_error(
                "CNC-5X02",
                "mill5_retract_z",
                "5-Axis milling setup must declare a positive `retract_z` >= `clearance_z` in safety before tilted indexing.",
                Some(setup.span),
                Some(s_title),
                None,
                Some("Set `retract_z: 30mm` (or higher) in `safety { ... }`."),
            );
        }
        let setup_clr = q_val(setup.safety.get("clearance_sphere_rad"), &[Dimension::Length]).or(clr_sphere);
        if let Some(sr) = setup_clr {
            if sr < stock_rad * 0.55 {
                report.add_error(
                    "CNC-5X02",
                    "mill5_clearance_sphere_too_small",
                    format!(
                        "clearance_sphere_rad ({sr:.1}mm) is smaller than safe envelope for stock radius ({stock_rad:.1}mm)."
                    ),
                    Some(setup.span),
                    Some(s_title),
                    None,
                    Some("Increase `clearance_sphere_rad` to clear the part and fixture during 5-axis indexing."),
                );
            }
        }

        // Per-work-plane drilled hole map: (plane_name, rx, ry) -> (dia, depth)
        let mut drilled_holes: HashMap<(String, i64, i64), (f64, f64)> = HashMap::new();

        for step in &setup.steps {
            let st_title = step.title.as_str();
            for op in &step.ops {
                if !MILL5_OPS.contains(&op.kind.as_str()) {
                    report.add_error(
                        "CNC-U09",
                        "flavor_operation_mismatch",
                        format!("Operation '{}' is not valid in 'mill_5axis' flavor.", op.kind),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                    continue;
                }

                // Check work_plane rotary travel limits (CNC-5X01)
                if let Some(wp) = &op.work_plane {
                    if wp.tilt_a_deg < a_lim.0 - 1e-6 || wp.tilt_a_deg > a_lim.1 + 1e-6 {
                        report.add_error(
                            "CNC-5X01",
                            "rotary_limit_exceeded",
                            format!(
                                "Work plane '{}' tilt_a ({:.1}deg) exceeds machine A-axis limits ({:.1}deg..{:.1}deg).",
                                wp.name, wp.tilt_a_deg, a_lim.0, a_lim.1
                            ),
                            Some(wp.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Adjust `tilt_a` or rotate C by 180deg to bring A within machine limits."),
                        );
                    }
                    if wp.tilt_b_deg < b_lim.0 - 1e-6 || wp.tilt_b_deg > b_lim.1 + 1e-6 {
                        report.add_error(
                            "CNC-5X01",
                            "rotary_limit_exceeded",
                            format!(
                                "Work plane '{}' tilt_b ({:.1}deg) exceeds machine B-axis limits ({:.1}deg..{:.1}deg).",
                                wp.name, wp.tilt_b_deg, b_lim.0, b_lim.1
                            ),
                            Some(wp.span),
                            Some(s_title),
                            Some(st_title),
                            None,
                        );
                    }
                    if wp.rotate_c_deg < c_lim.0 - 1e-6 || wp.rotate_c_deg > c_lim.1 + 1e-6 {
                        report.add_error(
                            "CNC-5X01",
                            "rotary_limit_exceeded",
                            format!(
                                "Work plane '{}' rotate_c ({:.1}deg) exceeds machine C-axis limits ({:.1}deg..{:.1}deg).",
                                wp.name, wp.rotate_c_deg, c_lim.0, c_lim.1
                            ),
                            Some(wp.span),
                            Some(s_title),
                            Some(st_title),
                            None,
                        );
                    }
                }

                if matches!(op.kind.as_str(), "clamp_swap" | "datum_pickup" | "reclamp" | "locate_datum") {
                    continue;
                }

                let tool_name = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("");
                let Some(tool) = prog.tools.get(tool_name) else {
                    report.add_error(
                        "CNC-U10",
                        "unknown_tool",
                        format!("Tool '{tool_name}' referenced by '{}' is not declared in 'tools'.", op.kind),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                    continue;
                };

                // CNC-5X05: sampled_5axis simultaneous moves require rtcp: true and valid rotary bounds
                if op.kind == "sampled_5axis" {
                    let rtcp = op.fields.get("rtcp").and_then(EvalVal::as_bool).unwrap_or(false);
                    if !rtcp {
                        report.add_error(
                            "CNC-5X05",
                            "sampled_5axis_requires_rtcp",
                            "Simultaneous `sampled_5axis` operation requires explicit `rtcp: true` (G43.4 / TRAORI).",
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Add `rtcp: true` to the `sampled_5axis` block so TCPC kinematics are active."),
                        );
                    }
                    let mut move_count = 0usize;
                    if let Some(EvalVal::List(moves)) = op.fields.get("moves") {
                        move_count = moves.len();
                        for mv in moves {
                            if let EvalVal::Call { kwargs, .. } = mv {
                                if let Some(a) = q_val(kwargs.get("a"), &[Dimension::Angle, Dimension::Count]) {
                                    if a < a_lim.0 - 1e-6 || a > a_lim.1 + 1e-6 {
                                        report.add_error(
                                            "CNC-5X01",
                                            "rotary_limit_exceeded",
                                            format!("sampled_5axis move A={a:.1}deg exceeds machine a_limits ({:.1}..{:.1}deg).", a_lim.0, a_lim.1),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            None,
                                        );
                                        break;
                                    }
                                }
                                if let Some(b) = q_val(kwargs.get("b"), &[Dimension::Angle, Dimension::Count]) {
                                    if b < b_lim.0 - 1e-6 || b > b_lim.1 + 1e-6 {
                                        report.add_error(
                                            "CNC-5X01",
                                            "rotary_limit_exceeded",
                                            format!("sampled_5axis move B={b:.1}deg exceeds machine b_limits ({:.1}..{:.1}deg).", b_lim.0, b_lim.1),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            None,
                                        );
                                        break;
                                    }
                                }
                                if let Some(c) = q_val(kwargs.get("c"), &[Dimension::Angle, Dimension::Count]) {
                                    if c < c_lim.0 - 1e-6 || c > c_lim.1 + 1e-6 {
                                        report.add_error(
                                            "CNC-5X01",
                                            "rotary_limit_exceeded",
                                            format!("sampled_5axis move C={c:.1}deg exceeds machine c_limits ({:.1}..{:.1}deg).", c_lim.0, c_lim.1),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            None,
                                        );
                                        break;
                                    }
                                }
                            }
                        }
                    }
                    if move_count == 0 {
                        report.add_error(
                            "CNC-5X05",
                            "sampled_5axis_empty",
                            "`sampled_5axis` operation must include a non-empty `moves: [...]` list.",
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            None,
                        );
                    }
                    continue;
                }

                // CNC-5X03: Tool max_depth, reach (incl. recessed pocket immersion), and flute_len checks
                let (cut_depth, eff_z_top, eff_z_bot, total_immersion) =
                    compute_op_depth_and_immersion(op, 10.0);
                if let Some(md) = q_val(tool.get("max_depth"), &[Dimension::Length]) {
                    if cut_depth > md + 1e-6 {
                        report.add_error(
                            "CNC-5X03",
                            "mill5_tool_max_depth",
                            format!(
                                "Operation '{}' depth ({cut_depth:.2}mm) exceeds tool '{tool_name}' max_depth ({md:.2}mm).",
                                op.kind
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Use a deeper-rated hole tool or reduce hole depth."),
                        );
                    }
                }
                if let Some(r) = q_val(tool.get("reach"), &[Dimension::Length]) {
                    if total_immersion > r + 1e-6 {
                        let msg = if total_immersion > cut_depth + 1e-4 {
                            format!(
                                "Operation '{}' total immersion depth ({total_immersion:.2}mm, cutting from Z={eff_z_top:.2}mm to Z={eff_z_bot:.2}mm) exceeds tool '{tool_name}' reach ({r:.2}mm) — tool holder will collide with part.",
                                op.kind
                            )
                        } else {
                            format!(
                                "Operation '{}' cut depth ({cut_depth:.2}mm) exceeds tool '{tool_name}' reach ({r:.2}mm) — tool holder will collide with part.",
                                op.kind
                            )
                        };
                        report.add_error(
                            "CNC-5X03",
                            "holder_reach_exceeded",
                            msg,
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Use a longer-reach tool or reduce cut/immersion depth."),
                        );
                    }
                }
                if let Some(fl) = q_val(tool.get("flute_len"), &[Dimension::Length]) {
                    if matches!(op.kind.as_str(), "pocket" | "rest_pocket" | "profile_outside" | "profile_inside" | "slot")
                        && cut_depth > fl + 1e-6
                    {
                        report.add_error(
                            "CNC-5X03",
                            "mill5_flute_length",
                            format!(
                                "Operation '{}' full wall depth ({cut_depth:.2}mm) exceeds '{tool_name}' flute_len ({fl:.2}mm).",
                                op.kind
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Use a longer-flute cutter or split into stepped clearance passes."),
                        );
                    }
                }

                // Per-plane center-cutting and drill-before-tap checks
                let wp_key = op.work_plane.as_ref().map(|w| w.name.clone()).unwrap_or_default();
                if matches!(op.kind.as_str(), "pocket" | "rest_pocket" | "slot") {
                    let cc = tool.get("center_cutting").and_then(EvalVal::as_bool).unwrap_or(true);
                    let entry = op.fields.get("entry").and_then(EvalVal::as_str).unwrap_or("plunge");
                    if !cc && entry == "plunge" {
                        report.add_error(
                            "CNC-M01",
                            "mill_center_cutting",
                            format!("Tool '{tool_name}' is not center-cutting; cannot plunge-enter '{}'.", op.kind),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Set `entry: helix` or `entry: ramp`."),
                        );
                    }
                }
                if op.kind == "drill" {
                    let tdia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(0.0);
                    for (x, y) in resolve_op_points(op, prog) {
                        drilled_holes.insert(
                            (wp_key.clone(), (x * 100.0).round() as i64, (y * 100.0).round() as i64),
                            (tdia, cut_depth),
                        );
                    }
                } else if op.kind == "tap" {
                    let spec = tool.get("spec").and_then(EvalVal::as_str).unwrap_or("");
                    let lead = tool.get("lead_threads").and_then(EvalVal::as_qty).map(|q| q.value).unwrap_or(2.0);
                    let pitch = parse_iso_metric(spec).map(|(_, p)| p).unwrap_or(1.0);
                    for (x, y) in resolve_op_points(op, prog) {
                        let key = (wp_key.clone(), (x * 100.0).round() as i64, (y * 100.0).round() as i64);
                        match drilled_holes.get(&key) {
                            None => report.add_error(
                                "CNC-M02",
                                "mill_tap_requires_pilot",
                                format!("Tap '{tool_name}' at ({x:.2}, {y:.2}) on plane '{wp_key}' has no preceding pilot drill."),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                None,
                            ),
                            Some(&(_ddia, ddepth)) => {
                                let req = cut_depth + lead * pitch;
                                if ddepth + 0.01 < req {
                                    report.add_error(
                                        "CNC-M03",
                                        "mill_tap_blind_clearance",
                                        format!("Tap depth ({cut_depth:.2}mm) + lead ({:.2}mm) exceeds drilled depth ({ddepth:.2}mm).", lead * pitch),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        None,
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


fn validate_millturn(prog: &ExpandedProgram, report: &mut ValidationReport) {
    let kin = prog
        .machine
        .get("kinematics")
        .and_then(EvalVal::as_str)
        .unwrap_or("integrex_mill_turn_bc");
    if kin != "integrex_mill_turn_bc" {
        report.add_error(
            "CNC-MT01",
            "invalid_millturn_kinematics",
            format!("Unsupported mill_turn kinematics '{kin}'. Expected 'integrex_mill_turn_bc'."),
            None,
            None,
            None,
            Some("Set `kinematics: integrex_mill_turn_bc` in the `machine` block."),
        );
    }

    let b_lim = eval_range_deg(prog.machine.get("b_limits")).unwrap_or((-30.0, 210.0));
    let c_lim = eval_range_deg(prog.machine.get("c_limits")).unwrap_or((-360.0, 360.0));
    let machine_sub_spindle = prog
        .machine
        .get("has_sub_spindle")
        .and_then(EvalVal::as_bool)
        .unwrap_or(false);

    let stock_bore = q_val(prog.stock.get("pre_bore"), &[Dimension::Length, Dimension::Diameter])
        .or_else(|| q_val(prog.stock.get("id"), &[Dimension::Length, Dimension::Diameter]))
        .unwrap_or(0.0);

    for setup in &prog.setups {
        let s_title = setup.title.as_str();
        let max_spindle = q_val(setup.safety.get("max_spindle"), &[Dimension::SpindleSpeed]);
        let jaw_face_z = q_val(setup.workholding.get("jaw_face_z"), &[Dimension::Length]);
        let sub_jaw_face_z = q_val(setup.workholding.get("sub_jaw_face_z"), &[Dimension::Length]);
        let jaw_margin = q_val(setup.safety.get("jaw_margin"), &[Dimension::Length]).unwrap_or(2.0);
        let setup_sub_spindle = setup
            .workholding
            .get("sub_spindle")
            .and_then(EvalVal::as_bool)
            .unwrap_or(machine_sub_spindle);

        let mut current_bore_dia = stock_bore;
        let mut transferred_to_sub = false;
        let mut drilled_holes: HashMap<(String, i64, i64), (f64, f64)> = HashMap::new();

        for step in &setup.steps {
            let st_title = step.title.as_str();
            for op in &step.ops {
                if op.kind == "part_transfer" {
                    if !setup_sub_spindle {
                        report.add_error(
                            "CNC-MT05",
                            "millturn_transfer_requires_sub_spindle",
                            "`part_transfer` requires `sub_spindle: true` in `workholding` (or `has_sub_spindle: true` in `machine`).",
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Enable `has_sub_spindle: true` in `machine` and `sub_spindle: true` in `workholding`."),
                        );
                    }
                    let grip = q_val(op.fields.get("sub_grip_len"), &[Dimension::Length]).unwrap_or(0.0);
                    if grip <= 0.0 {
                        report.add_error(
                            "CNC-MT05",
                            "millturn_transfer_invalid_grip",
                            "`part_transfer` requires a positive `sub_grip_len` (e.g. `sub_grip_len: 20mm`).",
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            None,
                        );
                    }
                    if let Some(srpm) = q_val(op.fields.get("sync_rpm"), &[Dimension::SpindleSpeed]) {
                        if srpm <= 0.0 {
                            report.add_error(
                                "CNC-MT05",
                                "millturn_transfer_invalid_sync_rpm",
                                format!("`part_transfer` sync_rpm ({srpm:.0} rpm) must be positive."),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                None,
                            );
                        }
                    }
                    let po_tool = op.fields.get("part_off_tool").and_then(EvalVal::as_str).unwrap_or("");
                    match prog.tools.get(po_tool) {
                        None => {
                            report.add_error(
                                "CNC-MT05",
                                "millturn_transfer_unknown_part_off_tool",
                                format!("`part_transfer` references unknown `part_off_tool` '{po_tool}'."),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Declare a `type: part_off` tool in `tools` and pass its name to `part_off_tool`."),
                            );
                        }
                        Some(tf) => {
                            let tt = tf.get("type").and_then(EvalVal::as_str).unwrap_or("");
                            if tt != "part_off" {
                                report.add_error(
                                    "CNC-MT04",
                                    "millturn_tool_mode_mismatch",
                                    format!("`part_transfer` part_off_tool '{po_tool}' has type '{tt}', expected 'part_off'."),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    None,
                                );
                            }
                        }
                    }
                    if let (Some(az), Some(jfz)) = (
                        q_val(op.fields.get("at_z"), &[Dimension::Length]),
                        jaw_face_z,
                    ) {
                        if az <= jfz + jaw_margin {
                            report.add_error(
                                "CNC-MT03",
                                "millturn_chuck_collision",
                                format!(
                                    "`part_transfer` part-off at Z={az:.2}mm violates main chuck jaw face Z={jfz:.2}mm (+{jaw_margin:.1}mm margin)."
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                None,
                            );
                        }
                    }
                    if let Some(sp) = op.fields.get("speed").and_then(EvalVal::as_qty) {
                        if sp.dimension == Dimension::SurfaceSpeed && max_spindle.map_or(true, |m| m <= 0.0) {
                            report.add_error(
                                "CNC-MT02",
                                "millturn_css_max_rpm",
                                "`part_transfer` uses CSS (`m/min`) without `max_spindle` in `safety`.",
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Add `max_spindle: 3000 rpm` to the setup `safety` block."),
                            );
                        }
                    }
                    transferred_to_sub = true;
                    continue;
                }

                let is_turn_op = MILLTURN_TURN_OPS.contains(&op.kind.as_str());
                let is_mill_op = MILLTURN_MILL_OPS.contains(&op.kind.as_str());
                let is_hole_op = MILLTURN_HOLE_OPS.contains(&op.kind.as_str());
                if !is_turn_op && !is_mill_op && !is_hole_op {
                    report.add_error(
                        "CNC-U09",
                        "flavor_operation_mismatch",
                        format!("Operation '{}' is not valid in 'mill_turn' flavor.", op.kind),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                    continue;
                }

                // CNC-MT01: B/C work_plane rotary limits
                if let Some(wp) = &op.work_plane {
                    if wp.tilt_b_deg < b_lim.0 - 1e-6 || wp.tilt_b_deg > b_lim.1 + 1e-6 {
                        report.add_error(
                            "CNC-MT01",
                            "millturn_rotary_limit_exceeded",
                            format!(
                                "Work plane '{}' tilt_b ({:.1}deg) exceeds INTEGREX B-axis limits ({:.1}deg..{:.1}deg).",
                                wp.name, wp.tilt_b_deg, b_lim.0, b_lim.1
                            ),
                            Some(wp.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Keep B-axis tilt within machine b_limits (e.g. -30deg..210deg)."),
                        );
                    }
                    if wp.rotate_c_deg < c_lim.0 - 1e-6 || wp.rotate_c_deg > c_lim.1 + 1e-6 {
                        report.add_error(
                            "CNC-MT01",
                            "millturn_rotary_limit_exceeded",
                            format!(
                                "Work plane '{}' rotate_c ({:.1}deg) exceeds C-axis limits ({:.1}deg..{:.1}deg).",
                                wp.name, wp.rotate_c_deg, c_lim.0, c_lim.1
                            ),
                            Some(wp.span),
                            Some(s_title),
                            Some(st_title),
                            None,
                        );
                    }
                    if !transferred_to_sub {
                        if let Some(jfz) = jaw_face_z {
                            if wp.origin_mm[2] <= jfz + jaw_margin {
                                report.add_error(
                                    "CNC-MT03",
                                    "millturn_chuck_collision",
                                    format!(
                                        "Work plane '{}' origin Z={:.2}mm violates main chuck jaw face Z={jfz:.2}mm.",
                                        wp.name, wp.origin_mm[2]
                                    ),
                                    Some(wp.span),
                                    Some(s_title),
                                    Some(st_title),
                                    None,
                                );
                            }
                        }
                    } else if let Some(sjfz) = sub_jaw_face_z {
                        if wp.origin_mm[2] >= sjfz - jaw_margin {
                            report.add_error(
                                "CNC-MT03",
                                "millturn_sub_chuck_collision",
                                format!(
                                    "Work plane '{}' origin Z={:.2}mm violates sub-spindle chuck jaw face Z={sjfz:.2}mm.",
                                    wp.name, wp.origin_mm[2]
                                ),
                                Some(wp.span),
                                Some(s_title),
                                Some(st_title),
                                None,
                            );
                        }
                    }
                }

                let tool_name = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("");
                let Some(tool) = prog.tools.get(tool_name) else {
                    report.add_error(
                        "CNC-U10",
                        "unknown_tool",
                        format!("Tool '{tool_name}' referenced by '{}' is not declared in 'tools'.", op.kind),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                    continue;
                };
                let ttype = tool.get("type").and_then(EvalVal::as_str).unwrap_or("");

                // CNC-MT04: Tool-type vs op-mode safety check
                if is_turn_op {
                    if !TURN_TOOL_TYPES.contains(&ttype) {
                        report.add_error(
                            "CNC-MT04",
                            "millturn_tool_mode_mismatch",
                            format!(
                                "Turning operation '{}' cannot use non-turning tool '{tool_name}' (type '{ttype}').",
                                op.kind
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Select a turning insert/boring/grooving/threading/parting tool for turning ops."),
                        );
                    }
                } else if is_mill_op {
                    if !MILL_TOOL_TYPES.contains(&ttype) {
                        report.add_error(
                            "CNC-MT04",
                            "millturn_tool_mode_mismatch",
                            format!(
                                "Milling operation '{}' cannot use turning tool '{tool_name}' (type '{ttype}').",
                                op.kind
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Select a live milling cutter (flat_end_mill, ball_end_mill, chamfer_mill, etc.) for milling ops."),
                        );
                    }
                } else if is_hole_op && !HOLE_TOOL_TYPES.contains(&ttype) {
                    report.add_error(
                        "CNC-MT04",
                        "millturn_tool_mode_mismatch",
                        format!(
                            "Hole operation '{}' cannot use tool '{tool_name}' (type '{ttype}').",
                            op.kind
                        ),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                }

                // CNC-MT02: Turning CSS requires max_spindle; threading requires fixed RPM (G97)
                if let Some(sp) = op.fields.get("speed").and_then(EvalVal::as_qty) {
                    if sp.dimension == Dimension::SurfaceSpeed && max_spindle.map_or(true, |m| m <= 0.0) {
                        report.add_error(
                            "CNC-MT02",
                            "millturn_css_max_rpm",
                            format!(
                                "Operation '{}' uses Constant Surface Speed ({sp}) without `max_spindle` in `safety`.",
                                op.kind
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Add `max_spindle: <N> rpm` to the setup `safety` block."),
                        );
                    }
                    if op.kind == "thread" && sp.dimension == Dimension::SurfaceSpeed {
                        report.add_error(
                            "CNC-MT02",
                            "millturn_thread_requires_rpm",
                            "Threading must use fixed `rpm` (G97), never Constant Surface Speed (`m/min` / G96).",
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Specify `speed: 800 rpm` on the `thread` operation."),
                        );
                    }
                }

                // CNC-MT06: Tool max_depth, reach (incl. recessed immersion), and flute_len checks
                // for all Mill-Turn hole operations (both centerline and live-tool off-center/angled)
                // and live-tool milling operations.
                let is_centerline_hole = is_hole_op
                    && op.work_plane.is_none()
                    && op.fields.get("at").is_none();
                if is_centerline_hole {
                    let eff_depth = q_val(op.fields.get("depth"), &[Dimension::Length])
                        .unwrap_or(20.0)
                        .max(0.0);
                    if let Some(md) = q_val(tool.get("max_depth"), &[Dimension::Length]) {
                        if eff_depth > md + 1e-6 {
                            report.add_error(
                                "CNC-MT06",
                                "millturn_tool_max_depth",
                                format!(
                                    "Centerline '{}' depth ({eff_depth:.2}mm) exceeds tool '{tool_name}' max_depth ({md:.2}mm).",
                                    op.kind
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Use a deeper-rated hole tool or reduce hole depth."),
                            );
                        }
                    }
                    if let Some(r) = q_val(tool.get("reach"), &[Dimension::Length])
                        .or_else(|| q_val(tool.get("max_reach"), &[Dimension::Length]))
                    {
                        if eff_depth > r + 1e-6 {
                            report.add_error(
                                "CNC-MT06",
                                "millturn_tool_reach",
                                format!(
                                    "Centerline '{}' depth ({eff_depth:.2}mm) exceeds tool '{tool_name}' reach ({r:.2}mm).",
                                    op.kind
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Use a longer-reach tool or reduce hole depth."),
                            );
                        }
                    }
                } else if is_mill_op || is_hole_op {
                    let (cut_depth, eff_z_top, eff_z_bot, total_immersion) =
                        compute_op_depth_and_immersion(op, 10.0);
                    if let Some(md) = q_val(tool.get("max_depth"), &[Dimension::Length]) {
                        if cut_depth > md + 1e-6 {
                            report.add_error(
                                "CNC-MT06",
                                "millturn_tool_max_depth",
                                format!(
                                    "Live-tool '{}' depth ({cut_depth:.2}mm) exceeds tool '{tool_name}' max_depth ({md:.2}mm).",
                                    op.kind
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Use a deeper-rated tool or reduce operation depth."),
                            );
                        }
                    }
                    if let Some(r) = q_val(tool.get("reach"), &[Dimension::Length])
                        .or_else(|| q_val(tool.get("max_reach"), &[Dimension::Length]))
                    {
                        if total_immersion > r + 1e-6 {
                            let msg = if total_immersion > cut_depth + 1e-4 {
                                format!(
                                    "Live-tool '{}' total immersion depth ({total_immersion:.2}mm, cutting from Z={eff_z_top:.2}mm to Z={eff_z_bot:.2}mm) exceeds tool '{tool_name}' reach ({r:.2}mm) — tool holder will interfere with workpiece.",
                                    op.kind
                                )
                            } else {
                                format!(
                                    "Live-tool '{}' depth ({cut_depth:.2}mm) exceeds tool '{tool_name}' reach ({r:.2}mm).",
                                    op.kind
                                )
                            };
                            report.add_error(
                                "CNC-MT06",
                                "millturn_tool_reach",
                                msg,
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Use a longer-reach tool or reduce cut/immersion depth."),
                            );
                        }
                    }
                    if let Some(fl) = q_val(tool.get("flute_len"), &[Dimension::Length]) {
                        if matches!(
                            op.kind.as_str(),
                            "pocket" | "rest_pocket" | "profile_outside" | "profile_inside" | "slot"
                        ) && cut_depth > fl + 1e-6
                        {
                            report.add_error(
                                "CNC-MT06",
                                "millturn_flute_length",
                                format!(
                                    "Live-tool '{}' full wall depth ({cut_depth:.2}mm) exceeds '{tool_name}' flute_len ({fl:.2}mm).",
                                    op.kind
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Use a longer-flute cutter or split into stepped clearance passes."),
                            );
                        }
                    }
                }

                // Turning profile & jaw clearance checks
                match op.kind.as_str() {
                    "turn_rough" | "turn_finish" | "bore_rough" | "bore_finish" => {
                        let pname = op.fields.get("profile").and_then(EvalVal::as_str).unwrap_or("");
                        let Some(prof) = prog.profiles.get(pname) else {
                            report.add_error(
                                "CNC-U11",
                                "unknown_profile",
                                format!("Profile '{pname}' is not defined."),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                None,
                            );
                            continue;
                        };
                        if !transferred_to_sub {
                            if let Some(jfz) = jaw_face_z {
                                if let Some(min_z) = prof.segments.iter().map(|s| s.z_mm).reduce(f64::min) {
                                    if min_z <= jfz + jaw_margin {
                                        report.add_error(
                                            "CNC-MT03",
                                            "millturn_chuck_collision",
                                            format!(
                                                "Profile '{pname}' reaches Z={min_z:.2}mm, violating main chuck jaw face Z={jfz:.2}mm (+{jaw_margin:.1}mm margin)."
                                            ),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            None,
                                        );
                                    }
                                }
                            }
                        }
                        if op.kind.starts_with("bore_") {
                            if let Some(mb) = q_val(tool.get("min_bore"), &[Dimension::Length, Dimension::Diameter]) {
                                if current_bore_dia < mb - 1e-6 {
                                    report.add_error(
                                        "CNC-L04",
                                        "lathe_boring_bar_fit",
                                        format!(
                                            "Boring bar '{tool_name}' requires pre-existing bore >= {mb}mm, but current bore is {current_bore_dia}mm."
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Add a prior centerline `drill` step wider than `min_bore` before boring."),
                                    );
                                }
                            }
                            if let Some(mr) = q_val(tool.get("max_reach"), &[Dimension::Length])
                                .or_else(|| q_val(tool.get("reach"), &[Dimension::Length]))
                            {
                                let min_z = prof.segments.iter().map(|s| s.z_mm).reduce(f64::min).unwrap_or(0.0);
                                let max_z = prof.segments.iter().map(|s| s.z_mm).reduce(f64::max).unwrap_or(0.0);
                                let bore_depth = if transferred_to_sub {
                                    (max_z - min_z).abs()
                                } else {
                                    min_z.abs()
                                };
                                if bore_depth > mr + 1e-6 {
                                    report.add_error(
                                        "CNC-L04",
                                        "lathe_boring_bar_reach",
                                        format!(
                                            "Bore depth ({bore_depth:.2}mm) exceeds boring bar '{tool_name}' max_reach ({mr:.2}mm)."
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Use a longer-reach boring bar or reduce bore depth."),
                                    );
                                }
                            }
                            if let Some(max_d) = prof.segments.iter().map(|s| s.dia_mm).reduce(f64::max) {
                                current_bore_dia = current_bore_dia.max(max_d);
                            }
                        }
                    }
                    "groove" => {
                        if !transferred_to_sub {
                            if let (Some(zs), Some(jfz)) = (
                                q_val(op.fields.get("z_start"), &[Dimension::Length]),
                                jaw_face_z,
                            ) {
                                let w = q_val(op.fields.get("width"), &[Dimension::Length]).unwrap_or(3.0);
                                if zs - w <= jfz + jaw_margin {
                                    report.add_error(
                                        "CNC-MT03",
                                        "millturn_chuck_collision",
                                        format!(
                                            "Groove reaching Z={:.2}mm violates main chuck jaw face Z={jfz:.2}mm.",
                                            zs - w
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        None,
                                    );
                                }
                            }
                        }
                    }
                    "thread" => {
                        if !transferred_to_sub {
                            if let (Some(ze), Some(jfz)) = (
                                q_val(op.fields.get("z_end"), &[Dimension::Length]),
                                jaw_face_z,
                            ) {
                                if ze <= jfz + jaw_margin {
                                    report.add_error(
                                        "CNC-MT03",
                                        "millturn_chuck_collision",
                                        format!(
                                            "Thread end Z={ze:.2}mm violates main chuck jaw face Z={jfz:.2}mm."
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        None,
                                    );
                                }
                            }
                        }
                    }
                    "drill" => {
                        let tdia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(0.0);
                        let depth = q_val(op.fields.get("depth"), &[Dimension::Length]).unwrap_or(10.0);
                        if op.work_plane.is_none() && op.fields.get("at").is_none() {
                            current_bore_dia = current_bore_dia.max(tdia);
                        } else {
                            let wp_key = op.work_plane.as_ref().map(|w| w.name.clone()).unwrap_or_default();
                            for (x, y) in resolve_op_points(op, prog) {
                                drilled_holes.insert(
                                    (wp_key.clone(), (x * 100.0).round() as i64, (y * 100.0).round() as i64),
                                    (tdia, depth),
                                );
                            }
                        }
                    }
                    "tap" if op.work_plane.is_some() || op.fields.get("at").is_some() => {
                        let wp_key = op.work_plane.as_ref().map(|w| w.name.clone()).unwrap_or_default();
                        let depth = q_val(op.fields.get("depth"), &[Dimension::Length]).unwrap_or(10.0);
                        let spec = tool.get("spec").and_then(EvalVal::as_str).unwrap_or("");
                        let lead = tool.get("lead_threads").and_then(EvalVal::as_qty).map(|q| q.value).unwrap_or(2.0);
                        let pitch = parse_iso_metric(spec).map(|(_, p)| p).unwrap_or(1.0);
                        for (x, y) in resolve_op_points(op, prog) {
                            let key = (wp_key.clone(), (x * 100.0).round() as i64, (y * 100.0).round() as i64);
                            match drilled_holes.get(&key) {
                                None => report.add_error(
                                    "CNC-M02",
                                    "mill_tap_requires_pilot",
                                    format!("Tap '{tool_name}' at ({x:.2}, {y:.2}) on plane '{wp_key}' has no preceding pilot drill."),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    None,
                                ),
                                Some(&(_ddia, ddepth)) => {
                                    let req = depth + lead * pitch;
                                    if ddepth + 0.01 < req {
                                        report.add_error(
                                            "CNC-M03",
                                            "mill_tap_blind_clearance",
                                            format!("Tap depth ({depth:.2}mm) + lead ({:.2}mm) exceeds drilled depth ({ddepth:.2}mm).", lead * pitch),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            None,
                                        );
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
