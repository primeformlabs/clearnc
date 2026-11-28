//! Compile-time static safety validator for ClearNC v1.
//! Enforces universal rules, all 10 Lathe safety rules, and all 11 3-Axis Milling safety rules.

use std::collections::HashMap;

use crate::diagnostics::ValidationReport;
use crate::expander::{EvalVal, EvaluatedContour, EvaluatedProfile, ExpandedOp, ExpandedProgram};
use crate::units::Dimension;

const LATHE_OPS: &[&str] = &[
    "face", "turn_rough", "turn_finish", "bore_rough", "bore_finish",
    "groove", "thread", "center_drill", "drill", "ream", "tap",
    "corner_break", "part_off",
];

const MILL3_OPS: &[&str] = &[
    "face_mill", "level_rough", "pocket", "rest_pocket",
    "profile_outside", "profile_inside", "slot",
    "spot_drill", "drill", "countersink", "ream", "bore", "tap",
    "edge_break", "surface_finish", "clamp_swap", "datum_pickup",
    "reclamp", "locate_datum",
];

#[allow(dead_code)]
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
    if prog.flavor == "mill_5axis" {
        report.add_error(
            "CNC-U00",
            "flavor_reserved",
            "Flavor 'mill_5axis' is reserved for ClearNC v2 and is not yet enabled in v1.",
            None,
            None,
            None,
            None,
        );
        return;
    }
    if prog.flavor != "lathe" && prog.flavor != "mill_3axis" {
        report.add_error(
            "CNC-U00",
            "invalid_flavor",
            format!("Unknown flavor '{}'. Expected 'lathe' or 'mill_3axis'.", prog.flavor),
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

    if prog.flavor == "lathe" {
        validate_lathe(prog, report);
    } else {
        validate_mill3(prog, report);
    }
}

fn validate_lathe(prog: &ExpandedProgram, report: &mut ValidationReport) {
    let stock_dia = q_val(prog.stock.get("dia"), &[Dimension::Length, Dimension::Diameter]);
    let stock_bore = q_val(prog.stock.get("pre_bore"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(0.0);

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
        let tailstock_active = setup.workholding.get("tailstock_active").and_then(EvalVal::as_bool).unwrap_or(false);
        let tailstock_z = q_val(setup.workholding.get("tailstock_center_z"), &[Dimension::Length]);

        let mut current_bore_dia = stock_bore;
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
                            if let Some(mb) = min_bore {
                                if current_bore_dia < mb - 1e-6 {
                                    report.add_error(
                                        "CNC-L04",
                                        "lathe_boring_bar_fit",
                                        format!("Boring bar '{tool_name}' requires pre-existing bore >= {mb}mm, but current bore is {current_bore_dia}mm."),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Add a prior centerline 'drill' step wider than min_bore before boring."),
                                    );
                                }
                            }
                            if let Some(mr) = max_reach {
                                let depth = prof.segments.iter().map(|s| s.z_mm).reduce(f64::min).unwrap_or(0.0).abs();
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
                            if let Some(max_d) = prof.segments.iter().map(|s| s.dia_mm).reduce(f64::max) {
                                current_bore_dia = current_bore_dia.max(max_d);
                            }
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
                        let max_depth = q_val(tool.get("max_depth"), &[Dimension::Length]);
                        if let (Some(d), Some(md)) = (depth, max_depth) {
                            if d > md + 1e-6 {
                                report.add_error(
                                    "CNC-L08",
                                    "tool_depth_exceeded",
                                    format!("'{}' depth ({d}mm) exceeds tool '{tool_name}' max_depth ({md}mm).", op.kind),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    None,
                                );
                            }
                        }
                        if let Some(td) = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]) {
                            if op.kind != "tap" {
                                current_bore_dia = current_bore_dia.max(td);
                            }
                        }
                    }
                    "groove" => {
                        let gw = q_val(op.fields.get("width"), &[Dimension::Length]);
                        let tw = q_val(tool.get("width"), &[Dimension::Length]);
                        let tmd = q_val(tool.get("max_depth"), &[Dimension::Length]);
                        let to_dia = q_val(op.fields.get("to_dia"), &[Dimension::Length, Dimension::Diameter]);
                        let z_start = q_val(op.fields.get("z_start"), &[Dimension::Length]).map(|z| z + op.transform.dz);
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
                        if let (Some(sd), Some(td), Some(md)) = (stock_dia, to_dia, tmd) {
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
    }
}

#[derive(Debug, Clone)]
struct ClampBox {
    x_min: f64,
    x_max: f64,
    y_min: f64,
    y_max: f64,
    z_top: f64,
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
            for (cname, cbox) in &active_clamps {
                if rz <= cbox.z_top {
                    report.add_error(
                        "CNC-M07",
                        "mill_retract_below_clamp",
                        format!("retract_z ({rz}mm) is at or below clamp '{cname}' top (Z={}mm).", cbox.z_top),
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
                let cut_depth = match (z_top, z_bot) {
                    (Some(zt), Some(zb)) => zt - zb,
                    _ => depth_f.unwrap_or(0.0),
                };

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

                let reach = q_val(tool.get("reach"), &[Dimension::Length])
                    .or_else(|| q_val(tool.get("max_depth"), &[Dimension::Length]));
                let flute_len = q_val(tool.get("flute_len"), &[Dimension::Length]);
                if let Some(r) = reach {
                    if cut_depth > r + 1e-6 {
                        report.add_error(
                            "CNC-M05",
                            "mill_tool_reach",
                            format!("Operation '{}' depth ({cut_depth}mm) exceeds tool '{tool_name}' reach ({r}mm).", op.kind),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            None,
                        );
                    }
                }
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
                        for (cname, cbox) in &active_clamps {
                            if *px >= cbox.x_min && *px <= cbox.x_max && *py >= cbox.y_min && *py <= cbox.y_max {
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
    for pair in p.segments.windows(2) {
        let (prev, curr) = (&pair[0], &pair[1]);
        let z_hi = prev.z_mm.max(curr.z_mm);
        let z_lo = prev.z_mm.min(curr.z_mm);
        if z >= z_lo - 1e-6 && z <= z_hi + 1e-6 && (prev.z_mm - curr.z_mm).abs() > 1e-6 {
            let t = (z - prev.z_mm) / (curr.z_mm - prev.z_mm);
            return prev.dia_mm + t * (curr.dia_mm - prev.dia_mm);
        }
    }
    fallback
}

fn q_val(v: Option<&EvalVal>, allowed: &[Dimension]) -> Option<f64> {
    v.and_then(EvalVal::as_qty)
        .filter(|q| allowed.contains(&q.dimension))
        .map(|q| q.value)
}

fn extract_clamps(wh: &HashMap<String, EvalVal>) -> HashMap<String, ClampBox> {
    let mut out = HashMap::new();
    if let Some(EvalVal::List(items)) = wh.get("keep_out") {
        for (idx, it) in items.iter().enumerate() {
            if let EvalVal::Call { name, kwargs, .. } = it {
                if name == "clamp" {
                    let cname = kwargs
                        .get("name")
                        .and_then(EvalVal::as_str)
                        .map(str::to_owned)
                        .unwrap_or_else(|| format!("clamp_{}", idx + 1));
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
                    let zt = q_val(kwargs.get("z_top"), &[Dimension::Length]);
                    if let (Some((cx, cy)), Some((sx, sy)), Some(z_top)) = (center, size, zt) {
                        out.insert(
                            cname,
                            ClampBox {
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
    None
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
