//! Compile-time static safety validator for ClearNC v1.
//! Enforces universal rules, all 10 Lathe safety rules, and all 11 3-Axis Milling safety rules.

use std::collections::HashMap;

use crate::diagnostics::{DiagnosticLocation, ValidationReport};
use crate::expander::{EvalVal, EvaluatedContour, EvaluatedProfile, ExpandedOp, ExpandedProgram, ExpandedSetup};
use crate::geom2d::{
    contour_to_polygon, parse_eval_vertices, point_in_polygon, point_to_polygon_signed_dist,
    polygon_bounds, polygon_min_span, polygon_signed_area, tessellate_loop, DEFAULT_ARC_SEGS,
};
use crate::turning_geom::{
    self, HeadstockSide, IsoInsertSpec, TurningHand, TurningToolEnvelope,
};
use crate::units::Dimension;

const LATHE_OPS: &[&str] = &[
    "face", "turn_rough", "turn_finish", "bore_rough", "bore_finish",
    "groove", "thread", "knurl", "center_drill", "drill", "ream", "tap",
    "corner_break", "part_off", "tailstock", "dwell", "raw_toolpath",
    "locate_datum", "bar_stop", "check_tool",
];

const MILL3_OPS: &[&str] = &[
    "face_mill", "level_rough", "pocket", "rest_pocket",
    "profile_outside", "profile_inside", "slot", "t_slot", "engrave",
    "spot_drill", "drill", "countersink", "ream", "bore", "circle_mill", "tap", "thread_mill",
    "edge_break", "surface_finish", "sampled_surface", "raw_toolpath",
    "dwell", "optional_stop", "clamp_swap", "datum_pickup", "reclamp", "locate_datum", "check_tool", "probe_adjust",
];

const MILL5_OPS: &[&str] = &[
    "face_mill", "level_rough", "pocket", "rest_pocket",
    "profile_outside", "profile_inside", "slot", "t_slot", "engrave",
    "spot_drill", "drill", "countersink", "ream", "bore", "circle_mill", "tap", "thread_mill",
    "edge_break", "surface_finish", "sampled_surface", "raw_toolpath",
    "dwell", "optional_stop", "clamp_swap", "datum_pickup", "reclamp", "locate_datum", "check_tool", "probe_adjust",
    "sampled_5axis",
];

const MILLTURN_TURN_OPS: &[&str] = &[
    "face", "back_face", "turn_rough", "turn_finish", "bore_rough", "bore_finish",
    "groove", "thread", "knurl", "corner_break", "part_off",
];

const MILLTURN_MILL_OPS: &[&str] = &[
    "face_mill", "level_rough", "pocket", "rest_pocket",
    "profile_outside", "profile_inside", "slot",
    "spot_drill", "countersink", "edge_break", "surface_finish", "bore", "circle_mill",
];

const MILLTURN_HOLE_OPS: &[&str] = &[
    "center_drill", "drill", "ream", "tap",
];

const KNOWN_TOOL_TYPES: &[&str] = &[
    "od_turn", "id_bore", "od_groove", "id_groove", "face_groove", "od_thread", "id_thread", "knurl", "part_off",
    "face_mill", "shell_mill", "fly_cutter",
    "flat_end_mill", "roughing_end_mill", "ball_end_mill", "bull_nose_end_mill", "bullnose_end_mill", "chamfer_mill",
    "engraver", "t_slot_cutter", "keyseat_cutter",
    "spot_drill", "center_drill", "twist_drill", "indexable_drill", "u_drill",
    "countersink", "rigid_tap", "tap", "thread_mill", "reamer", "bore_head", "touch_probe", "bar_stop",
];

const KNOWN_CHUCK_TYPES: &[&str] = &[
    "hard_3jaw", "soft_3jaw", "soft_jaws", "three_jaw_hard", "three_jaw_soft",
    "collet", "collet_chuck", "collet_5c", "collet_er32", "collet_hex",
    "4jaw", "four_jaw", "hard_4jaw", "chuck_3jaw", "chuck_4jaw", "faceplate", "between_centers",
];

const KNOWN_WORKHOLDING_TYPES: &[&str] = &[
    "vise", "angle_plate", "soft_jaws", "strap_clamps", "toe_clamps", "dowel_subplate", "vise_v_block",
    "dovetail_vise", "five_axis_vise", "riser", "pyramid", "zero_point_chuck",
    "chuck_3jaw", "hard_3jaw", "soft_3jaw", "three_jaw_hard", "three_jaw_soft",
    "collet", "collet_hex", "fixture_plate", "tombstone",
    "pallet", "vacuum_chuck",
];

const STOCK_ALLOWED_KEYS: &[&str] = &[
    "form", "size", "dia", "od", "id", "across_flats", "across_corners",
    "length", "height", "thickness", "axis",
    "dovetail_height", "dovetail_angle", "allowance", "allowance_face", "allowance_top",
    "stick_out", "pre_bore", "bore", "from_program", "orientation", "part_length",
    "top_z", "points", "vertices", "bulges", "contour", "profile", "od_profile",
    "bore_profile", "id_profile", "pre_machined",
];

const MACHINE_ALLOWED_KEYS: &[&str] = &[
    "kinematics", "a_limits", "b_limits", "c_limits", "clearance_sphere_rad",
    "has_sub_spindle", "chuck_dia", "trunnion_dia",
    "turret", "turret_position", "tool_mounting", "default_tool_mounting",
    "headstock", "headstock_side", "tailstock", "tailstock_mode", "spindle_power_kw",
    "base_rpm", "max_torque_nm",
];

const TOOL_ALLOWED_KEYS: &[&str] = &[
    "type", "dia", "body_dia", "pilot_len", "tip_dia", "stylus_dia", "stylus_len", "length",
    "probe_protocol", "macro_family", "approach_feed", "measure_feed", "overtravel", "repeatability",
    "flutes", "flute_len", "cut_width", "thickness",
    "reach", "max_reach",
    "shank_dia", "neck_dia", "holder_dia", "holder_len", "holder_stages", "gauge_len", "center_cutting",
    "max_depth", "max_dia", "min_bore", "max_step_over", "spec", "lead_threads", "pitch", "teeth",
    "angle", "approach", "lead_angle", "tip_rad", "nose_rad", "corner_rad", "corner_radius", "lead_chamfer", "nose_comp", "tip_direction", "width",
    "hand", "insert", "mounting", "form", "pattern", "mode", "wheel_dia", "pitch_range", "tip_offset",
    "max_feed", "max_doc", "max_fz", "vc_min", "vc_max", "wiper", "high_feed", "worn_insert",
    "material", "coolant_type",
    "ref_edge", "depth_ref", "comp_mode", "second_offset", "sub_spindle_offset", "length_ref",
    "referenced", "station", "pocket", "tool_number", "index", "offset", "h_offset", "d_offset",
];

const WORKHOLDING_ALLOWED_KEYS: &[&str] = &[
    "type", "chuck", "main_chuck", "jaw_face_z", "sub_jaw_face_z", "jaw_top_z",
    "jaw_clear_z", "jaw_height", "vise_top_z", "parallels_top_z", "parallels", "risers", "supports", "grip_z", "grip_len",
    "riser_height", "from_setup", "workpiece", "orient", "flip", "flipped", "pins", "keep_out", "clamps",
    "stages", "clamp_clearance", "blend_overlap", "allow_overlapping_stages", "only_stage", "resume_from_stage",
    "pocket_shape", "pocket_depth", "sub_spindle", "tailstock_active",
    "tailstock_center_z", "tailstock_pre_centered", "steady_rest", "chuck_dia", "trunnion_dia",
    "clamp_on_dia", "part_length", "size", "vise_stop_x", "soft_jaw_contour",
    "soft_jaw_depth", "soft_jaw_feed", "soft_jaw_speed", "soft_jaw_step_down",
    "soft_jaw_tool", "pause",
];

const DATUM_ALLOWED_KEYS: &[&str] = &[
    "work_offset", "work_offsets", "station_order", "xy_from_datum", "part_thickness", "x_zero",
    "y_zero", "z_zero", "z0", "z_shift", "c_zero", "origin", "shift", "g52_shift", "notes",
    "instructions", "anchor", "corner", "pickup", "visual_margin", "pre_machined", "part_ref",
];

const SAFETY_ALLOWED_KEYS: &[&str] = &[
    "retract_z", "clearance_z", "cut_direction", "safe_index", "max_spindle", "engagement_feed_opt",
    "clearance_rad", "clearance_sphere_rad", "jaw_margin", "tool_order",
    "optional_stop", "max_drill_tip_z", "datum_pickup",
];

pub(crate) fn allowed_op_keys(kind: &str) -> Option<&'static [&'static str]> {
    match kind {
        "face" | "back_face" => Some(&["tool", "from_z", "to_z", "doc", "depth_of_cut", "speed", "feed", "coolant"]),
        "turn_rough" | "bore_rough" => Some(&[
            "tool", "profile", "doc", "depth_of_cut", "leave_dia", "leave_x", "leave_z",
            "cleanup_pass", "speed", "feed", "coolant",
        ]),
        "turn_finish" | "bore_finish" => Some(&["tool", "profile", "comp_mode", "speed", "feed", "coolant"]),
        "groove" => Some(&[
            "tool", "side", "z_start", "z_end", "z_face", "width", "to_dia", "peck",
            "edge_chamfer", "speed", "feed", "coolant",
        ]),
        "thread" => Some(&[
            "tool", "side", "spec", "class", "hand", "major_dia", "minor_dia", "pitch",
            "thread_depth", "flank_angle", "z_start", "z_end", "run_in", "infeed", "infeed_angle",
            "angle", "first_pass", "min_pass", "spring_passes", "cycle", "chamfer", "finish_allowance",
            "taper", "speed", "coolant",
        ]),
        "knurl" => Some(&[
            "tool", "side", "pattern", "mode", "pitch", "depth", "dia", "z_start", "z_end",
            "dwell", "speed", "feed", "coolant",
        ]),
        "corner_break" => Some(&[
            "tool", "side", "at_dia", "dia", "at_z", "kind", "size", "speed", "feed", "coolant",
        ]),
        "part_off" => Some(&[
            "tool", "at_z", "to_dia", "back_chamfer", "slow_feed_below", "speed", "feed", "coolant",
        ]),
        "part_transfer" => Some(&[
            "sub_grip_len", "sync_rpm", "part_off_tool", "at_z", "speed", "feed", "coolant",
            "sub_work_offset", "c_phase_sync", "seat_mode",
        ]),
        "tailstock" => Some(&["action", "center_z", "mode", "pre_centered"]),
        "dwell" => Some(&["seconds", "dwell", "stages", "skip_stages"]),
        "center_drill" | "spot_drill" => Some(&[
            "tool", "at", "z_top", "z_start", "z_bottom", "depth", "order", "speed", "feed", "coolant", "datum_tag", "datum_tags",
            "stages", "skip_stages",
        ]),
        "countersink" => Some(&[
            "tool", "at", "z_top", "z_start", "z_face", "z_bottom", "depth",
            "dia", "csk_dia", "hole_dia", "tip_offset", "passes", "max_step", "angle", "comp_mode",
            "order", "speed", "feed", "coolant", "datum_tag", "datum_tags",
            "stages", "skip_stages",
        ]),
        "drill" => Some(&[
            "tool", "at", "z_top", "z_start", "z_bottom", "depth", "depth_ref", "max_drill_tip_z", "peck", "peck_mode", "order", "speed", "feed", "coolant", "datum_tag", "datum_tags",
            "stages", "skip_stages",
        ]),
        "ream" => Some(&[
            "tool", "at", "z_top", "z_start", "z_bottom", "depth", "order", "speed", "feed", "coolant", "datum_tag", "datum_tags",
            "stages", "skip_stages",
        ]),
        "bore" | "circle_mill" => Some(&[
            "tool", "tools", "optimize", "finish", "max_drill_tip_z",
            "at", "dia", "z_top", "z_bottom", "depth",
            "step_down", "step_over", "pilot_dia", "leave_wall",
            "finish_pass", "finish_feed", "finish_step_down", "finish_speed",
            "lead_in", "lead_out", "comp_mode", "entry", "helix_ramp", "spring_pass",
            "order", "speed", "feed", "coolant", "datum_tag", "datum_tags",
            "stages", "skip_stages",
        ]),
        "tap" => Some(&[
            "tool", "at", "z_top", "z_start", "z_bottom", "depth", "through", "spec", "order", "speed", "feed", "coolant",
            "datum_tag", "datum_tags", "stages", "skip_stages",
        ]),
        "thread_mill" => Some(&[
            "tool", "at", "spec", "z_top", "z_bottom", "depth", "side", "hand", "direction",
            "passes", "spring_pass", "comp_mode", "order", "speed", "feed", "coolant",
            "datum_tag", "datum_tags", "stages", "skip_stages",
        ]),
        "face_mill" => Some(&[
            "tool", "boundary", "boundaries", "contour", "contours", "order", "from_z", "to_z", "stage_z", "step_down", "equal_z_steps", "step_over", "strategy", "pattern",
            "trim_to_profile", "trim_margin", "gentle_skim", "worn_insert",
            "speed", "feed", "coolant",
            "stages", "skip_stages",
        ]),
        "pocket" => Some(&[
            "tool", "tools", "optimize", "finish", "boundary", "boundaries", "contour", "contours", "order", "islands", "z_top", "z_bottom", "depth",
            "step_down", "equal_z_steps", "step_over", "strategy", "open_sides", "micro_lift", "retract_backoff", "max_engagement", "chip_thinning", "engagement_feed_opt",
            "entry", "leave_wall", "leave_floor", "plunge_feed",
            "comp_mode", "verify_size", "in_process_probe", "speed", "feed", "coolant", "datum_tag", "datum_tags",
            "stages", "skip_stages",
        ]),
        "rest_pocket" => Some(&[
            "tool", "from_tool", "prev_tool", "prev_tool_dia", "boundary", "boundaries", "contour", "contours", "order", "islands", "z_top", "z_bottom", "depth",
            "step_down", "equal_z_steps", "step_over", "entry", "leave_wall", "leave_floor", "engagement_feed_opt",
            "speed", "feed", "coolant", "datum_tag", "datum_tags",
            "stages", "skip_stages",
        ]),
        "profile_outside" => Some(&[
            "tool", "tools", "optimize", "finish", "contour", "contours", "order", "path", "sides", "corner_rad", "z_top", "z_bottom", "depth", "step_down", "equal_z_steps", "step_over",
            "strategy", "chip_thinning", "engagement_feed_opt",
            "radial_stock", "climb_only", "pattern",
            "leave_wall", "leave_floor", "lead_in", "lead_out", "finish_allowance",
            "entry", "helix_ramp",
            "comp_mode", "verify_size", "in_process_probe", "speed", "feed", "coolant", "datum_tag", "datum_tags",
            "stages", "skip_stages",
        ]),
        "profile_inside" => Some(&[
            "tool", "contour", "contours", "order", "path", "from_tool", "prev_tool", "prev_tool_dia",
            "z_top", "z_bottom", "depth", "step_down", "equal_z_steps", "step_over",
            "strategy", "chip_thinning", "engagement_feed_opt",
            "climb_only", "pattern",
            "leave_wall", "leave_floor", "lead_in", "lead_out", "finish_allowance",
            "entry", "helix_ramp",
            "comp_mode", "verify_size", "in_process_probe", "speed", "feed", "coolant", "datum_tag", "datum_tags",
            "stages", "skip_stages",
        ]),
        "slot" => Some(&[
            "tool", "tools", "optimize", "max_drill_tip_z",
            "path", "contour", "boundary", "width", "leave_wall", "z_top", "z_bottom",
            "depth", "step_down", "entry", "speed", "feed", "coolant", "datum_tag", "datum_tags", "engagement_feed_opt",
            "stages", "skip_stages",
        ]),
        "t_slot" => Some(&[
            "tool", "from", "to", "center", "length", "angle", "z_top", "z_bottom", "depth",
            "slot_width", "neck_width", "entry", "entry_at", "entry_dia", "step_over",
            "speed", "feed", "plunge_feed", "coolant", "datum_tag", "datum_tags",
            "stages", "skip_stages",
        ]),
        "engrave" => Some(&[
            "tool", "text", "contour", "contours", "order", "at", "height", "depth", "z_face", "z_top", "angle", "align",
            "spacing", "speed", "feed", "plunge_feed", "coolant", "datum_tag", "datum_tags",
            "stages", "skip_stages",
        ]),
        "level_rough" => Some(&[
            "tool", "tools", "optimize", "finish", "boundary", "boundaries", "contour", "contours", "order", "islands", "z_top", "z_bottom", "depth", "step_down",
            "step_over", "strategy", "open_sides", "leave_stock", "leave_wall", "leave_floor", "entry", "moves",
            "speed", "feed", "coolant", "stages", "skip_stages",
        ]),
        "surface_finish" => Some(&[
            "tool", "boundary", "boundaries", "contour", "contours", "order", "z_top", "z_bottom", "step_over", "scallop",
            "moves", "speed", "feed", "coolant", "stages", "skip_stages",
        ]),
        "edge_break" => Some(&[
            "tool", "contour", "contours", "order", "path", "side", "size", "z_face", "z_top", "floor_z", "tip_offset", "speed", "feed", "coolant",
            "stages", "skip_stages",
        ]),
        "sampled_surface" | "raw_toolpath" => Some(&[
            "tool", "boundary", "contour", "side", "islands", "leave_wall", "leave_floor",
            "moves", "retract_z", "z_top", "z_bottom", "speed", "feed", "coolant",
            "stages", "skip_stages",
        ]),
        "sampled_5axis" => Some(&[
            "tool", "moves", "rtcp", "feed_mode", "speed", "feed", "coolant",
        ]),
        "clamp_swap" => Some(&["pause_reason", "release_clamps", "install_clamps", "stage_name"]),
        "optional_stop" => Some(&["reason", "pause_reason", "note", "stage", "stages", "skip_stages"]),
        "reclamp" => Some(&["action", "instruction", "release", "release_clamps", "seats"]),
        "datum_pickup" => Some(&[
            "feature_type", "flip_note", "from_datum", "manual_method", "manual_note",
            "method", "nominal_dia", "probe_tool", "tol_dia", "work_offset", "z_surface",
        ]),
        "locate_datum" => Some(&[
            "c", "manual_method", "manual_note", "method", "probe_tool", "rotation", "seed", "tol", "work_offset", "xy", "z",
        ]),
        "bar_stop" => Some(&["tool", "z", "dia", "pause_note", "feed"]),
        "check_tool" => Some(&["tool", "mode", "tol", "manual_note", "stage", "stages", "skip_stages"]),
        "probe_adjust" => Some(crate::inprocess_probe::PROBE_ADJUST_KEYS),
        _ => None,
    }
}

fn allowed_tool_types_for_op(op_kind: &str, op: &ExpandedOp) -> Option<&'static [&'static str]> {
    match op_kind {
        "face" | "back_face" | "turn_rough" | "turn_finish" => Some(&["od_turn"]),
        "bore_rough" | "bore_finish" => Some(&["id_bore", "u_drill", "indexable_drill"]),
        "groove" => {
            let side = op.fields.get("side").and_then(EvalVal::as_str);
            match side {
                Some("id") => Some(&["id_groove"]),
                Some("face") => Some(&["face_groove", "od_groove"]),
                Some("od") => Some(&["od_groove", "part_off"]),
                _ => Some(&["od_groove", "id_groove", "face_groove", "part_off"]),
            }
        }
        "thread" => {
            let side = op.fields.get("side").and_then(EvalVal::as_str);
            match side {
                Some("id") => Some(&["id_thread"]),
                Some("od") => Some(&["od_thread"]),
                _ => Some(&["od_thread", "id_thread"]),
            }
        }
        "knurl" => Some(&["knurl"]),
        "part_off" => Some(&["part_off"]),
        "corner_break" => Some(&["od_turn", "id_bore"]),
        "center_drill" => Some(&["center_drill", "spot_drill"]),
        "spot_drill" => Some(&["spot_drill", "center_drill", "chamfer_mill"]),
        "drill" => Some(&["twist_drill", "center_drill", "spot_drill", "indexable_drill", "u_drill"]),
        "countersink" => Some(&["countersink", "spot_drill", "chamfer_mill"]),
        "ream" => Some(&["reamer"]),
        "bore" => Some(&["bore_head", "flat_end_mill", "bull_nose_end_mill", "bullnose_end_mill", "id_bore"]),
        "circle_mill" => Some(&["flat_end_mill", "bull_nose_end_mill", "bullnose_end_mill"]),
        "tap" => Some(&["rigid_tap", "tap"]),
        "thread_mill" => Some(&["thread_mill"]),
        "face_mill" => Some(&[
            "face_mill", "shell_mill", "fly_cutter",
            "flat_end_mill", "roughing_end_mill", "bull_nose_end_mill", "bullnose_end_mill",
        ]),
        "pocket" => Some(&[
            "face_mill", "shell_mill", "fly_cutter",
            "flat_end_mill", "roughing_end_mill", "ball_end_mill", "bull_nose_end_mill", "bullnose_end_mill",
        ]),
        "rest_pocket" | "profile_outside" | "profile_inside" | "slot" | "level_rough" => {
            Some(&["flat_end_mill", "roughing_end_mill", "ball_end_mill", "bull_nose_end_mill", "bullnose_end_mill"])
        }
        "surface_finish" | "sampled_surface" | "sampled_5axis" => {
            Some(&["ball_end_mill", "flat_end_mill", "bull_nose_end_mill", "bullnose_end_mill"])
        }
        "edge_break" => Some(&["chamfer_mill", "spot_drill", "ball_end_mill", "flat_end_mill"]),
        "engrave" => Some(&["engraver", "spot_drill", "chamfer_mill", "ball_end_mill"]),
        "t_slot" => Some(&["t_slot_cutter", "keyseat_cutter"]),
        "raw_toolpath" => Some(&[
            "od_turn", "id_bore", "od_groove", "id_groove", "face_groove", "od_thread", "id_thread", "part_off",
            "face_mill", "flat_end_mill", "ball_end_mill", "bull_nose_end_mill", "bullnose_end_mill", "chamfer_mill",
            "engraver", "t_slot_cutter", "keyseat_cutter",
            "spot_drill", "center_drill", "twist_drill", "indexable_drill", "u_drill",
            "countersink", "rigid_tap", "tap", "thread_mill", "reamer", "bore_head",
        ]),
        _ => None,
    }
}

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

#[derive(Debug, Clone, Copy)]
pub(crate) struct OrbitalCountersinkGeom {
    pub z_top: f64,
    pub csk_dia: f64,
    pub hole_dia: f64,
    pub chamfer_radial: f64,
    pub chamfer_axial: f64,
    pub tip_offset: f64,
    pub z_imm_final: f64,
    pub z_bottom: f64,
    pub orbit_r: f64,
    pub angle_deg: f64,
    pub max_bevel: f64,
    pub passes: usize,
}

/// Returns true when a `countersink` op should execute as an orbital multi-pass chamfer
/// interpolation (finished `dia`/`csk_dia` > tool diameter, or explicit `hole_dia` + `dia`
/// with a `chamfer_mill` / `countersink` / `spot_drill`) rather than a plunge-only `G81`.
pub(crate) fn is_orbital_countersink_op(
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
) -> bool {
    if op.kind != "countersink" {
        return false;
    }
    let Some(csk_dia) = q_val(
        op.fields.get("dia").or_else(|| op.fields.get("csk_dia")),
        &[Dimension::Length, Dimension::Diameter],
    ) else {
        return false;
    };
    let tool_dia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(10.0);
    let tool_type = tool.get("type").and_then(EvalVal::as_str).unwrap_or("");
    if !matches!(tool_type, "chamfer_mill" | "countersink" | "spot_drill") {
        return false;
    }
    let explicit_hole_dia = q_val(op.fields.get("hole_dia"), &[Dimension::Length, Dimension::Diameter]);
    if csk_dia > tool_dia + 1e-6 {
        return true;
    }
    if let Some(hd) = explicit_hole_dia {
        return csk_dia > hd + 1e-6;
    }
    false
}

/// Resolve exact orbital countersink cone geometry shared across validator,
/// multi-stage workholding planner, and 3-axis compiler.
pub(crate) fn resolve_orbital_countersink_geom(
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    inferred_hole_dia: Option<f64>,
    material: &str,
) -> Option<OrbitalCountersinkGeom> {
    if !is_orbital_countersink_op(op, tool) {
        return None;
    }
    let csk_dia = q_val(
        op.fields.get("dia").or_else(|| op.fields.get("csk_dia")),
        &[Dimension::Length, Dimension::Diameter],
    )?;
    let tool_dia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(10.0);
    let r_tool = tool_dia * 0.5;
    let tip_r = tool
        .get("tip_dia")
        .and_then(EvalVal::as_qty)
        .map(|q| q.value * 0.5)
        .unwrap_or_else(|| {
            tool.get("tip_rad")
                .and_then(EvalVal::as_qty)
                .map(|q| q.value)
                .unwrap_or(0.2)
        })
        .max(0.0);
    let angle_deg = q_val(op.fields.get("angle"), &[Dimension::Angle])
        .or_else(|| q_val(tool.get("angle"), &[Dimension::Angle]))
        .unwrap_or(90.0)
        .clamp(10.0, 170.0);
    let half_tan = (angle_deg * 0.5).to_radians().tan().max(1e-3);
    let max_bevel = ((r_tool - tip_r).max(0.0)) / half_tan;
    let raw_tip_offset = q_val(op.fields.get("tip_offset"), &[Dimension::Length])
        .unwrap_or(0.5)
        .max(0.0);
    let z_top = q_val(op.fields.get("z_top"), &[Dimension::Length])
        .or_else(|| q_val(op.fields.get("z_face"), &[Dimension::Length]))
        .unwrap_or(0.0)
        + op.transform.dz;
    let r_target = csk_dia * 0.5;

    let hole_dia = if let Some(hd) =
        q_val(op.fields.get("hole_dia"), &[Dimension::Length, Dimension::Diameter])
    {
        hd.max(0.0)
    } else if let Some(hd) = inferred_hole_dia {
        hd.max(0.0)
    } else {
        let default_imm = ((max_bevel - raw_tip_offset).max(0.5) * 0.85).min(r_target / half_tan);
        let default_r_hole = (r_target - default_imm * half_tan)
            .max(tip_r + raw_tip_offset * half_tan + 0.25);
        (default_r_hole * 2.0).min((csk_dia - 0.2).max(0.0)).max(0.0)
    };
    let r_hole = hole_dia * 0.5;
    let chamfer_radial = (r_target - r_hole).max(0.0);
    let chamfer_axial = chamfer_radial / half_tan;

    let mut tip_offset = raw_tip_offset;
    let mut center_off = tip_r + tip_offset * half_tan;
    if r_hole < center_off + 0.05 && r_target > r_tool + 1e-6 {
        tip_offset = ((r_hole - tip_r - 0.05) / half_tan).max(0.0);
        center_off = tip_r + tip_offset * half_tan;
    }
    let z_imm_final = chamfer_axial + tip_offset;
    let orbit_r = (r_target - (tip_r + z_imm_final * half_tan))
        .max(r_hole - center_off)
        .max(0.0);
    let z_bottom = z_top - z_imm_final;

    let passes = if let Some(p) = q_val(op.fields.get("passes"), &[Dimension::Count]) {
        (p.round() as usize).clamp(1, 20)
    } else if let Some(ms) = q_val(op.fields.get("max_step"), &[Dimension::Length]) {
        ((chamfer_axial / ms.max(0.1)).ceil() as usize).clamp(1, 20)
    } else {
        let mech = turning_geom::material_mechanics(material);
        let ml = mech.name.to_ascii_lowercase();
        let auto_step = if ml.contains("stainless") || ml.contains("titanium") {
            1.55
        } else if ml.contains("steel") || ml.contains("iron") {
            2.0
        } else {
            3.5
        };
        if chamfer_axial > auto_step + 1e-4 {
            ((chamfer_axial / auto_step).ceil() as usize).clamp(1, 20)
        } else {
            1
        }
    };

    Some(OrbitalCountersinkGeom {
        z_top,
        csk_dia,
        hole_dia,
        chamfer_radial,
        chamfer_axial,
        tip_offset,
        z_imm_final,
        z_bottom,
        orbit_r,
        angle_deg,
        max_bevel,
        passes,
    })
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct HelicalBoreGeom {
    pub z_top: f64,
    pub z_bottom: f64,
    pub depth: f64,
    pub bore_dia: f64,
    pub tool_dia: f64,
    pub pilot_dia: Option<f64>,
    pub leave_wall: f64,
    pub finish_pass: bool,
    pub step_down: f64,
    pub finish_step_down: f64,
    pub orbit_r_finish: f64,
    pub orbit_r_rough: f64,
}

/// Returns true when a `bore` or `circle_mill` op should execute via helical circular
/// interpolation with an end mill (flat or bull-nose) rather than a single-point canned cycle.
pub(crate) fn is_helical_bore_op(
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
) -> bool {
    if op.kind == "circle_mill" {
        return true;
    }
    if op.kind != "bore" {
        return false;
    }
    let tool_type = tool.get("type").and_then(EvalVal::as_str).unwrap_or("");
    if !matches!(tool_type, "flat_end_mill" | "bull_nose_end_mill" | "bullnose_end_mill") {
        return false;
    }
    op.fields.contains_key("dia")
}

/// Resolve exact helical bore / circle_mill geometry shared across validator,
/// multi-stage workholding planner, and 3-axis compiler.
pub(crate) fn resolve_helical_bore_geom(
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
) -> Option<HelicalBoreGeom> {
    if !is_helical_bore_op(op, tool) {
        return None;
    }
    let bore_dia = q_val(op.fields.get("dia"), &[Dimension::Length, Dimension::Diameter])?;
    let tool_dia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(6.0);
    let z_top = q_val(op.fields.get("z_top"), &[Dimension::Length]).unwrap_or(0.0) + op.transform.dz;
    let z_bottom = q_val(op.fields.get("z_bottom"), &[Dimension::Length])
        .map(|zb| zb + op.transform.dz)
        .or_else(|| {
            q_val(op.fields.get("depth"), &[Dimension::Length]).map(|d| z_top - d.abs())
        })
        .unwrap_or(z_top - 10.0);
    let depth = (z_top - z_bottom).max(0.0);
    let pilot_dia = q_val(op.fields.get("pilot_dia"), &[Dimension::Length, Dimension::Diameter]);
    let leave_wall = q_val(op.fields.get("leave_wall"), &[Dimension::Length])
        .unwrap_or(0.0)
        .max(0.0);
    let finish_pass = op
        .fields
        .get("finish_pass")
        .and_then(EvalVal::as_bool)
        .unwrap_or(false)
        || op.fields.contains_key("finish_feed")
        || op.fields.contains_key("finish_step_down");
    let step_down = q_val(op.fields.get("step_down"), &[Dimension::Length])
        .unwrap_or_else(|| (tool_dia * 0.25).clamp(0.5, 3.0))
        .max(0.05);
    let finish_step_down = q_val(op.fields.get("finish_step_down"), &[Dimension::Length])
        .unwrap_or_else(|| depth.min((tool_dia * 1.0).max(step_down)))
        .max(0.05);
    let orbit_r_finish = ((bore_dia - tool_dia) * 0.5).max(0.0);
    let orbit_r_rough = (((bore_dia - 2.0 * leave_wall) - tool_dia) * 0.5).max(0.0);

    Some(HelicalBoreGeom {
        z_top,
        z_bottom,
        depth,
        bore_dia,
        tool_dia,
        pilot_dia,
        leave_wall,
        finish_pass,
        step_down,
        finish_step_down,
        orbit_r_finish,
        orbit_r_rough,
    })
}

pub fn validate_program(prog: &ExpandedProgram, report: &mut ValidationReport) {
    validate_program_for_machine(prog, None, report);
}

pub fn validate_program_for_machine(
    prog: &ExpandedProgram,
    machine: Option<&crate::machines::MachineProfile>,
    report: &mut ValidationReport,
) {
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

    let resolved_machine: Option<crate::machines::MachineProfile> = machine.cloned().or_else(|| {
        crate::machines::builtin_machines()
            .into_iter()
            .find(|m| m.flavor == prog.flavor && m.default)
    });
    let m_ref = resolved_machine.as_ref();

    validate_blocks_and_tools(prog, m_ref, report);

    // Okuma OSP-M has no G52-style local shift that ClearNC posts, so a mill datum shift would be
    // dropped from the program. Say so here instead of failing later as a G-code mismatch.
    if prog.flavor == "mill_3axis" && m_ref.is_some_and(|m| m.dialect == crate::machines::ControllerDialect::OkumaOsp) {
        for setup in &prog.setups {
            if setup.datum.contains_key("g52_shift") || setup.datum.contains_key("shift") {
                report.add_error(
                    "CNC-GC07",
                    "local_shift_unsupported_dialect",
                    format!(
                        "Setup '{}' declares a datum shift (G52), which the Okuma OSP-M post cannot emit.",
                        setup.title
                    ),
                    Some(setup.span),
                    Some(&setup.title),
                    None,
                    Some("Put the shift into the setup's work offset (G15 H<n>) instead of `g52_shift`."),
                );
            }
        }
    }

    if prog.flavor == "lathe" {
        validate_lathe(prog, m_ref, report);
    } else if prog.flavor == "mill_5axis" {
        validate_mill5(prog, m_ref, report);
    } else if prog.flavor == "mill_turn" {
        validate_millturn(prog, m_ref, report);
    } else {
        validate_mill3(prog, m_ref, report);
    }

    validate_finish_profile_zero_wall_stock(prog, report);

    enrich_diagnostics_hierarchy(prog, report);
}

/// Advisory safety net: warn when a finishing `profile_inside` (`leave_wall == 0mm`) follows a
/// `pocket` in the same setup on the exact same contour/boundary (same workplane, transform, and
/// overlapping Z range) where the prior `pocket` had `leave_wall == 0mm` and no other operation
/// left wall stock on that contour.
fn validate_finish_profile_zero_wall_stock(prog: &ExpandedProgram, report: &mut ValidationReport) {
    struct ContourWallCut {
        z_lo: f64,
        z_hi: f64,
        leave_wall: f64,
        is_pocket: bool,
    }

    for setup in &prog.setups {
        let mut prior_cuts: HashMap<(Option<String>, (i64, i64, i64, i64, i64, i64), String), Vec<ContourWallCut>> =
            HashMap::new();

        for step in &setup.steps {
            for op in &step.ops {
                let is_pocket = op.kind == "pocket";
                let is_profile_inside = op.kind == "profile_inside";
                let is_stock_tracking_op = matches!(
                    op.kind.as_str(),
                    "pocket" | "rest_pocket" | "level_rough" | "profile_inside"
                );
                if !is_stock_tracking_op {
                    continue;
                }

                let Some(contour_name) = op
                    .fields
                    .get("boundary")
                    .or_else(|| op.fields.get("contour"))
                    .and_then(EvalVal::as_str)
                else {
                    continue;
                };

                let (_, z_top, z_bot, _) = compute_op_depth_and_immersion(op, 0.0);
                let z_lo = z_top.min(z_bot);
                let z_hi = z_top.max(z_bot);
                if z_hi - z_lo <= 1e-4 {
                    continue;
                }

                let leave_wall = q_val(op.fields.get("leave_wall"), &[Dimension::Length])
                    .unwrap_or(0.0)
                    .max(0.0);
                let leave_stock = q_val(op.fields.get("leave_stock"), &[Dimension::Length])
                    .unwrap_or(0.0)
                    .max(0.0);
                let eff_leave_wall = if op.fields.contains_key("leave_wall") {
                    leave_wall
                } else {
                    leave_stock
                };

                let t = &op.transform;
                let transform_key = (
                    (t.a * 1e4).round() as i64,
                    (t.b * 1e4).round() as i64,
                    (t.tx * 1e3).round() as i64,
                    (t.c * 1e4).round() as i64,
                    (t.d * 1e4).round() as i64,
                    (t.ty * 1e3).round() as i64,
                );
                let wp_key = op.work_plane.as_ref().map(|w| w.name.clone());
                let key = (wp_key, transform_key, contour_name.to_string());

                let is_rest_profile = op.fields.contains_key("from_tool")
                    || op.fields.contains_key("prev_tool")
                    || op.fields.contains_key("prev_tool_dia");

                if is_profile_inside && !step.already_done && !is_rest_profile && eff_leave_wall <= 1e-5 {
                    if let Some(records) = prior_cuts.get(&key) {
                        let mut has_zero_stock_pocket = false;
                        let mut any_prior_left_stock = false;
                        for rec in records {
                            // Require strict axial overlap (not merely touching at a Z boundary plane)
                            if rec.z_lo < z_hi - 1e-4 && z_lo < rec.z_hi - 1e-4 {
                                if rec.leave_wall > 1e-5 {
                                    any_prior_left_stock = true;
                                } else if rec.is_pocket {
                                    has_zero_stock_pocket = true;
                                }
                            }
                        }
                        if has_zero_stock_pocket && !any_prior_left_stock {
                            report.add_warning(
                                "CNC-W01",
                                "finish_profile_zero_wall_stock",
                                format!(
                                    "Inside profile on '{contour_name}' has 0 mm wall allowance left — prior pocket already cut to finished wall size (add leave_wall to the pocket if you intend a finishing cut)."
                                ),
                                Some(op.span),
                                Some(&setup.title),
                                Some(&step.title),
                                Some("Add e.g. `leave_wall: 0.2mm` to the prior `pocket` operation if you intend `profile_inside` to take a finishing wall pass."),
                            );
                        }
                    }
                }

                if is_pocket || eff_leave_wall > 1e-5 {
                    prior_cuts.entry(key).or_default().push(ContourWallCut {
                        z_lo,
                        z_hi,
                        leave_wall: eff_leave_wall,
                        is_pocket,
                    });
                }
            }
        }
    }
}

/// Populate 1-based `setup_index`, 1-based `step_index`, optional `stage_name`, and
/// `location.setup_index` on every diagnostic so Studio can reliably group & order
/// diagnostics by machining sequence (`Setup 1 -> Setup 2 -> ...`).
fn enrich_diagnostics_hierarchy(prog: &ExpandedProgram, report: &mut ValidationReport) {
    fn strip_stage_prefix(title: &str) -> (Option<String>, &str) {
        if let Some(rest) = title.strip_prefix('[') {
            if let Some(end) = rest.find(']') {
                let tag = rest[..end].trim();
                let stage = tag.split(" - ").next().unwrap_or(tag).trim();
                let after = rest[end + 1..].trim();
                if !stage.is_empty() {
                    return (Some(stage.to_string()), after);
                }
            }
        }
        (None, title)
    }

    for d in &mut report.diagnostics {
        // Resolve setup from explicit `d.setup` title (keep program-level diagnostics at `setup_index: None`).
        let matched_setup = if let Some(si) = d.setup_index {
            prog.setups.iter().find(|s| s.index == si)
        } else if let Some(ref su_title) = d.setup {
            prog.setups.iter().find(|s| s.title == *su_title)
        } else {
            None
        };

        if let Some(setup) = matched_setup {
            if d.setup_index.is_none() {
                d.setup_index = Some(setup.index);
            }
            let stage_cfg = crate::workholding_stages::extract_stage_config(&setup.workholding);
            let known_stage_names: Vec<&str> = stage_cfg
                .as_ref()
                .map(|c| c.stages.iter().map(|s| s.name.as_str()).collect())
                .unwrap_or_default();

            if let Some(ref st_title) = d.step {
                let (pref_stage, clean_st) = strip_stage_prefix(st_title);
                if d.stage_name.is_none() {
                    if let Some(ps) = pref_stage {
                        if known_stage_names.iter().any(|&kn| kn == ps) {
                            d.stage_name = Some(ps);
                        }
                    }
                }
                if d.step_index.is_none() {
                    let matched_step = setup
                        .steps
                        .iter()
                        .find(|st| st.title == *st_title)
                        .or_else(|| {
                            setup.steps.iter().find(|st| {
                                let (_, st_clean) = strip_stage_prefix(&st.title);
                                st.title == clean_st || st_clean == clean_st
                            })
                        })
                        .or_else(|| {
                            let line = d.span.map(|s| s.line).unwrap_or(0);
                            if line > 0 {
                                setup.steps.iter().find(|st| {
                                    st.span.line == line || st.ops.iter().any(|op| op.span.line == line)
                                })
                            } else {
                                None
                            }
                        });
                    if let Some(st) = matched_step {
                        d.step_index = Some(st.index);
                    }
                }
            } else if d.stage_name.is_none() && !known_stage_names.is_empty() {
                // Check if message references a declared stage like `Stage '1A'`
                for &sn in &known_stage_names {
                    let needle = format!("Stage '{sn}'");
                    if d.message.contains(&needle) {
                        d.stage_name = Some(sn.to_string());
                        break;
                    }
                }
            }
        }

        if let Some(ref mut loc) = d.location {
            if loc.setup_index.is_none() {
                loc.setup_index = d.setup_index;
            }
        }
    }
}

/// Blade reference edge for parting and grooving tools.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum LatheRefEdge {
    FrontEdge,
    BackEdge,
    Center,
}

impl LatheRefEdge {
    pub(crate) fn as_str(self) -> &'static str {
        match self {
            Self::FrontEdge => "front_edge",
            Self::BackEdge => "back_edge",
            Self::Center => "center",
        }
    }

    pub(crate) fn header_label(self) -> &'static str {
        match self {
            Self::FrontEdge => "FRONT EDGE",
            Self::BackEdge => "BACK EDGE",
            Self::Center => "CENTER",
        }
    }

    /// Axial Z shift applied to programmed coordinates relative to the physical front/right edge
    /// of the blade (`at_z` / `z_start`), so the physical kerf always spans `[at_z - width, at_z]`.
    pub(crate) fn blade_z_shift_mm(self, blade_width: f64) -> f64 {
        match self {
            Self::FrontEdge => 0.0,
            Self::BackEdge => -blade_width,
            Self::Center => -0.5 * blade_width,
        }
    }
}

pub(crate) fn parse_ref_edge(
    tool: &HashMap<String, EvalVal>,
) -> Result<Option<LatheRefEdge>, String> {
    let Some(val) = tool.get("ref_edge") else {
        return Ok(None);
    };
    let Some(raw) = val.as_str() else {
        return Err(format!("{val:?}"));
    };
    let norm = raw.trim().to_ascii_lowercase().replace('-', "_");
    match norm.as_str() {
        "front_edge" | "front" | "right_edge" | "right" => Ok(Some(LatheRefEdge::FrontEdge)),
        "back_edge" | "back" | "left_edge" | "left" => Ok(Some(LatheRefEdge::BackEdge)),
        "center" | "centre" | "center_edge" => Ok(Some(LatheRefEdge::Center)),
        _ => Err(raw.to_string()),
    }
}

pub(crate) fn resolve_ref_edge(tool: &HashMap<String, EvalVal>) -> LatheRefEdge {
    parse_ref_edge(tool).ok().flatten().unwrap_or(LatheRefEdge::FrontEdge)
}

/// Axial depth reference for twist drilling (`full_dia` adds the conical point height; `tip` stops at exact tip depth).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum LatheDepthRef {
    FullDia,
    Tip,
}

impl LatheDepthRef {
    pub(crate) fn as_str(self) -> &'static str {
        match self {
            Self::FullDia => "full_dia",
            Self::Tip => "tip",
        }
    }
}

pub(crate) fn parse_depth_ref(val: Option<&EvalVal>) -> Result<Option<LatheDepthRef>, String> {
    let Some(v) = val else {
        return Ok(None);
    };
    let Some(raw) = v.as_str() else {
        return Err(format!("{v:?}"));
    };
    let norm = raw.trim().to_ascii_lowercase().replace('-', "_");
    match norm.as_str() {
        "full_dia" | "full_diameter" | "shoulder" => Ok(Some(LatheDepthRef::FullDia)),
        "tip" | "point" | "drill_tip" => Ok(Some(LatheDepthRef::Tip)),
        _ => Err(raw.to_string()),
    }
}

/// Resolve an *explicit* `depth_ref` from op -> tool. Returns `None` when omitted so legacy programs
/// preserve exact golden-locked Z depth behavior.
pub(crate) fn resolve_explicit_depth_ref(
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
) -> Option<LatheDepthRef> {
    parse_depth_ref(op.fields.get("depth_ref"))
        .ok()
        .flatten()
        .or_else(|| parse_depth_ref(tool.get("depth_ref")).ok().flatten())
}

pub(crate) fn drill_point_cone_height_mm(dia_mm: f64, angle_deg: f64) -> f64 {
    if dia_mm <= 1e-6 {
        return 0.0;
    }
    let half_rad = (angle_deg.clamp(10.0, 179.0) * 0.5).to_radians();
    (dia_mm * 0.5) / half_rad.tan()
}

/// Nose-radius compensation mode for 2-axis lathe turning/boring finishing passes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum LatheCompMode {
    Cam,
    Controller,
}

impl LatheCompMode {
    #[allow(dead_code)]
    pub(crate) fn as_str(self) -> &'static str {
        match self {
            Self::Cam => "cam",
            Self::Controller => "controller",
        }
    }
}

pub(crate) fn parse_lathe_comp_mode(val: Option<&EvalVal>) -> Result<Option<LatheCompMode>, String> {
    let Some(v) = val else {
        return Ok(None);
    };
    let Some(raw) = v.as_str() else {
        return Err(format!("{v:?}"));
    };
    let norm = raw.trim().to_ascii_lowercase().replace('-', "_");
    match norm.as_str() {
        "cam" | "computer" | "g40" => Ok(Some(LatheCompMode::Cam)),
        "controller" | "tnrc" | "control" => Ok(Some(LatheCompMode::Controller)),
        _ => Err(raw.to_string()),
    }
}

pub(crate) fn resolve_lathe_comp_mode(
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
) -> LatheCompMode {
    parse_lathe_comp_mode(op.fields.get("comp_mode"))
        .ok()
        .flatten()
        .or_else(|| parse_lathe_comp_mode(tool.get("comp_mode")).ok().flatten())
        .unwrap_or(LatheCompMode::Cam)
}

/// Lathe Z=0 datum anchor convention.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum LatheZZeroMode {
    FinishedFrontFace,
    RawFrontFace,
    JawStop,
    BackFace,
    ChuckFace,
}

impl LatheZZeroMode {
    pub(crate) fn is_back_datum(self) -> bool {
        matches!(self, Self::JawStop | Self::BackFace | Self::ChuckFace)
    }

    pub(crate) fn as_str(self) -> &'static str {
        match self {
            Self::FinishedFrontFace => "finished_front_face",
            Self::RawFrontFace => "raw_front_face",
            Self::JawStop => "jaw_stop",
            Self::BackFace => "back_face",
            Self::ChuckFace => "chuck_face",
        }
    }

    pub(crate) fn header_label(self) -> &'static str {
        match self {
            Self::FinishedFrontFace => "FINISHED FRONT FACE",
            Self::RawFrontFace => "RAW FRONT FACE",
            Self::JawStop => "JAW STOP",
            Self::BackFace => "BACK FACE",
            Self::ChuckFace => "CHUCK FACE",
        }
    }
}

pub(crate) fn parse_lathe_z_zero(
    setup: &ExpandedSetup,
) -> Result<Option<LatheZZeroMode>, String> {
    let Some(val) = setup.datum.get("z_zero").or_else(|| setup.datum.get("z0")) else {
        return Ok(None);
    };
    let Some(raw) = val.as_str() else {
        return Err(format!("{val:?}"));
    };
    let norm = raw.trim().to_ascii_lowercase().replace('-', "_");
    match norm.as_str() {
        "finished_front_face" | "front_face" | "op2_back_face" => {
            Ok(Some(LatheZZeroMode::FinishedFrontFace))
        }
        "raw_front_face" => Ok(Some(LatheZZeroMode::RawFrontFace)),
        "jaw_stop" => Ok(Some(LatheZZeroMode::JawStop)),
        "back_face" => Ok(Some(LatheZZeroMode::BackFace)),
        "chuck_face" => Ok(Some(LatheZZeroMode::ChuckFace)),
        _ => Err(raw.to_string()),
    }
}

pub(crate) fn resolve_lathe_z_zero(setup: &ExpandedSetup) -> LatheZZeroMode {
    parse_lathe_z_zero(setup)
        .ok()
        .flatten()
        .unwrap_or(LatheZZeroMode::FinishedFrontFace)
}

/// Work-shift policy (`datum.z_shift`) for `remaining_stock` setups.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum LatheZShiftMode {
    Auto,
    Manual,
}

pub(crate) fn parse_lathe_z_shift(
    setup: &ExpandedSetup,
) -> Result<Option<LatheZShiftMode>, String> {
    let Some(val) = setup.datum.get("z_shift") else {
        return Ok(None);
    };
    let Some(raw) = val.as_str() else {
        return Err(format!("{val:?}"));
    };
    let norm = raw.trim().to_ascii_lowercase().replace('-', "_");
    match norm.as_str() {
        "auto" => Ok(Some(LatheZShiftMode::Auto)),
        "manual" => Ok(Some(LatheZShiftMode::Manual)),
        _ => Err(raw.to_string()),
    }
}

/// Inter-setup pause policy (`workholding.pause`) for chained lathe setups.
/// - `M00` (default): mandatory operator stop (`M00`) between setups.
/// - `M01`: optional stop (`M01`) for `remaining_stock` setups (operator OPT STOP toggle).
/// - `None`: continuous run with no `M00`/`M01` pause between `remaining_stock` setups.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum LatheSetupPauseMode {
    M00,
    M01,
    None,
}

impl LatheSetupPauseMode {
    pub(crate) fn as_str(self) -> &'static str {
        match self {
            Self::M00 => "m00",
            Self::M01 => "m01",
            Self::None => "none",
        }
    }
}

pub(crate) fn parse_lathe_setup_pause(
    setup: &ExpandedSetup,
) -> Result<Option<LatheSetupPauseMode>, String> {
    let Some(val) = setup.workholding.get("pause") else {
        return Ok(None);
    };
    let Some(raw) = val.as_str() else {
        return Err(format!("{val:?}"));
    };
    let norm = raw.trim().to_ascii_lowercase().replace('-', "_");
    match norm.as_str() {
        "m00" | "stop" | "mandatory" => Ok(Some(LatheSetupPauseMode::M00)),
        "m01" | "optional_stop" | "optional" => Ok(Some(LatheSetupPauseMode::M01)),
        "none" | "continuous" | "off" | "no_stop" => Ok(Some(LatheSetupPauseMode::None)),
        _ => Err(raw.to_string()),
    }
}

/// Compute total facing clean-up allowance (`from_z - to_z`) declared in a lathe setup.
pub(crate) fn lathe_setup_face_allowance(setup: &ExpandedSetup) -> f64 {
    let mut face_from_max: Option<f64> = None;
    let mut face_to_min: Option<f64> = None;
    for st in &setup.steps {
        for op in &st.ops {
            if op.kind == "face" {
                if let Some(fz) = q_val(op.fields.get("from_z"), &[Dimension::Length]) {
                    face_from_max = Some(face_from_max.map_or(fz, |cur| cur.max(fz)));
                }
                if let Some(tz) = q_val(op.fields.get("to_z"), &[Dimension::Length]) {
                    face_to_min = Some(face_to_min.map_or(tz, |cur| cur.min(tz)));
                }
            }
        }
    }
    match (face_from_max, face_to_min) {
        (Some(f), Some(t)) if f > t => f - t,
        (Some(f), None) if f > 0.0 => f,
        _ => 0.0,
    }
}

/// Finished front-face Z coordinate for a lathe setup:
/// - `0.0` for standard front-face datums (`finished_front_face`, `raw_front_face`).
/// - `+part_length` for back-face / jaw-stop / chuck-face datums where `Z = 0` sits at the back face.
pub(crate) fn lathe_front_face_z(prog: &ExpandedProgram, setup: &ExpandedSetup) -> f64 {
    if !resolve_lathe_z_zero(setup).is_back_datum() {
        return 0.0;
    }
    // 1. Explicit face `to_z` (the finished front face plane)
    let mut face_to: Option<f64> = None;
    for st in &setup.steps {
        for op in &st.ops {
            if op.kind == "face" {
                if let Some(tz) = q_val(op.fields.get("to_z"), &[Dimension::Length]) {
                    face_to = Some(face_to.map_or(tz, |cur| cur.min(tz)));
                }
            }
        }
    }
    if let Some(tz) = face_to {
        if tz > 1e-3 {
            return tz;
        }
    }
    // 2. Explicit part_length / stock.length
    if let Some(pl) = q_val(setup.workholding.get("part_length"), &[Dimension::Length])
        .or_else(|| q_val(prog.stock.get("part_length"), &[Dimension::Length]))
        .or_else(|| q_val(prog.stock.get("length"), &[Dimension::Length]))
    {
        if pl > 1e-3 {
            return pl;
        }
    }
    // 3. Max Z across profiles referenced by this setup
    let mut max_prof_z = 0.0f64;
    for st in &setup.steps {
        for op in &st.ops {
            if let Some(pname) = op.fields.get("profile").and_then(EvalVal::as_str) {
                if let Some(prof) = prog.profiles.get(pname) {
                    for seg in &prof.segments {
                        max_prof_z = max_prof_z.max(seg.z_mm);
                    }
                }
            }
        }
    }
    if max_prof_z > 1e-3 {
        return max_prof_z;
    }
    // 4. Fallback to stick_out / length / thickness or 50mm
    q_val(prog.stock.get("stick_out"), &[Dimension::Length])
        .or_else(|| q_val(prog.stock.get("length"), &[Dimension::Length]))
        .or_else(|| q_val(prog.stock.get("thickness"), &[Dimension::Length]))
        .filter(|&v| v > 1e-3)
        .unwrap_or(50.0)
}

/// Raw (pre-facing) front-face Z coordinate for a lathe setup.
pub(crate) fn lathe_raw_front_face_z(prog: &ExpandedProgram, setup: &ExpandedSetup) -> f64 {
    let mut raw_z = lathe_front_face_z(prog, setup);
    for st in &setup.steps {
        for op in &st.ops {
            if op.kind == "face" {
                if let Some(fz) = q_val(op.fields.get("from_z"), &[Dimension::Length]) {
                    raw_z = raw_z.max(fz);
                }
            }
        }
    }
    raw_z
}

/// Returns `true` when a lathe program uses any explicit Phase 1 referencing feature
/// (so legacy programs without these features remain 100% byte-identical for golden regression tests).
pub(crate) fn program_uses_lathe_referencing(prog: &ExpandedProgram) -> bool {
    for tf in prog.tools.values() {
        if tf.contains_key("ref_edge")
            || tf.contains_key("depth_ref")
            || tf.contains_key("comp_mode")
            || tf.contains_key("second_offset")
        {
            return true;
        }
        if matches!(
            tf.get("type").and_then(EvalVal::as_str),
            Some("bar_stop" | "touch_probe")
        ) {
            return true;
        }
    }
    for setup in &prog.setups {
        if setup.datum.contains_key("z_shift") {
            return true;
        }
        let zz = resolve_lathe_z_zero(setup);
        if zz != LatheZZeroMode::FinishedFrontFace {
            return true;
        }
        if setup.index > 1
            && resolve_lathe_workpiece_mode(setup) == LatheWorkpieceMode::RemainingStock
        {
            return true;
        }
        for st in &setup.steps {
            for op in &st.ops {
                if matches!(
                    op.kind.as_str(),
                    "bar_stop" | "locate_datum" | "check_tool"
                ) {
                    return true;
                }
                if op.fields.contains_key("comp_mode") || op.fields.contains_key("depth_ref") {
                    return true;
                }
            }
        }
    }
    false
}

/// Explicit mill-turn tool mounting orientation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum MillTurnToolMounting {
    StaticMain,
    StaticSub,
    Axial,
    Radial,
    SubAxial,
    BAxis,
    Inverted,
    Upright,
}

impl MillTurnToolMounting {
    #[allow(dead_code)]
    pub(crate) fn as_str(self) -> &'static str {
        match self {
            Self::StaticMain => "static_main",
            Self::StaticSub => "static_sub",
            Self::Axial => "axial",
            Self::Radial => "radial",
            Self::SubAxial => "sub_axial",
            Self::BAxis => "b_axis",
            Self::Inverted => "inverted",
            Self::Upright => "upright",
        }
    }

    pub(crate) fn is_phase2_explicit(self) -> bool {
        !matches!(self, Self::Inverted | Self::Upright)
    }

    pub(crate) fn parse(s: &str) -> Result<Self, String> {
        let norm = s.trim().to_ascii_lowercase().replace('-', "_");
        match norm.as_str() {
            "static_main" => Ok(Self::StaticMain),
            "static_sub" => Ok(Self::StaticSub),
            "axial" => Ok(Self::Axial),
            "radial" => Ok(Self::Radial),
            "sub_axial" => Ok(Self::SubAxial),
            "b_axis" => Ok(Self::BAxis),
            "inverted" => Ok(Self::Inverted),
            "upright" => Ok(Self::Upright),
            _ => Err(s.to_string()),
        }
    }
}

/// Mill-turn C-axis zero angular anchor declared in `datum { c_zero: ... }`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum MillTurnCZero {
    HexFlat,
    Keyway,
    CrossHole,
    Arbitrary,
    Feature,
}

impl MillTurnCZero {
    pub(crate) fn header_label(self) -> &'static str {
        match self {
            Self::HexFlat => "HEX FLAT",
            Self::Keyway => "KEYWAY",
            Self::CrossHole => "CROSS HOLE",
            Self::Arbitrary => "ARBITRARY",
            Self::Feature => "FEATURE",
        }
    }

    pub(crate) fn parse(val: Option<&EvalVal>) -> Result<Option<Self>, String> {
        let Some(v) = val else {
            return Ok(None);
        };
        let Some(raw) = v.as_str() else {
            return Err(format!("{v:?}"));
        };
        let norm = raw.trim().to_ascii_lowercase().replace('-', "_");
        match norm.as_str() {
            "hex_flat" => Ok(Some(Self::HexFlat)),
            "keyway" => Ok(Some(Self::Keyway)),
            "cross_hole" => Ok(Some(Self::CrossHole)),
            "arbitrary" => Ok(Some(Self::Arbitrary)),
            "feature" => Ok(Some(Self::Feature)),
            _ => Err(raw.to_string()),
        }
    }
}

/// Axial tool-length touch-off reference for milling cutters (`tip` default | `ball_center`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum MillLengthRef {
    Tip,
    BallCenter,
}

impl MillLengthRef {
    pub(crate) fn as_str(self) -> &'static str {
        match self {
            Self::Tip => "tip",
            Self::BallCenter => "ball_center",
        }
    }

    pub(crate) fn header_label(self) -> &'static str {
        match self {
            Self::Tip => "TIP",
            Self::BallCenter => "BALL CENTER (+R)",
        }
    }
}

pub(crate) fn parse_length_ref(
    tool: &HashMap<String, EvalVal>,
) -> Result<Option<MillLengthRef>, String> {
    let Some(val) = tool.get("length_ref") else {
        return Ok(None);
    };
    let Some(raw) = val.as_str() else {
        return Err(format!("{val:?}"));
    };
    let norm = raw.trim().to_ascii_lowercase().replace('-', "_");
    match norm.as_str() {
        "tip" | "tool_tip" | "bottom" => Ok(Some(MillLengthRef::Tip)),
        "ball_center" | "ball_centre" => Ok(Some(MillLengthRef::BallCenter)),
        _ => Err(raw.to_string()),
    }
}

pub(crate) fn resolve_length_ref(tool: &HashMap<String, EvalVal>) -> MillLengthRef {
    parse_length_ref(tool).ok().flatten().unwrap_or(MillLengthRef::Tip)
}

/// Cutter radius compensation mode for 3-axis, 5-axis, & mill-turn milling (`cam` default | `wear` | `controller`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum MillCompMode {
    Cam,
    Wear,
    Controller,
}

impl MillCompMode {
    pub(crate) fn as_str(self) -> &'static str {
        match self {
            Self::Cam => "cam",
            Self::Wear => "wear",
            Self::Controller => "controller",
        }
    }
}

pub(crate) fn parse_mill_comp_mode(val: Option<&EvalVal>) -> Result<Option<MillCompMode>, String> {
    let Some(v) = val else {
        return Ok(None);
    };
    let Some(raw) = v.as_str() else {
        return Err(format!("{v:?}"));
    };
    let norm = raw.trim().to_ascii_lowercase().replace('-', "_");
    match norm.as_str() {
        "cam" | "computer" | "g40" => Ok(Some(MillCompMode::Cam)),
        "wear" => Ok(Some(MillCompMode::Wear)),
        "controller" | "control" | "crc" => Ok(Some(MillCompMode::Controller)),
        _ => Err(raw.to_string()),
    }
}

pub(crate) fn resolve_mill_comp_mode(
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
) -> MillCompMode {
    parse_mill_comp_mode(op.fields.get("comp_mode"))
        .ok()
        .flatten()
        .or_else(|| parse_mill_comp_mode(tool.get("comp_mode")).ok().flatten())
        .unwrap_or(MillCompMode::Cam)
}

/// C-axis phase synchronization mode for `part_transfer`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum PartTransferCPhaseSync {
    Auto,
    On,
    Off,
}

pub(crate) fn parse_c_phase_sync(val: Option<&EvalVal>) -> Result<Option<PartTransferCPhaseSync>, String> {
    let Some(v) = val else {
        return Ok(None);
    };
    if let Some(b) = v.as_bool() {
        return Ok(Some(if b {
            PartTransferCPhaseSync::On
        } else {
            PartTransferCPhaseSync::Off
        }));
    }
    if let Some(raw) = v.as_str() {
        let norm = raw.trim().to_ascii_lowercase().replace('-', "_");
        return match norm.as_str() {
            "auto" => Ok(Some(PartTransferCPhaseSync::Auto)),
            "true" | "on" => Ok(Some(PartTransferCPhaseSync::On)),
            "false" | "off" => Ok(Some(PartTransferCPhaseSync::Off)),
            _ => Err(raw.to_string()),
        };
    }
    Err(format!("{v:?}"))
}

/// Sub-spindle seating mode for `part_transfer`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum PartTransferSeatMode {
    GripLen,
    ShoulderSeat,
}

impl PartTransferSeatMode {
    pub(crate) fn header_label(self) -> &'static str {
        match self {
            Self::GripLen => "GRIP_LEN",
            Self::ShoulderSeat => "SHOULDER_SEAT",
        }
    }
}

pub(crate) fn parse_seat_mode(val: Option<&EvalVal>) -> Result<Option<PartTransferSeatMode>, String> {
    let Some(v) = val else {
        return Ok(None);
    };
    let Some(raw) = v.as_str() else {
        return Err(format!("{v:?}"));
    };
    let norm = raw.trim().to_ascii_lowercase().replace('-', "_");
    match norm.as_str() {
        "grip_len" | "grip" => Ok(Some(PartTransferSeatMode::GripLen)),
        "shoulder_seat" | "shoulder" => Ok(Some(PartTransferSeatMode::ShoulderSeat)),
        _ => Err(raw.to_string()),
    }
}

/// Returns `true` when a mill-turn program uses any explicit Phase 2 referencing feature
/// (so legacy mill-turn programs remain 100% byte-identical for golden regression tests).
pub(crate) fn program_uses_millturn_referencing(prog: &ExpandedProgram) -> bool {
    for tf in prog.tools.values() {
        if tf.contains_key("sub_spindle_offset")
            || tf.contains_key("ref_edge")
            || tf.contains_key("depth_ref")
            || tf.contains_key("comp_mode")
            || tf.contains_key("second_offset")
        {
            return true;
        }
        if let Some(ms) = tf.get("mounting").and_then(EvalVal::as_str) {
            if MillTurnToolMounting::parse(ms).is_ok_and(MillTurnToolMounting::is_phase2_explicit) {
                return true;
            }
        }
        if matches!(
            tf.get("type").and_then(EvalVal::as_str),
            Some("bar_stop" | "touch_probe")
        ) {
            return true;
        }
    }
    for setup in &prog.setups {
        if setup.datum.contains_key("c_zero")
            || setup.datum.contains_key("z_zero")
            || setup.datum.contains_key("z0")
        {
            return true;
        }
        for st in &setup.steps {
            for op in &st.ops {
                if matches!(
                    op.kind.as_str(),
                    "bar_stop" | "locate_datum" | "check_tool"
                ) {
                    return true;
                }
                if op.fields.contains_key("comp_mode") || op.fields.contains_key("depth_ref") {
                    return true;
                }
                if op.kind == "part_transfer"
                    && (op.fields.contains_key("sub_work_offset")
                        || op.fields.contains_key("c_phase_sync")
                        || op.fields.contains_key("seat_mode"))
                {
                    return true;
                }
            }
        }
    }
    false
}

/// 5-Axis setup datum anchoring convention (`work_offset` default | `trunnion_center`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Mill5DatumAnchor {
    WorkOffset,
    TrunnionCenter,
}

impl Mill5DatumAnchor {
    #[allow(dead_code)]
    pub(crate) fn as_str(self) -> &'static str {
        match self {
            Self::WorkOffset => "work_offset",
            Self::TrunnionCenter => "trunnion_center",
        }
    }

    pub(crate) fn header_label(self) -> &'static str {
        match self {
            Self::WorkOffset => "WORK OFFSET",
            Self::TrunnionCenter => "TRUNNION CENTER",
        }
    }
}

pub(crate) fn parse_datum_anchor(
    setup: &ExpandedSetup,
) -> Result<Option<Mill5DatumAnchor>, String> {
    let Some(val) = setup.datum.get("anchor") else {
        return Ok(None);
    };
    let Some(raw) = val.as_str() else {
        return Err(format!("{val:?}"));
    };
    let norm = raw.trim().to_ascii_lowercase().replace('-', "_");
    match norm.as_str() {
        "work_offset" | "wcs" => Ok(Some(Mill5DatumAnchor::WorkOffset)),
        "trunnion_center" | "trunnion_centre" | "table_center" => {
            Ok(Some(Mill5DatumAnchor::TrunnionCenter))
        }
        _ => Err(raw.to_string()),
    }
}

pub(crate) fn resolve_datum_anchor(setup: &ExpandedSetup) -> Mill5DatumAnchor {
    parse_datum_anchor(setup)
        .ok()
        .flatten()
        .unwrap_or(Mill5DatumAnchor::WorkOffset)
}

/// Returns `true` when a 3-axis or 5-axis milling program explicitly uses any Phase 3 referencing
/// feature (so legacy golden programs without these features remain 100% byte-identical).
pub(crate) fn program_uses_mill_referencing(prog: &ExpandedProgram) -> bool {
    for tf in prog.tools.values() {
        if tf.contains_key("length_ref")
            || tf.contains_key("comp_mode")
            || tf.contains_key("depth_ref")
        {
            return true;
        }
    }
    for setup in &prog.setups {
        if setup.datum.contains_key("anchor") {
            return true;
        }
        for st in &setup.steps {
            for op in &st.ops {
                if op.kind == "check_tool" || op.kind == "probe_adjust" {
                    return true;
                }
                if prog.flavor == "mill_5axis" && op.kind == "locate_datum" {
                    return true;
                }
                if op.fields.contains_key("comp_mode") || op.fields.contains_key("depth_ref") {
                    return true;
                }
            }
        }
    }
    false
}

/// Which physical piece of material a subsequent lathe setup continues on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum LatheWorkpieceMode {
    /// Carry over the parted-off (or machined) workpiece from `from_setup` (default on Setup 2+).
    Parted,
    /// Start from fresh raw bar stock defined in `stock { ... }` (e.g. bar pull / next component).
    Stock,
    /// Continue on the remaining bar stub still clamped in the chuck behind the parting kerf.
    RemainingStock,
}

impl LatheWorkpieceMode {
    pub(crate) fn as_str(self) -> &'static str {
        match self {
            Self::Parted => "parted",
            Self::Stock => "stock",
            Self::RemainingStock => "remaining_stock",
        }
    }
}

/// Parse an explicit `workholding.workpiece` value on a lathe setup.
/// Returns `Ok(None)` when omitted, `Ok(Some(mode))` when valid, or `Err(raw)` when invalid.
pub(crate) fn parse_lathe_workpiece_mode(
    setup: &ExpandedSetup,
) -> Result<Option<LatheWorkpieceMode>, String> {
    let Some(val) = setup.workholding.get("workpiece") else {
        return Ok(None);
    };
    let Some(raw) = val.as_str() else {
        return Err(format!("{val:?}"));
    };
    let norm = raw.trim().to_ascii_lowercase().replace('-', "_");
    match norm.as_str() {
        "parted" | "parted_part" | "parted_material" | "part" => {
            Ok(Some(LatheWorkpieceMode::Parted))
        }
        "stock" | "raw_stock" | "fresh_stock" | "bar_stock" => {
            Ok(Some(LatheWorkpieceMode::Stock))
        }
        "remaining_stock" | "remaining_bar" | "bar_remnant" | "remnant" => {
            Ok(Some(LatheWorkpieceMode::RemainingStock))
        }
        _ => Err(raw.to_string()),
    }
}

/// Resolve the effective lathe workpiece mode for a setup (defaults to `Stock` on Setup 1,
/// and `Parted` on Setup 2+).
pub(crate) fn resolve_lathe_workpiece_mode(setup: &ExpandedSetup) -> LatheWorkpieceMode {
    match parse_lathe_workpiece_mode(setup) {
        Ok(Some(m)) => m,
        _ => {
            if setup.index <= 1 {
                LatheWorkpieceMode::Stock
            } else {
                LatheWorkpieceMode::Parted
            }
        }
    }
}

/// Whether a lathe setup flips the workpiece end-for-end (180°) relative to the prior setup.
pub(crate) fn lathe_setup_flipped(setup: &ExpandedSetup) -> bool {
    if matches!(
        parse_lathe_workpiece_mode(setup),
        Ok(Some(LatheWorkpieceMode::Stock | LatheWorkpieceMode::RemainingStock))
    ) {
        return false;
    }
    if let Some(b) = setup.workholding.get("flipped").and_then(EvalVal::as_bool) {
        return b;
    }
    if let Some(fl) = setup.workholding.get("flip").and_then(EvalVal::as_str) {
        let norm = fl.trim().to_ascii_lowercase();
        if matches!(norm.as_str(), "none" | "same" | "keep" | "false" | "") {
            return false;
        }
        return true;
    }
    setup.index > 1
}

/// Infer the finished axial flip length `L_fin` (mm) between `prev_setup` and `cur_setup`
/// such that `z_prev = -L_fin - z_cur` (i.e. `cur_setup`'s Z=0 finished front face lies at
/// `z_prev = -L_fin`).
pub(crate) fn infer_lathe_flip_length(
    prog: &ExpandedProgram,
    prev_setup: &ExpandedSetup,
    cur_setup: &ExpandedSetup,
) -> Option<f64> {
    infer_lathe_flip_length_declared(prog, prev_setup, cur_setup)
        .or_else(|| lathe_flip_length_fallback(prog, prev_setup, cur_setup))
}

/// Facing allowance (`from_z - to_z`) of the setup's `face` ops, taken off a carried length.
fn lathe_flip_face_allowance(cur_setup: &ExpandedSetup) -> f64 {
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
    match (op2_face_from, op2_face_to) {
        (Some(f), Some(t)) if f > t => f - t,
        _ => 0.0,
    }
}

/// The flip length from what the program states: `part_length`, the previous setup's `part_off`,
/// or this setup's jaw face and grip. `None` when only a guess is left, so a caller that tracks
/// the carried part (the simulator) can use that before [`lathe_flip_length_fallback`].
pub(crate) fn infer_lathe_flip_length_declared(
    prog: &ExpandedProgram,
    prev_setup: &ExpandedSetup,
    cur_setup: &ExpandedSetup,
) -> Option<f64> {
    let op2_face_alw = lathe_flip_face_allowance(cur_setup);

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

    None
}

/// Last-resort flip length when nothing declares it: the stock length, the previous setup's
/// workholding envelope, or the bar stick-out.
pub(crate) fn lathe_flip_length_fallback(
    prog: &ExpandedProgram,
    prev_setup: &ExpandedSetup,
    cur_setup: &ExpandedSetup,
) -> Option<f64> {
    let op2_face_alw = lathe_flip_face_allowance(cur_setup);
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
        .or_else(|| q_val(prog.stock.get("length"), &[Dimension::Length]))
        .or_else(|| q_val(prog.stock.get("thickness"), &[Dimension::Length]))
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

    /// Maximum existing bore diameter across axial range `[z_a, z_b]`.
    fn max_dia_on_range(&self, z_a: f64, z_b: f64) -> f64 {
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

        let mut max_d = self.base_dia;
        for &z in &pts {
            max_d = max_d.max(self.dia_at_z(z));
        }
        for w in pts.windows(2) {
            let mid = 0.5 * (w[0] + w[1]);
            max_d = max_d.max(self.dia_at_z(mid));
        }
        max_d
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

    /// Map bore segments from Op 1 front-face datum (`[-L, 0]`) to a flipped back-datum / jaw-stop
    /// setup (`[0, +L]`) where Op 1's `Z = 0` front face seats against Op 2's `Z = 0` jaw stop (`z_new = -z_old`).
    fn flip_to_back_datum(&self) -> Self {
        let cuts = self
            .cuts
            .iter()
            .map(|seg| BoreSegment {
                z_lo: -seg.z_hi,
                z_hi: -seg.z_lo,
                dia_at_lo: seg.dia_at_hi,
                dia_at_hi: seg.dia_at_lo,
            })
            .collect();
        Self {
            base_dia: self.base_dia,
            cuts,
        }
    }

    /// Retain only bore segments that extended deeper than `remnant_face_z` (behind the parting kerf)
    /// and re-zero them so `remnant_face_z` becomes `Z = 0` in the next setup.
    fn shift_for_remaining_bar(&self, remnant_face_z: f64) -> Self {
        let cuts = self
            .cuts
            .iter()
            .filter_map(|seg| {
                if seg.z_lo >= remnant_face_z - 1e-6 {
                    return None;
                }
                let clipped_hi = seg.z_hi.min(remnant_face_z);
                Some(BoreSegment {
                    z_lo: seg.z_lo - remnant_face_z,
                    z_hi: clipped_hi - remnant_face_z,
                    dia_at_lo: seg.dia_at_lo,
                    dia_at_hi: seg.dia_at_hi,
                })
            })
            .collect();
        Self {
            base_dia: self.base_dia,
            cuts,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum SignRule {
    Any,
    NonNeg,
    Positive,
}

fn expected_unit_label(allowed: &[Dimension]) -> &'static str {
    if allowed.contains(&Dimension::SpindleSpeed) && allowed.contains(&Dimension::SurfaceSpeed) {
        "'rpm' or 'm/min'"
    } else if allowed.contains(&Dimension::SpindleSpeed) {
        "'rpm'"
    } else if allowed.contains(&Dimension::FeedPerRev) && allowed.contains(&Dimension::FeedPerMin) {
        "'mm/rev' or 'mm/min'"
    } else if allowed.contains(&Dimension::Percent) && allowed.contains(&Dimension::Length) {
        "'%' or 'mm'"
    } else if allowed.contains(&Dimension::Percent) {
        "'%'"
    } else if allowed.contains(&Dimension::Angle) {
        "'deg'"
    } else if allowed.contains(&Dimension::Diameter) {
        "'mm' or 'dia ... mm'"
    } else {
        "'mm'"
    }
}

#[allow(clippy::too_many_arguments)]
fn check_qty_unit_and_sign(
    val: &EvalVal,
    allowed: &[Dimension],
    sign: SignRule,
    field_label: &str,
    span: Option<crate::diagnostics::SourceSpan>,
    s_title: Option<&str>,
    st_title: Option<&str>,
    report: &mut ValidationReport,
) -> Option<f64> {
    let Some(q) = val.as_qty() else {
        report.add_error(
            "CNC-U01",
            "unit_mismatch",
            format!(
                "Field '{field_label}' requires a numeric value with unit {}, got non-numeric value.",
                expected_unit_label(allowed)
            ),
            span,
            s_title,
            st_title,
            Some("Specify an explicit physical unit (e.g. mm, rpm, m/min, mm/min, mm/rev, deg, %)."),
        );
        return None;
    };
    if !allowed.contains(&q.dimension) {
        report.add_error(
            "CNC-U01",
            "unit_mismatch",
            format!(
                "Field '{field_label}' requires unit {}, got '{q}' (missing or incompatible unit).",
                expected_unit_label(allowed)
            ),
            span,
            s_title,
            st_title,
            Some("Add the explicit physical unit so safety limits and cutting parameters are never misinterpreted."),
        );
        return None;
    }
    if !q.value.is_finite() {
        report.add_error(
            "CNC-U03",
            "invalid_numeric_value",
            format!("Field '{field_label}' must be a finite number."),
            span,
            s_title,
            st_title,
            None,
        );
        return None;
    }
    match sign {
        SignRule::Positive if q.value <= 0.0 => {
            report.add_error(
                "CNC-U03",
                "non_positive_value",
                format!("Field '{field_label}' ({q}) must be strictly positive (> 0)."),
                span,
                s_title,
                st_title,
                None,
            );
            return None;
        }
        SignRule::NonNeg if q.value < -1e-9 => {
            report.add_error(
                "CNC-U04",
                "negative_value",
                format!("Field '{field_label}' ({q}) cannot be negative."),
                span,
                s_title,
                st_title,
                None,
            );
            return None;
        }
        _ => {}
    }
    Some(q.value)
}

fn levenshtein_ascii(a: &str, b: &str) -> usize {
    let ab = a.as_bytes();
    let bb = b.as_bytes();
    let mut prev: Vec<usize> = (0..=bb.len()).collect();
    let mut curr = vec![0usize; bb.len() + 1];
    for (i, &ca) in ab.iter().enumerate() {
        curr[0] = i + 1;
        for (j, &cb) in bb.iter().enumerate() {
            let cost = usize::from(!ca.eq_ignore_ascii_case(&cb));
            curr[j + 1] = (prev[j + 1] + 1).min(curr[j] + 1).min(prev[j] + cost);
        }
        std::mem::swap(&mut prev, &mut curr);
    }
    prev[bb.len()]
}

fn closest_allowed_keys<'a>(query: &str, allowed: &[&'a str], max_results: usize) -> Vec<&'a str> {
    let max_dist = match query.len() {
        0..=2 => 1,
        3..=5 => 2,
        _ => 3,
    };
    let mut hits: Vec<(usize, &'a str)> = allowed
        .iter()
        .copied()
        .filter_map(|cand| {
            let d = levenshtein_ascii(query, cand);
            (d <= max_dist).then_some((d, cand))
        })
        .collect();
    hits.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.cmp(b.1)));
    hits.into_iter().take(max_results).map(|(_, s)| s).collect()
}

fn synonym_key_hint(context_label: &str, key: &str, allowed: &[&str]) -> Option<String> {
    match key {
        "doc" | "depth_of_cut" if allowed.contains(&"step_down") => {
            return Some("Use `step_down:` on milling operations (`doc:` is used on lathe turning ops).".into());
        }
        "step_down" if allowed.contains(&"doc") => {
            return Some("Use `doc:` on lathe turning operations (`step_down:` is used on milling ops).".into());
        }
        "boundary" | "boundaries" if allowed.contains(&"contour") => {
            return Some("Use `contour:` (or `contours: [...]`) on profile and chamfer operations.".into());
        }
        "z_top" | "z_bottom" | "depth" if allowed.contains(&"from_z") && allowed.contains(&"to_z") => {
            return Some("Facing operations use `from_z:` and `to_z:` (e.g. `from_z: 1.5mm, to_z: 0mm`).".into());
        }
        "depth" if context_label == "operation 'edge_break'" => {
            return Some("Chamfer `edge_break` uses `size:` (e.g. `size: 0.5mm`) and `z_face:`.".into());
        }
        "point_angle" | "tip_angle" if allowed.contains(&"angle") => {
            return Some("Use `angle:` for drill, spot-drill, or chamfer included tip angle (e.g. `angle: 118deg`).".into());
        }
        "jaw_grip_length" if allowed.contains(&"grip_len") => {
            return Some("Use `grip_len:` for chuck jaw grip length (e.g. `grip_len: 25mm`).".into());
        }
        "sub_chuck" if allowed.contains(&"sub_spindle") => {
            return Some("Use `sub_spindle:` and `sub_jaw_face_z:` for sub-spindle workholding.".into());
        }
        _ => {}
    }
    let near = closest_allowed_keys(key, allowed, 3);
    if !near.is_empty() {
        let quoted: Vec<String> = near.iter().map(|s| format!("`{s}`")).collect();
        return Some(format!("Did you mean {}?", quoted.join(", ")));
    }
    if allowed.len() <= 14 {
        Some(format!("Allowed keys in {context_label}: {}.", allowed.join(", ")))
    } else {
        Some(format!(
            "Check spelling; allowed keys in {context_label} include: {}, ...",
            allowed[..12].join(", ")
        ))
    }
}

fn check_unknown_keys(
    fields: &HashMap<String, EvalVal>,
    allowed: &[&str],
    context_label: &str,
    span: Option<crate::diagnostics::SourceSpan>,
    s_title: Option<&str>,
    st_title: Option<&str>,
    report: &mut ValidationReport,
) {
    let mut keys: Vec<&String> = fields.keys().collect();
    keys.sort();
    for k in keys {
        if k.starts_with('_') {
            continue;
        }
        if !allowed.contains(&k.as_str()) {
            let eff_span = crate::expander::field_span(fields, k).or(span);
            let hint = synonym_key_hint(context_label, k, allowed);
            report.add_error(
                "CNC-U00",
                "unknown_parameter",
                format!("Unknown parameter '{k}' in {context_label}."),
                eff_span,
                s_title,
                st_title,
                hint.as_deref(),
            );
        }
    }
}

fn validate_op_unknown_keys(
    op: &ExpandedOp,
    s_title: &str,
    st_title: &str,
    report: &mut ValidationReport,
) {
    if let Some(allowed) = allowed_op_keys(&op.kind) {
        check_unknown_keys(
            &op.fields,
            allowed,
            &format!("operation '{}'", op.kind),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            report,
        );
    }
    // Guard against conflicting explicit `depth` and `z_bottom` on the same operation
    if let (Some(d_q), Some(zb_q)) = (
        op.fields.get("depth").and_then(EvalVal::as_qty),
        op.fields.get("z_bottom").and_then(EvalVal::as_qty),
    ) {
        if d_q.dimension == Dimension::Length && zb_q.dimension == Dimension::Length {
            let zt = op
                .fields
                .get("z_top")
                .or_else(|| op.fields.get("z_start"))
                .and_then(EvalVal::as_qty)
                .filter(|q| q.dimension == Dimension::Length)
                .map(|q| q.value)
                .unwrap_or(0.0);
            let implied_zb = zt - d_q.value.abs();
            if (implied_zb - zb_q.value).abs() > 1e-3 {
                report.add_error(
                    "CNC-U12",
                    "conflicting_depth_and_z_bottom",
                    format!(
                        "Operation '{}' specifies conflicting `depth: {:.3}mm` (implies z_bottom {:.3}mm from z_top {:.3}mm) and `z_bottom: {:.3}mm`.",
                        op.kind, d_q.value, implied_zb, zt, zb_q.value
                    ),
                    crate::expander::field_span(&op.fields, "z_bottom").or(Some(op.span)),
                    Some(s_title),
                    Some(st_title),
                    Some("Specify either `depth` or `z_bottom` (not conflicting values)."),
                );
            }
        }
    }
}

fn validate_datum_pickup_method(
    prog: &ExpandedProgram,
    op: &ExpandedOp,
    s_title: &str,
    st_title: &str,
    report: &mut ValidationReport,
) {
    if let Some(mv) = op.fields.get("method") {
        let ms = mv.as_str().map(|s| s.trim().to_ascii_lowercase());
        match ms.as_deref() {
            Some(v) if crate::compiler_mill3::DATUM_PICKUP_METHODS.contains(&v) => {
                if v == "probe" && crate::compiler_mill3::first_touch_probe_tool(prog).is_none() {
                    report.add_error(
                        "CNC-U10",
                        "probe_pickup_requires_touch_probe",
                        format!(
                            "{}.method is set to 'probe', but no tool with `type: touch_probe` is declared in `tools {{ ... }}`.",
                            op.kind
                        ),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some("Declare a touch probe tool (e.g. `tool probe_3d { type: touch_probe, stylus_dia: 6mm, reach: 50mm }`) in `tools { ... }`, or set `method: auto` / `guided_macro` / `manual`."),
                    );
                }
            }
            _ => {
                let shown = mv.as_str().unwrap_or("<non-string>");
                report.add_error(
                    "CNC-U00",
                    "invalid_datum_pickup_method",
                    format!(
                        "Unknown {}.method '{shown}'. Expected one of: auto, guided_macro, manual, probe.",
                        op.kind
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Set `method: auto`, `guided_macro`, `manual`, or `probe`."),
                );
            }
        }
    }
}

fn validate_blocks_and_tools(
    prog: &ExpandedProgram,
    machine: Option<&crate::machines::MachineProfile>,
    report: &mut ValidationReport,
) {
    // 1. Validate stock block keys & units
    check_unknown_keys(&prog.stock, STOCK_ALLOWED_KEYS, "stock block", None, None, None, report);
    if let Some(EvalVal::Tuple(t)) = prog.stock.get("size") {
        for (idx, item) in t.iter().enumerate() {
            check_qty_unit_and_sign(
                item,
                &[Dimension::Length],
                SignRule::Positive,
                &format!("stock.size[{idx}]"),
                None,
                None,
                None,
                report,
            );
        }
    }
    for (k, allowed, sign) in [
        ("dia", &[Dimension::Length, Dimension::Diameter][..], SignRule::Positive),
        ("od", &[Dimension::Length, Dimension::Diameter][..], SignRule::Positive),
        ("across_flats", &[Dimension::Length, Dimension::Diameter][..], SignRule::Positive),
        ("across_corners", &[Dimension::Length, Dimension::Diameter][..], SignRule::Positive),
        ("id", &[Dimension::Length, Dimension::Diameter][..], SignRule::NonNeg),
        ("pre_bore", &[Dimension::Length, Dimension::Diameter][..], SignRule::NonNeg),
        ("bore", &[Dimension::Length, Dimension::Diameter][..], SignRule::NonNeg),
        ("stick_out", &[Dimension::Length][..], SignRule::Positive),
        ("length", &[Dimension::Length][..], SignRule::Positive),
        ("height", &[Dimension::Length][..], SignRule::Positive),
        ("thickness", &[Dimension::Length][..], SignRule::Positive),
        ("part_length", &[Dimension::Length][..], SignRule::Positive),
        ("dovetail_height", &[Dimension::Length][..], SignRule::Positive),
        ("dovetail_angle", &[Dimension::Angle][..], SignRule::Positive),
        ("allowance", &[Dimension::Length][..], SignRule::NonNeg),
        ("allowance_face", &[Dimension::Length][..], SignRule::NonNeg),
        ("allowance_top", &[Dimension::Length][..], SignRule::NonNeg),
        ("top_z", &[Dimension::Length][..], SignRule::Any),
    ] {
        if let Some(v) = prog.stock.get(k) {
            check_qty_unit_and_sign(v, allowed, sign, &format!("stock.{k}"), None, None, None, report);
        }
    }
    if let Some(pm_val) = prog.stock.get("pre_machined") {
        if let Err(bad_tokens) = crate::datum_frame::parse_pre_machined_val(pm_val) {
            report.add_error(
                "CNC-M15",
                "invalid_pre_machined",
                format!(
                    "stock.pre_machined contains unrecognized face(s): {}. Expected true/false, all, xy/sides, or faces from: left (-x/x_min), right (+x/x_max), front (-y/y_min), rear/back (+y/y_max), top (+z/z_max), bottom (-z/z_min).",
                    bad_tokens.join(", ")
                ),
                None,
                None,
                None,
                Some("Example: `stock { form: block, size: (120mm, 80mm, 25mm), pre_machined: [left, front] }` or `pre_machined: all`."),
            );
        }
    }

    // 2. Validate machine block keys & units
    check_unknown_keys(&prog.machine, MACHINE_ALLOWED_KEYS, "machine block", None, None, None, report);
    for (k, allowed, sign) in [
        ("clearance_sphere_rad", &[Dimension::Length][..], SignRule::Positive),
        ("chuck_dia", &[Dimension::Length, Dimension::Diameter][..], SignRule::Positive),
        ("trunnion_dia", &[Dimension::Length, Dimension::Diameter][..], SignRule::Positive),
        ("spindle_power_kw", &[Dimension::Count][..], SignRule::Positive),
        ("base_rpm", &[Dimension::SpindleSpeed, Dimension::Count][..], SignRule::Positive),
        ("max_torque_nm", &[Dimension::Count][..], SignRule::Positive),
    ] {
        if let Some(v) = prog.machine.get(k) {
            check_qty_unit_and_sign(v, allowed, sign, &format!("machine.{k}"), None, None, None, report);
        }
    }
    for key in ["turret", "turret_position"] {
        if let Some(v) = prog.machine.get(key) {
            let s = v.as_str().unwrap_or("");
            if let Err(msg) = turning_geom::TurretPosition::parse(s) {
                report.add_error(
                    "CNC-U00",
                    "invalid_machine_turret",
                    format!("machine.{key}: {msg}"),
                    None,
                    None,
                    None,
                    Some("Use `turret: rear_slant` (standard slant-bed CNC lathe) or `turret: front_flat`."),
                );
            }
        }
    }
    for key in ["tool_mounting", "default_tool_mounting"] {
        if let Some(v) = prog.machine.get(key) {
            let s = v.as_str().unwrap_or("");
            if let Err(msg) = turning_geom::ToolMounting::parse(s) {
                report.add_error(
                    "CNC-U00",
                    "invalid_machine_tool_mounting",
                    format!("machine.{key}: {msg}"),
                    None,
                    None,
                    None,
                    Some("Use `tool_mounting: inverted` (insert rake face down, M03 on rear slant-bed) or `tool_mounting: upright` (insert rake face up, M04 on rear slant-bed)."),
                );
            }
        }
    }
    for key in ["headstock", "headstock_side"] {
        if let Some(v) = prog.machine.get(key) {
            let s = v.as_str().unwrap_or("");
            if let Err(msg) = turning_geom::HeadstockSide::parse(s) {
                report.add_error(
                    "CNC-U00",
                    "invalid_machine_headstock",
                    format!("machine.{key}: {msg}"),
                    None,
                    None,
                    None,
                    Some("Use `headstock: left` (standard chuck on -Z) or `headstock: right`."),
                );
            }
        }
    }
    for key in ["tailstock", "tailstock_mode"] {
        if let Some(v) = prog.machine.get(key) {
            let s = v.as_str().unwrap_or("");
            if let Err(msg) = turning_geom::TailstockMode::parse(s) {
                report.add_error(
                    "CNC-U00",
                    "invalid_machine_tailstock",
                    format!("machine.{key}: {msg}"),
                    None,
                    None,
                    None,
                    Some("Use `tailstock: programmable`, `tailstock: manual`, or `tailstock: none`."),
                );
            }
        }
    }

    // 3. Validate all tool declarations (unknown keys, tool type, dimensional units & bounds)
    let mut tool_names: Vec<&String> = prog.tools.keys().collect();
    tool_names.sort();
    let default_max_station: usize = if prog.flavor == "lathe" { 99 } else { 999 };
    let machine_tool_cap = machine.and_then(|m| m.kinematics.tool_capacity).map(|c| c as usize);
    let max_station_num: usize = machine_tool_cap
        .map(|c| c.min(default_max_station))
        .unwrap_or(default_max_station);
    let max_offset_num: usize = default_max_station;
    let is_milling = matches!(prog.flavor.as_str(), "mill_3axis" | "mill_5axis");
    if let Some(cap) = machine_tool_cap {
        if is_milling && prog.tools.len() > cap {
            let m_name = machine.map(|m| m.name.as_str()).unwrap_or("machine");
            report.add_error(
                "CNC-T13",
                "tool_capacity_exceeded",
                format!(
                    "Program declares {} tools, exceeding {m_name} ATC magazine capacity ({cap} pockets).",
                    prog.tools.len()
                ),
                None,
                None,
                None,
                Some("Reduce the number of tools in `tools { ... }` or select a machine with a larger ATC magazine."),
            );
        }
    }
    let mut seen_explicit_stations: HashMap<(usize, usize), String> = HashMap::new();
    let mut seen_explicit_pockets: HashMap<usize, String> = HashMap::new();
    for tname in tool_names {
        let tf = &prog.tools[tname];
        check_unknown_keys(tf, TOOL_ALLOWED_KEYS, &format!("tool '{tname}'"), None, None, None, report);
        if let Some(rv) = tf.get("referenced") {
            if rv.as_bool().is_none() {
                report.add_error(
                    "CNC-T12",
                    "invalid_tool_referenced",
                    format!("Tool '{tname}'.referenced must be a boolean ('true' or 'false')."),
                    None,
                    None,
                    None,
                    Some("Set referenced: false to generate a one-time tool touch-off setup program, or referenced: true (default) if offsets are already set."),
                );
            }
        }
        // Validate explicit tool station/pocket/index and offset register assignments (CNC-T13)
        let mut resolved_num: Option<(&str, usize)> = None;
        for key in ["station", "pocket", "tool_number", "index"] {
            if let Some(val) = tf.get(key) {
                match val.as_qty() {
                    Some(q)
                        if q.dimension == Dimension::Count
                            && q.value >= 1.0
                            && q.value <= (max_station_num as f64)
                            && (q.value - q.value.round()).abs() < 1e-6 =>
                    {
                        let n = q.value.round() as usize;
                        if let Some((prev_k, prev_n)) = resolved_num {
                            if prev_n != n {
                                report.add_error(
                                    "CNC-T13",
                                    "conflicting_tool_number",
                                    format!(
                                        "Tool '{tname}' declares conflicting tool numbers: {prev_k}={prev_n} vs {key}={n}."
                                    ),
                                    None,
                                    None,
                                    None,
                                    Some("Specify only one tool number key (e.g. `station: 5` on lathes or `pocket: 5` on mills)."),
                                );
                            }
                        } else {
                            resolved_num = Some((key, n));
                        }
                    }
                    _ => {
                        report.add_error(
                            "CNC-T13",
                            "invalid_tool_number",
                            format!(
                                "Tool '{tname}'.{key} must be a whole integer between 1 and {max_station_num}."
                            ),
                            None,
                            None,
                            None,
                            Some("Use a positive integer station/pocket number matching the machine magazine or turret (e.g. `station: 5`)."),
                        );
                    }
                }
            }
        }
        let mut resolved_h: Option<(&str, usize)> = None;
        for key in ["offset", "h_offset", "d_offset"] {
            if let Some(val) = tf.get(key) {
                match val.as_qty() {
                    Some(q)
                        if q.dimension == Dimension::Count
                            && q.value >= 1.0
                            && q.value <= (max_offset_num as f64)
                            && (q.value - q.value.round()).abs() < 1e-6 =>
                    {
                        let n = q.value.round() as usize;
                        if key != "d_offset" {
                            if let Some((prev_k, prev_n)) = resolved_h {
                                if prev_n != n {
                                    report.add_error(
                                        "CNC-T13",
                                        "conflicting_tool_offset",
                                        format!(
                                            "Tool '{tname}' declares conflicting offset registers: {prev_k}={prev_n} vs {key}={n}."
                                        ),
                                        None,
                                        None,
                                        None,
                                        Some("Use a single offset key (`offset: N` or `h_offset: N`)."),
                                    );
                                }
                            } else {
                                resolved_h = Some((key, n));
                            }
                        }
                    }
                    _ => {
                        report.add_error(
                            "CNC-T13",
                            "invalid_tool_offset",
                            format!(
                                "Tool '{tname}'.{key} must be a whole integer between 1 and {max_offset_num}."
                            ),
                            None,
                            None,
                            None,
                            Some("Use a positive integer offset register number (e.g. `offset: 12`)."),
                        );
                    }
                }
            }
        }
        if let Some((_, tnum)) = resolved_num {
            let eff_off = resolved_h.map(|(_, h)| h).unwrap_or(tnum);
            if is_milling {
                if let Some(prev_tool) = seen_explicit_pockets.insert(tnum, tname.clone()) {
                    report.add_error(
                        "CNC-T13",
                        "duplicate_tool_station",
                        format!(
                            "Tools '{prev_tool}' and '{tname}' both claim milling ATC pocket T{tnum:02} (each ATC pocket physically holds only one tool holder, even with distinct H/D offsets)."
                        ),
                        None,
                        None,
                        None,
                        Some("Assign each milling tool a unique physical ATC pocket number."),
                    );
                }
            } else if let Some(prev_tool) = seen_explicit_stations.insert((tnum, eff_off), tname.clone()) {
                report.add_error(
                    "CNC-T13",
                    "duplicate_tool_station",
                    format!(
                        "Tools '{prev_tool}' and '{tname}' both claim station/pocket T{tnum:02} with offset {eff_off:02}."
                    ),
                    None,
                    None,
                    None,
                    Some("Assign each tool its unique physical turret station or ATC pocket number (or distinct `offset` registers for a twin holder)."),
                );
            }
        }
        match tf.get("type").and_then(EvalVal::as_str) {
            Some(tt) if KNOWN_TOOL_TYPES.contains(&tt) => {}
            Some(other) => {
                report.add_error(
                    "CNC-U10",
                    "unknown_tool_type",
                    format!("Tool '{tname}' has unknown type '{other}'."),
                    None,
                    None,
                    None,
                    Some("Use a standard ClearNC tool type (e.g. flat_end_mill, twist_drill, rigid_tap, od_turn, id_bore, od_groove, od_thread, part_off)."),
                );
            }
            None => {
                report.add_error(
                    "CNC-U10",
                    "missing_tool_type",
                    format!("Tool '{tname}' must declare a valid 'type'."),
                    None,
                    None,
                    None,
                    None,
                );
            }
        }
        if let Some(mat_s) = tf.get("material").and_then(EvalVal::as_str) {
            let ml = mat_s.to_ascii_lowercase();
            if !matches!(
                ml.as_str(),
                "hss" | "high_speed_steel" | "hss_m2" | "m2" | "m2_hss" | "hss_bright"
                    | "hss_oxide" | "hss-oxide" | "steam_oxide" | "black_oxide" | "hss_black" | "coated_hss" | "hss_tin" | "hss_tiain"
                    | "hss_co" | "hss-co" | "hssco" | "cobalt" | "m35" | "m42"
                    | "carbide" | "solid_carbide" | "coated_carbide"
                    | "indexable" | "indexable_carbide" | "cbn" | "ceramic" | "pcd"
            ) {
                report.add_error(
                    "CNC-U10",
                    "invalid_tool_material",
                    format!(
                        "Tool '{tname}' has unknown material '{mat_s}' (expected one of: hss, hss_oxide, hss_co, carbide, coated_carbide, indexable, indexable_carbide, cbn, ceramic, pcd)."
                    ),
                    None,
                    None,
                    None,
                    Some("Set `material: hss_co`, `carbide`, `coated_carbide`, or `indexable`."),
                );
            }
        }
        if let Some(ct_s) = tf.get("coolant_type").and_then(EvalVal::as_str) {
            let cl = ct_s.to_ascii_lowercase();
            if !matches!(
                cl.as_str(),
                "external" | "flood" | "tsc" | "through_spindle" | "mql" | "mist" | "air" | "dry"
            ) {
                report.add_error(
                    "CNC-U10",
                    "invalid_tool_coolant_type",
                    format!(
                        "Tool '{tname}' has unknown coolant_type '{ct_s}' (expected one of: external, flood, tsc, through_spindle, mql, mist, air, dry)."
                    ),
                    None,
                    None,
                    None,
                    Some("Set `coolant_type: external` (flood) or `coolant_type: tsc` (through-spindle coolant)."),
                );
            }
        }
        for proto_key in ["probe_protocol", "macro_family"] {
            if let Some(pv) = tf.get(proto_key) {
                let ps = pv.as_str().map(|s| s.trim().to_ascii_lowercase());
                match ps.as_deref() {
                    Some(p) if crate::compiler_mill3::PROBE_PROTOCOLS.contains(&p) => {}
                    _ => {
                        let shown = pv.as_str().unwrap_or("<non-string>");
                        report.add_error(
                            "CNC-U10",
                            "invalid_probe_protocol",
                            format!(
                                "Tool '{tname}' has unknown {proto_key} '{shown}' (expected one of: auto, renishaw, mitsubishi, fanuc, haas, heidenhain, siemens)."
                            ),
                            None,
                            None,
                            None,
                            Some("Set `probe_protocol: \"auto\"` (or \"renishaw\", \"mitsubishi\", \"fanuc\", \"haas\", \"heidenhain\", \"siemens\")."),
                        );
                    }
                }
            }
        }
        for (k, allowed, sign) in [
            ("dia", &[Dimension::Length, Dimension::Diameter][..], SignRule::Positive),
            ("body_dia", &[Dimension::Length, Dimension::Diameter][..], SignRule::Positive),
            ("pilot_len", &[Dimension::Length][..], SignRule::Positive),
            ("tip_dia", &[Dimension::Length, Dimension::Diameter][..], SignRule::Positive),
            ("stylus_dia", &[Dimension::Length, Dimension::Diameter][..], SignRule::Positive),
            ("stylus_len", &[Dimension::Length][..], SignRule::Positive),
            ("length", &[Dimension::Length][..], SignRule::Positive),
            ("approach_feed", &[Dimension::FeedPerMin, Dimension::FeedPerRev][..], SignRule::Positive),
            ("measure_feed", &[Dimension::FeedPerMin, Dimension::FeedPerRev][..], SignRule::Positive),
            ("overtravel", &[Dimension::Length][..], SignRule::Positive),
            ("repeatability", &[Dimension::Length][..], SignRule::Positive),
            ("shank_dia", &[Dimension::Length, Dimension::Diameter][..], SignRule::Positive),
            ("neck_dia", &[Dimension::Length, Dimension::Diameter][..], SignRule::Positive),
            ("holder_dia", &[Dimension::Length, Dimension::Diameter][..], SignRule::Positive),
            ("min_bore", &[Dimension::Length, Dimension::Diameter][..], SignRule::Positive),
            ("max_dia", &[Dimension::Length, Dimension::Diameter][..], SignRule::Positive),
            ("flute_len", &[Dimension::Length][..], SignRule::Positive),
            ("cut_width", &[Dimension::Length][..], SignRule::Positive),
            ("thickness", &[Dimension::Length][..], SignRule::Positive),
            ("reach", &[Dimension::Length][..], SignRule::Positive),
            ("max_reach", &[Dimension::Length][..], SignRule::Positive),
            ("max_depth", &[Dimension::Length][..], SignRule::Positive),
            ("holder_len", &[Dimension::Length][..], SignRule::Positive),
            ("gauge_len", &[Dimension::Length][..], SignRule::Positive),
            ("width", &[Dimension::Length][..], SignRule::Positive),
            ("nose_rad", &[Dimension::Length][..], SignRule::NonNeg),
            ("tip_rad", &[Dimension::Length][..], SignRule::NonNeg),
            ("corner_rad", &[Dimension::Length][..], SignRule::NonNeg),
            ("corner_radius", &[Dimension::Length][..], SignRule::NonNeg),
            ("lead_chamfer", &[Dimension::Length][..], SignRule::NonNeg),
            ("angle", &[Dimension::Angle][..], SignRule::Positive),
            ("approach", &[Dimension::Angle][..], SignRule::Positive),
            ("lead_angle", &[Dimension::Angle][..], SignRule::Positive),
            ("max_step_over", &[Dimension::Percent][..], SignRule::Positive),
            ("max_doc", &[Dimension::Length][..], SignRule::Positive),
            ("max_fz", &[Dimension::FeedPerTooth, Dimension::Length][..], SignRule::Positive),
            ("max_feed", &[Dimension::FeedPerRev, Dimension::FeedPerMin, Dimension::FeedPerTooth][..], SignRule::Positive),
            ("vc_min", &[Dimension::SurfaceSpeed][..], SignRule::Positive),
            ("vc_max", &[Dimension::SurfaceSpeed][..], SignRule::Positive),
        ] {
            if let Some(v) = tf.get(k) {
                let checked = check_qty_unit_and_sign(
                    v,
                    allowed,
                    sign,
                    &format!("tool '{tname}'.{k}"),
                    None,
                    None,
                    None,
                    report,
                );
                if k == "angle" {
                    if let Some(deg) = checked {
                        if !(10.0..=179.0).contains(&deg) {
                            report.add_error(
                                "CNC-U03",
                                "invalid_tool_angle",
                                format!(
                                    "Tool '{tname}' included angle ({deg:.1}deg) is outside the physically valid range 10deg..=179deg."
                                ),
                                None,
                                None,
                                None,
                                Some("Specify a valid included cone/point angle (e.g. 60deg for ISO center drills, 90deg for spot drills/countersinks, 118deg or 135deg for twist drills)."),
                            );
                        }
                    }
                }
                if k == "approach" {
                    if let Some(deg) = checked {
                        if !(15.0..=165.0).contains(&deg) {
                            report.add_error(
                                "CNC-U03",
                                "invalid_approach_angle",
                                format!(
                                    "Tool '{tname}' approach angle ({deg:.1}deg) is outside the physically valid turning range 15deg..=165deg."
                                ),
                                None,
                                None,
                                None,
                                Some("Specify a valid ISO holder approach angle Kr between 15deg and 165deg (e.g. 95deg for PCLNR/CNMG, 93deg for MVJNR/VNMG, 45deg for chamfering)."),
                            );
                        }
                    }
                }
                if k == "lead_angle" {
                    if let Some(deg) = checked {
                        if !(5.0..=165.0).contains(&deg) {
                            report.add_error(
                                "CNC-U03",
                                "invalid_lead_angle",
                                format!(
                                    "Tool '{tname}' lead_angle ({deg:.1}deg) is outside the physically valid milling range 5deg..=165deg."
                                ),
                                None,
                                None,
                                None,
                                Some("Specify a valid face-mill entering/lead angle between 5deg and 165deg (e.g. 90deg for APMT square-shoulder, 45deg for octagonal/octomill, or 10deg–20deg for high-feed cutters)."),
                            );
                        }
                    }
                }
            }
        }
        if tf.get("type").and_then(EvalVal::as_str) == Some("center_drill") {
            if let (Some(pilot_d), Some(body_d)) = (
                q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter]),
                q_val(tf.get("body_dia"), &[Dimension::Length, Dimension::Diameter]),
            ) {
                if body_d <= pilot_d + 1e-6 {
                    report.add_error(
                        "CNC-U03",
                        "invalid_center_drill_geometry",
                        format!(
                            "Center drill '{tname}' body_dia ({body_d:.2}mm) must be larger than pilot dia ({pilot_d:.2}mm)."
                        ),
                        None,
                        None,
                        None,
                        Some("Set 'body_dia' to the larger shank/countersink body diameter (e.g. dia: 3.15mm, body_dia: 8mm for an ISO 3.15x8 center drill)."),
                    );
                }
            }
        }
        if matches!(
            tf.get("type").and_then(EvalVal::as_str),
            Some("t_slot_cutter" | "keyseat_cutter")
        ) {
            if let (Some(head_d), Some(neck_d)) = (
                q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter]),
                q_val(tf.get("neck_dia"), &[Dimension::Length, Dimension::Diameter]),
            ) {
                if neck_d >= head_d - 1e-6 {
                    report.add_error(
                        "CNC-U03",
                        "invalid_tslot_cutter_geometry",
                        format!(
                            "T-slot cutter '{tname}' neck_dia ({neck_d:.2}mm) must be strictly smaller than cutting head dia ({head_d:.2}mm)."
                        ),
                        None,
                        None,
                        None,
                        Some("Set `neck_dia` smaller than `dia` (e.g. dia: 18mm, neck_dia: 10mm, cut_width: 8mm)."),
                    );
                }
            }
        }
        if let Some(hv) = tf.get("hand") {
            let hs = hv.as_str().unwrap_or("");
            if TurningHand::parse(hs).is_err() {
                report.add_error(
                    "CNC-U00",
                    "invalid_tool_hand",
                    format!(
                        "Tool '{tname}' has unknown hand '{hs}'. Expected 'right', 'left', or 'neutral'."
                    ),
                    None,
                    None,
                    None,
                    Some("Set `hand: right`, `hand: left`, or `hand: neutral` so nose-radius compensation and insert clearance are computed accurately."),
                );
            }
        }
        if let Some(mv) = tf.get("mounting") {
            let ms = mv.as_str().unwrap_or("");
            if prog.flavor == "mill_turn" {
                if MillTurnToolMounting::parse(ms).is_err() {
                    report.add_error(
                        "CNC-U00",
                        "invalid_tool_mounting",
                        format!(
                            "Tool '{tname}' has unknown mill-turn mounting '{ms}'. Expected 'static_main', 'static_sub', 'axial', 'radial', 'sub_axial', 'b_axis', 'inverted', or 'upright'."
                        ),
                        None,
                        None,
                        None,
                        Some("Use `mounting: static_main | static_sub | axial | radial | sub_axial | b_axis` (or legacy `inverted | upright`)."),
                    );
                }
            } else if turning_geom::ToolMounting::parse(ms).is_err() {
                report.add_error(
                    "CNC-U00",
                    "invalid_tool_mounting",
                    format!(
                        "Tool '{tname}' has unknown mounting '{ms}'. Expected 'inverted' or 'upright'."
                    ),
                    None,
                    None,
                    None,
                    Some("Use `mounting: inverted` (standard rear slant-bed M03) or `mounting: upright`."),
                );
            }
        }
        if let Some(iv) = tf.get("insert") {
            let tool_type = tf.get("type").and_then(EvalVal::as_str).unwrap_or("");
            if matches!(tool_type, "od_turn" | "id_bore") {
                let ins_str = iv.as_str().unwrap_or("");
                if let Err(err_msg) = IsoInsertSpec::parse(ins_str) {
                    report.add_error(
                        "CNC-U00",
                        "invalid_turning_insert",
                        format!("Tool '{tname}' has invalid ISO turning insert designation: {err_msg}"),
                        None,
                        None,
                        None,
                        Some("Use a valid ISO 1832 turning insert designation such as \"CNMG120408\", \"DNMG150404\", \"VNMG160404\", or \"CCMT09T304\"."),
                    );
                }
            }
        }
        if let Some(pr) = tf.get("pitch_range") {
            match pr {
                EvalVal::Range(a, b) => {
                    check_qty_unit_and_sign(a, &[Dimension::Length], SignRule::Positive, &format!("tool '{tname}'.pitch_range.start"), None, None, None, report);
                    check_qty_unit_and_sign(b, &[Dimension::Length], SignRule::Positive, &format!("tool '{tname}'.pitch_range.end"), None, None, None, report);
                }
                _ => {
                    report.add_error(
                        "CNC-U01",
                        "unit_mismatch",
                        format!("Tool '{tname}' pitch_range must be a length range (e.g. 1.0mm..3.0mm)."),
                        None,
                        None,
                        None,
                        None,
                    );
                }
            }
        }
        if let Some(to) = tf.get("tip_offset") {
            check_qty_unit_and_sign(to, &[Dimension::Length], SignRule::NonNeg, &format!("tool '{tname}'.tip_offset"), None, None, None, report);
        }
        // Phase 1 Lathe tool referencing fields: ref_edge, depth_ref, comp_mode, second_offset
        let tool_type = tf.get("type").and_then(EvalVal::as_str).unwrap_or("");
        if let Err(bad) = parse_ref_edge(tf) {
            report.add_error(
                "CNC-L25",
                "invalid_ref_edge",
                format!(
                    "Tool '{tname}' has unknown ref_edge '{bad}'. Expected 'front_edge', 'back_edge', or 'center'."
                ),
                None,
                None,
                None,
                Some("Set ref_edge to 'front_edge' (default), 'back_edge', or 'center' on grooving/parting tools."),
            );
        } else if tf.contains_key("ref_edge")
            && !matches!(tool_type, "part_off" | "od_groove" | "id_groove" | "face_groove")
        {
            report.add_warning(
                "CNC-L25",
                "ref_edge_on_non_grooving_tool",
                format!(
                    "Tool '{tname}' (type '{tool_type}') specifies 'ref_edge', which only applies to parting and grooving blades."
                ),
                None,
                None,
                None,
                Some("Remove ref_edge from non-grooving tools or use it on part_off / od_groove / id_groove tools."),
            );
        }

        if let Err(bad) = parse_depth_ref(tf.get("depth_ref")) {
            report.add_error(
                "CNC-L26",
                "invalid_depth_ref",
                format!(
                    "Tool '{tname}' has unknown depth_ref '{bad}'. Expected 'full_dia' or 'tip'."
                ),
                None,
                None,
                None,
                Some("Use 'depth_ref: full_dia' (adds drill point cone height) or 'depth_ref: tip' (exact tip Z depth)."),
            );
        }

        if let Some(cm_val) = tf.get("comp_mode") {
            if prog.flavor == "lathe" || matches!(tool_type, "od_turn" | "id_bore") {
                match parse_lathe_comp_mode(Some(cm_val)) {
                    Ok(_) => {}
                    Err(bad) if bad.trim().eq_ignore_ascii_case("wear") => {
                        report.add_error(
                            "CNC-L27",
                            "lathe_comp_mode_wear_unsupported",
                            format!(
                                "Tool '{tname}' specifies comp_mode: 'wear', which is not used on lathe turning passes. In turning, 'cam' mode (G40) already allows direct X/Z tool-wear offset adjustments at the controller, while 'controller' mode emits nominal profile coordinates with G41/G42 TNRC."
                            ),
                            None,
                            None,
                            None,
                            Some("Use `comp_mode: cam` (default, G40 with controller X/Z wear offsets) or `comp_mode: controller` (G41/G42 TNRC with R and T set in the tool offset table)."),
                        );
                    }
                    Err(bad) => {
                        report.add_error(
                            "CNC-L27",
                            "invalid_comp_mode",
                            format!(
                                "Tool '{tname}' has unknown comp_mode '{bad}'. Expected 'cam' or 'controller'."
                            ),
                            None,
                            None,
                            None,
                            Some("Set comp_mode to 'cam' (default) or 'controller'."),
                        );
                    }
                }
            } else if matches!(prog.flavor.as_str(), "mill_3axis" | "mill_5axis" | "mill_turn")
                || matches!(
                    tool_type,
                    "flat_end_mill" | "ball_end_mill" | "bull_nose_end_mill" | "chamfer_mill"
                )
            {
                if let Err(bad) = parse_mill_comp_mode(Some(cm_val)) {
                    let code = if prog.flavor == "mill_turn" { "CNC-MT16" } else { "CNC-M15" };
                    report.add_error(
                        code,
                        "invalid_comp_mode",
                        format!(
                            "Tool '{tname}' has unknown comp_mode '{bad}'. Expected 'cam', 'wear', or 'controller'."
                        ),
                        None,
                        None,
                        None,
                        Some("Set comp_mode to 'cam' (default, G40), 'wear' (G41/G42 with D=0.000 start), or 'controller' (nominal contour with G41/G42 Dnn)."),
                    );
                }
            }
        }

        // Phase 3 Milling tool referencing field: length_ref (tip | ball_center)
        match parse_length_ref(tf) {
            Err(bad) => {
                report.add_error(
                    "CNC-M16",
                    "invalid_length_ref",
                    format!(
                        "Tool '{tname}' has unknown length_ref '{bad}'. Expected 'tip' or 'ball_center'."
                    ),
                    None,
                    None,
                    None,
                    Some("Set length_ref to 'tip' (default) or 'ball_center' (for ball_end_mill / bull_nose_end_mill touched off at sphere center)."),
                );
            }
            Ok(Some(MillLengthRef::BallCenter))
                if !matches!(tool_type, "ball_end_mill" | "bull_nose_end_mill") =>
            {
                report.add_warning(
                    "CNC-M16",
                    "length_ref_on_non_ball_tool",
                    format!(
                        "Tool '{tname}' (type '{tool_type}') specifies length_ref: 'ball_center', which is intended for ball_end_mill or bull_nose_end_mill cutters."
                    ),
                    None,
                    None,
                    None,
                    Some("Use length_ref: 'tip' (default) on flat/drill/chamfer tools, or reserve 'ball_center' for ball_end_mill / bull_nose_end_mill."),
                );
            }
            _ => {}
        }

        if let Some(so_val) = tf.get("second_offset") {
            check_qty_unit_and_sign(
                so_val,
                &[Dimension::Count],
                SignRule::Positive,
                &format!("tool '{tname}'.second_offset"),
                None,
                None,
                None,
                report,
            );
        }

        if let Some(sso_val) = tf.get("sub_spindle_offset") {
            check_qty_unit_and_sign(
                sso_val,
                &[Dimension::Count],
                SignRule::Positive,
                &format!("tool '{tname}'.sub_spindle_offset"),
                None,
                None,
                None,
                report,
            );
            if let Some(q) = sso_val.as_qty() {
                if (q.value - q.value.round()).abs() > 1e-6 || q.value < 1.0 {
                    report.add_error(
                        "CNC-MT15",
                        "invalid_sub_spindle_offset",
                        format!(
                            "Tool '{tname}' sub_spindle_offset ({}) must be a positive integer offset register (e.g. 2 or 12).",
                            q.value
                        ),
                        None,
                        None,
                        None,
                        Some("Use a positive integer register such as `sub_spindle_offset: 12` (or `2` for Siemens D2)."),
                    );
                }
            }
        }

        for bk in ["wiper", "high_feed"] {
            if let Some(bv) = tf.get(bk) {
                if bv.as_bool().is_none() {
                    report.add_error(
                        "CNC-U00",
                        "invalid_tool_flag",
                        format!("Tool '{tname}'.{bk} must be a boolean ('true' or 'false')."),
                        None,
                        None,
                        None,
                        None,
                    );
                }
            }
        }
        if let Some(hs) = tf.get("holder_stages") {
            match hs {
                EvalVal::List(items) => {
                    for (idx, item) in items.iter().enumerate() {
                        match item {
                            EvalVal::Tuple(t) if t.len() == 2 => {
                                check_qty_unit_and_sign(
                                    &t[0],
                                    &[Dimension::Length, Dimension::Diameter],
                                    SignRule::Positive,
                                    &format!("tool '{tname}'.holder_stages[{idx}].dia"),
                                    None,
                                    None,
                                    None,
                                    report,
                                );
                                check_qty_unit_and_sign(
                                    &t[1],
                                    &[Dimension::Length],
                                    SignRule::Positive,
                                    &format!("tool '{tname}'.holder_stages[{idx}].z_from_tip"),
                                    None,
                                    None,
                                    None,
                                    report,
                                );
                            }
                            _ => {
                                report.add_error(
                                    "CNC-U01",
                                    "invalid_holder_stages",
                                    format!("Tool '{tname}'.holder_stages[{idx}] must be a (dia, z_from_tip) tuple such as (32mm, 25mm)."),
                                    None,
                                    None,
                                    None,
                                    None,
                                );
                            }
                        }
                    }
                }
                _ => {
                    report.add_error(
                        "CNC-U01",
                        "invalid_holder_stages",
                        format!("Tool '{tname}'.holder_stages must be a list of (dia, z_from_tip) tuples."),
                        None,
                        None,
                        None,
                        None,
                    );
                }
            }
        }
    }

    // 4. Validate setup workholding, datum, and safety blocks
    for setup in &prog.setups {
        let s_title = setup.title.as_str();
        check_unknown_keys(&setup.workholding, WORKHOLDING_ALLOWED_KEYS, "workholding block", Some(setup.span), Some(s_title), None, report);
        check_unknown_keys(&setup.datum, DATUM_ALLOWED_KEYS, "datum block", Some(setup.span), Some(s_title), None, report);
        check_unknown_keys(&setup.safety, SAFETY_ALLOWED_KEYS, "safety block", Some(setup.span), Some(s_title), None, report);

        // Phase 3 5-axis datum anchoring field: datum.anchor (work_offset | trunnion_center)
        match parse_datum_anchor(setup) {
            Err(bad) => {
                report.add_error(
                    "CNC-5X14",
                    "invalid_datum_anchor",
                    format!(
                        "Setup '{s_title}' has unknown datum anchor '{bad}'. Expected 'work_offset' or 'trunnion_center'."
                    ),
                    Some(setup.span),
                    Some(s_title),
                    None,
                    Some("Set datum.anchor to 'work_offset' (default) or 'trunnion_center' on 5-axis setups."),
                );
            }
            Ok(Some(_)) if prog.flavor != "mill_5axis" => {
                report.add_warning(
                    "CNC-5X14",
                    "datum_anchor_outside_mill5",
                    format!(
                        "Setup '{s_title}' declares datum.anchor in '{}' flavor; datum.anchor applies strictly to 'mill_5axis' setups.",
                        prog.flavor
                    ),
                    Some(setup.span),
                    Some(s_title),
                    None,
                    Some("Remove datum.anchor from non-5-axis setups."),
                );
            }
            _ => {}
        }

        for ck_key in ["chuck", "main_chuck"] {
            if let Some(v) = setup.workholding.get(ck_key) {
                let s = v.as_str().unwrap_or("");
                if !KNOWN_CHUCK_TYPES.contains(&s) {
                    report.add_error(
                        "CNC-U00",
                        "unknown_workholding_chuck",
                        format!("Unknown workholding {ck_key} '{s}'. Expected hard_3jaw, soft_jaws, collet, etc."),
                        Some(setup.span),
                        Some(s_title),
                        None,
                        None,
                    );
                }
            }
        }
        if let Some(v) = setup.workholding.get("type") {
            let s = v.as_str().unwrap_or("");
            if !KNOWN_WORKHOLDING_TYPES.contains(&s) {
                report.add_error(
                    "CNC-U00",
                    "unknown_workholding_type",
                    format!("Unknown workholding type '{s}'."),
                    Some(setup.span),
                    Some(s_title),
                    None,
                    None,
                );
            }
        }

        for (k, allowed, sign) in [
            ("jaw_face_z", &[Dimension::Length][..], SignRule::Any),
            ("sub_jaw_face_z", &[Dimension::Length][..], SignRule::Any),
            ("jaw_top_z", &[Dimension::Length][..], SignRule::Any),
            ("jaw_clear_z", &[Dimension::Length][..], SignRule::Any),
            ("jaw_height", &[Dimension::Length][..], SignRule::Positive),
            ("vise_top_z", &[Dimension::Length][..], SignRule::Any),
            ("parallels_top_z", &[Dimension::Length][..], SignRule::Any),
            ("grip_z", &[Dimension::Length][..], SignRule::Any),
            ("grip_len", &[Dimension::Length][..], SignRule::Positive),
            ("riser_height", &[Dimension::Length][..], SignRule::NonNeg),
            ("pocket_depth", &[Dimension::Length][..], SignRule::Positive),
            ("part_length", &[Dimension::Length][..], SignRule::Positive),
            ("vise_stop_x", &[Dimension::Length][..], SignRule::Any),
            ("tailstock_center_z", &[Dimension::Length][..], SignRule::Any),
            ("soft_jaw_depth", &[Dimension::Length][..], SignRule::Positive),
            ("soft_jaw_step_down", &[Dimension::Length][..], SignRule::Positive),
            ("chuck_dia", &[Dimension::Length, Dimension::Diameter][..], SignRule::Positive),
            ("trunnion_dia", &[Dimension::Length, Dimension::Diameter][..], SignRule::Positive),
            ("clamp_on_dia", &[Dimension::Length, Dimension::Diameter][..], SignRule::Positive),
            ("clamp_clearance", &[Dimension::Length][..], SignRule::NonNeg),
            ("blend_overlap", &[Dimension::Length][..], SignRule::NonNeg),
        ] {
            if let Some(v) = setup.workholding.get(k) {
                check_qty_unit_and_sign(v, allowed, sign, &format!("workholding.{k}"), Some(setup.span), Some(s_title), None, report);
            }
        }

        // Validate keep_out clamp geometry (Bug #21: negative or zero clamp dimensions must be rejected!)
        if let Some(EvalVal::List(items)) = setup.workholding.get("keep_out") {
            for (idx, it) in items.iter().enumerate() {
                if let EvalVal::Call { name, kwargs, .. } = it {
                    if name == "clamp" || name == "polygon_clamp" {
                        let cname = kwargs
                            .get("name")
                            .and_then(EvalVal::as_str)
                            .map(str::to_owned)
                            .unwrap_or_else(|| format!("clamp_{}", idx + 1));
                        if let Some(zt) = kwargs.get("z_top") {
                            check_qty_unit_and_sign(zt, &[Dimension::Length], SignRule::Any, &format!("clamp '{cname}'.z_top"), Some(setup.span), Some(s_title), None, report);
                        }
                        validate_clamp_stud_kwargs(kwargs, &format!("Clamp '{cname}'"), Some(setup.span), Some(s_title), None, report);
                        if let Some(EvalVal::Tuple(c)) = kwargs.get("center") {
                            for (ci, cv) in c.iter().enumerate() {
                                check_qty_unit_and_sign(cv, &[Dimension::Length], SignRule::Any, &format!("clamp '{cname}'.center[{ci}]"), Some(setup.span), Some(s_title), None, report);
                            }
                        }
                        if let Some(sz) = kwargs.get("size") {
                            match sz {
                                EvalVal::Tuple(t) if t.len() == 2 => {
                                    let sx = check_qty_unit_and_sign(&t[0], &[Dimension::Length], SignRule::Positive, &format!("clamp '{cname}'.size.x"), Some(setup.span), Some(s_title), None, report);
                                    let sy = check_qty_unit_and_sign(&t[1], &[Dimension::Length], SignRule::Positive, &format!("clamp '{cname}'.size.y"), Some(setup.span), Some(s_title), None, report);
                                    if sx.is_none() || sy.is_none() {
                                        report.add_error(
                                            "CNC-M06",
                                            "invalid_clamp_geometry",
                                            format!("Clamp '{cname}' size must specify strictly positive (X mm, Y mm) dimensions."),
                                            Some(setup.span),
                                            Some(s_title),
                                            None,
                                            Some("Use positive width and depth for every keep_out clamp (e.g. size: (30mm, 40mm))."),
                                        );
                                    }
                                }
                                _ => {
                                    report.add_error(
                                        "CNC-M06",
                                        "invalid_clamp_geometry",
                                        format!("Clamp '{cname}' size must be a (X mm, Y mm) tuple."),
                                        Some(setup.span),
                                        Some(s_title),
                                        None,
                                        None,
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }

        // Validate setup-level under-part supports (parallels / risers / supports)
        for sup_key in ["parallels", "risers", "supports"] {
            if let Some(val) = setup.workholding.get(sup_key) {
                validate_under_support_list_val(
                    val,
                    &format!("workholding.{sup_key}"),
                    Some(setup.span),
                    Some(s_title),
                    report,
                );
            }
        }

        // Validate multi-stage workholding stage clamps & per-stage under-supports (same positive size / unit checks)
        if let Some(EvalVal::List(stage_items)) = setup.workholding.get("stages") {
            for (sidx, st) in stage_items.iter().enumerate() {
                if let EvalVal::Call { name, kwargs, .. } = st {
                    if name == "stage" {
                        let st_name = kwargs
                            .get("name")
                            .and_then(EvalVal::as_str)
                            .map(str::to_owned)
                            .unwrap_or_else(|| format!("Stage {}", sidx + 1));
                        for sup_key in ["parallels", "risers", "supports"] {
                            if let Some(val) = kwargs.get(sup_key) {
                                validate_under_support_list_val(
                                    val,
                                    &format!("stage '{st_name}'.{sup_key}"),
                                    Some(setup.span),
                                    Some(s_title),
                                    report,
                                );
                            }
                        }
                        if let Some(EvalVal::List(items)) = kwargs.get("keep_out") {
                            for (idx, it) in items.iter().enumerate() {
                                if let EvalVal::Call { name: cn, kwargs: ckw, .. } = it {
                                    if cn == "clamp" || cn == "polygon_clamp" {
                                        let cname = ckw
                                            .get("name")
                                            .and_then(EvalVal::as_str)
                                            .map(str::to_owned)
                                            .unwrap_or_else(|| format!("{st_name}_clamp_{}", idx + 1));
                                        if let Some(zt) = ckw.get("z_top") {
                                            check_qty_unit_and_sign(zt, &[Dimension::Length], SignRule::Any, &format!("stage '{st_name}' clamp '{cname}'.z_top"), Some(setup.span), Some(s_title), None, report);
                                        }
                                        validate_clamp_stud_kwargs(ckw, &format!("Stage '{st_name}' clamp '{cname}'"), Some(setup.span), Some(s_title), None, report);
                                        if let Some(EvalVal::Tuple(c)) = ckw.get("center") {
                                            for (ci, cv) in c.iter().enumerate() {
                                                check_qty_unit_and_sign(cv, &[Dimension::Length], SignRule::Any, &format!("stage '{st_name}' clamp '{cname}'.center[{ci}]"), Some(setup.span), Some(s_title), None, report);
                                            }
                                        }
                                        if let Some(sz) = ckw.get("size") {
                                            if let EvalVal::Tuple(t) = sz {
                                                if t.len() == 2 {
                                                    let sx = check_qty_unit_and_sign(&t[0], &[Dimension::Length], SignRule::Positive, &format!("stage '{st_name}' clamp '{cname}'.size.x"), Some(setup.span), Some(s_title), None, report);
                                                    let sy = check_qty_unit_and_sign(&t[1], &[Dimension::Length], SignRule::Positive, &format!("stage '{st_name}' clamp '{cname}'.size.y"), Some(setup.span), Some(s_title), None, report);
                                                    if sx.is_none() || sy.is_none() {
                                                        report.add_error(
                                                            "CNC-M06",
                                                            "invalid_clamp_geometry",
                                                            format!("Stage '{st_name}' clamp '{cname}' size must specify strictly positive (X mm, Y mm) dimensions."),
                                                            Some(setup.span),
                                                            Some(s_title),
                                                            None,
                                                            Some("Use positive width and depth for every keep_out clamp (e.g. size: (30mm, 40mm))."),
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

        if let Some(v) = setup.workholding.get("steady_rest") {
            if v.as_bool().is_none() {
                report.add_error(
                    "CNC-U00",
                    "invalid_steady_rest",
                    "Field 'workholding.steady_rest' must be a boolean ('true' or 'false').",
                    Some(setup.span),
                    Some(s_title),
                    None,
                    None,
                );
            }
        }
        if let Some(pt) = setup.datum.get("part_thickness") {
            check_qty_unit_and_sign(pt, &[Dimension::Length], SignRule::Positive, "datum.part_thickness", Some(setup.span), Some(s_title), None, report);
        }
        if let Some(vm) = setup.datum.get("visual_margin") {
            check_qty_unit_and_sign(vm, &[Dimension::Length], SignRule::Positive, "datum.visual_margin", Some(setup.span), Some(s_title), None, report);
        }

        // Validate multi-vise / multi-station datum.work_offsets and datum.station_order (CNC-M17)
        if let Some(wo_list_val) = setup.datum.get("work_offsets") {
            if prog.flavor != "mill_3axis" {
                report.add_error(
                    "CNC-M17",
                    "work_offsets_unsupported_flavor",
                    format!(
                        "Setup '{s_title}' declares datum.work_offsets in '{}' flavor; multi-vise work_offsets is supported on 'mill_3axis' setups.",
                        prog.flavor
                    ),
                    Some(setup.span),
                    Some(s_title),
                    None,
                    Some("Use single `work_offset: \"G54\"` on non-3-axis milling setups."),
                );
            } else {
                match wo_list_val {
                    EvalVal::List(items) => {
                        if items.is_empty() {
                            report.add_error(
                                "CNC-M17",
                                "empty_work_offsets",
                                format!(
                                    "Setup '{s_title}' declares an empty datum.work_offsets list; specify 2 to {} distinct work offsets.",
                                    crate::datum_frame::MAX_MULTI_VISE_STATIONS
                                ),
                                Some(setup.span),
                                Some(s_title),
                                None,
                                Some("Example: `datum { work_offsets: [\"G54\", \"G55\", \"G56\", \"G57\"], z_zero: finished_top_face }`."),
                            );
                        } else {
                            if items.len() < crate::datum_frame::MIN_MULTI_VISE_STATIONS {
                                report.add_error(
                                    "CNC-M17",
                                    "too_few_work_offsets",
                                    format!(
                                        "Setup '{s_title}' declares only {} entry in datum.work_offsets; multi-vise production requires {} to {} distinct work offsets.",
                                        items.len(),
                                        crate::datum_frame::MIN_MULTI_VISE_STATIONS,
                                        crate::datum_frame::MAX_MULTI_VISE_STATIONS
                                    ),
                                    Some(setup.span),
                                    Some(s_title),
                                    None,
                                    Some("Use `work_offset: \"G54\"` for a single station, or list 2..=6 offsets in `work_offsets`."),
                                );
                            } else if items.len() > crate::datum_frame::MAX_MULTI_VISE_STATIONS {
                                report.add_error(
                                    "CNC-M17",
                                    "too_many_work_offsets",
                                    format!(
                                        "Setup '{s_title}' declares {} entries in datum.work_offsets; maximum supported per setup is {}.",
                                        items.len(),
                                        crate::datum_frame::MAX_MULTI_VISE_STATIONS
                                    ),
                                    Some(setup.span),
                                    Some(s_title),
                                    None,
                                    Some("Limit `datum.work_offsets` to at most 6 stations per setup."),
                                );
                            }

                            let mut seen_offsets: std::collections::HashSet<String> = std::collections::HashSet::new();
                            let mut first_valid: Option<String> = None;
                            for (idx, it) in items.iter().enumerate() {
                                let Some(raw) = it.as_str() else {
                                    report.add_error(
                                        "CNC-M17",
                                        "invalid_work_offset",
                                        format!(
                                            "Setup '{s_title}' datum.work_offsets[{idx}] must be a work offset string (e.g. \"G54\"..\"G59\" or \"G54.1 P1\"..\"P6\")."
                                        ),
                                        Some(setup.span),
                                        Some(s_title),
                                        None,
                                        None,
                                    );
                                    continue;
                                };
                                let Some(norm) = crate::datum_frame::normalize_work_offset(raw) else {
                                    report.add_error(
                                        "CNC-M17",
                                        "invalid_work_offset",
                                        format!(
                                            "Setup '{s_title}' datum.work_offsets[{idx}] has invalid work offset '{raw}'. Expected G54..G59 or G54.1 P1..P300."
                                        ),
                                        Some(setup.span),
                                        Some(s_title),
                                        None,
                                        Some("Use standard offsets \"G54\"..\"G59\" or extended offsets \"G54.1 P1\"..\"G54.1 P6\"."),
                                    );
                                    continue;
                                };
                                if first_valid.is_none() {
                                    first_valid = Some(norm.clone());
                                }
                                if !seen_offsets.insert(norm.clone()) {
                                    report.add_error(
                                        "CNC-M17",
                                        "duplicate_work_offset",
                                        format!(
                                            "Setup '{s_title}' declares duplicate work offset '{norm}' in datum.work_offsets."
                                        ),
                                        Some(setup.span),
                                        Some(s_title),
                                        None,
                                        Some("Every multi-vise station in datum.work_offsets must use a distinct work offset."),
                                    );
                                }
                            }

                            if let Some(single_wo) = setup.datum.get("work_offset").and_then(EvalVal::as_str) {
                                let single_norm = crate::datum_frame::normalize_work_offset(single_wo);
                                if let (Some(sn), Some(fv)) = (single_norm, first_valid) {
                                    if sn != fv {
                                        report.add_error(
                                            "CNC-M17",
                                            "conflicting_work_offset",
                                            format!(
                                                "Setup '{s_title}' specifies both work_offset: \"{sn}\" and work_offsets starting with \"{fv}\"."
                                            ),
                                            Some(setup.span),
                                            Some(s_title),
                                            None,
                                            Some("Remove `work_offset` when using multi-vise `work_offsets`."),
                                        );
                                    } else {
                                        report.add_warning(
                                            "CNC-M17",
                                            "redundant_work_offset",
                                            format!(
                                                "Setup '{s_title}' declares redundant work_offset: \"{sn}\" alongside datum.work_offsets."
                                            ),
                                            Some(setup.span),
                                            Some(s_title),
                                            None,
                                            Some("Omit `work_offset` when `work_offsets` is declared."),
                                        );
                                    }
                                }
                            }
                        }
                    }
                    _ => {
                        report.add_error(
                            "CNC-M17",
                            "invalid_work_offsets",
                            format!(
                                "Setup '{s_title}' datum.work_offsets must be a list of 2..=6 work offset strings (e.g. [\"G54\", \"G55\", \"G56\", \"G57\"])."
                            ),
                            Some(setup.span),
                            Some(s_title),
                            None,
                            None,
                        );
                    }
                }
            }
        }

        match crate::datum_frame::parse_station_order(setup) {
            Err(bad) => {
                report.add_error(
                    "CNC-M17",
                    "invalid_station_order",
                    format!(
                        "Setup '{s_title}' has unknown datum.station_order '{bad}'. Expected 'by_tool' or 'by_station'."
                    ),
                    Some(setup.span),
                    Some(s_title),
                    None,
                    Some("Set `station_order: by_tool` (default, tool-sharing) or `station_order: by_station`."),
                );
            }
            Ok(Some(_)) if !setup.datum.contains_key("work_offsets") => {
                report.add_warning(
                    "CNC-M17",
                    "station_order_without_work_offsets",
                    format!(
                        "Setup '{s_title}' declares datum.station_order without datum.work_offsets; station_order only applies to multi-vise setups."
                    ),
                    Some(setup.span),
                    Some(s_title),
                    None,
                    Some("Add `work_offsets: [\"G54\", \"G55\", ...]` or remove `station_order`."),
                );
            }
            _ => {}
        }

        for (k, allowed, sign) in [
            ("retract_z", &[Dimension::Length][..], SignRule::Any),
            ("clearance_z", &[Dimension::Length][..], SignRule::Positive),
            ("clearance_rad", &[Dimension::Length][..], SignRule::Positive),
            ("clearance_sphere_rad", &[Dimension::Length][..], SignRule::Positive),
            ("jaw_margin", &[Dimension::Length][..], SignRule::NonNeg),
            ("max_spindle", &[Dimension::SpindleSpeed][..], SignRule::Positive),
        ] {
            if let Some(v) = setup.safety.get(k) {
                check_qty_unit_and_sign(v, allowed, sign, &format!("safety.{k}"), Some(setup.span), Some(s_title), None, report);
            }
        }
        if let Some(cd) = setup.safety.get("cut_direction") {
            let s = cd.as_str().unwrap_or("");
            if !matches!(s, "climb" | "conventional") {
                report.add_error(
                    "CNC-U00",
                    "invalid_cut_direction",
                    format!("Unknown safety cut_direction '{s}'. Expected 'climb' or 'conventional'."),
                    Some(setup.span),
                    Some(s_title),
                    None,
                    None,
                );
            }
        }
        if let Some(os) = setup.safety.get("optional_stop") {
            if os.as_bool().is_none() {
                report.add_error(
                    "CNC-U00",
                    "invalid_optional_stop",
                    "safety.optional_stop must be a boolean (`true` or `false`).".to_string(),
                    Some(setup.span),
                    Some(s_title),
                    None,
                    Some("Set `optional_stop: true` (or `false`) inside `safety { ... }`."),
                );
            }
        }
        if let Some(mdz) = setup.safety.get("max_drill_tip_z") {
            check_qty_unit_and_sign(
                mdz,
                &[Dimension::Length],
                SignRule::Any,
                "safety.max_drill_tip_z",
                Some(setup.span),
                Some(s_title),
                None,
                report,
            );
        }
        if let Some(dp) = setup.safety.get("datum_pickup") {
            let dp_s = dp.as_str().map(|s| s.trim().to_ascii_lowercase());
            match dp_s.as_deref() {
                Some(v) if crate::compiler_mill3::DATUM_PICKUP_METHODS.contains(&v) => {
                    if v == "probe" && crate::compiler_mill3::first_touch_probe_tool(prog).is_none() {
                        report.add_error(
                            "CNC-U10",
                            "probe_pickup_requires_touch_probe",
                            "safety.datum_pickup is set to 'probe', but no tool with `type: touch_probe` is declared in `tools { ... }`.".to_string(),
                            Some(setup.span),
                            Some(s_title),
                            None,
                            Some("Declare a touch probe tool (e.g. `tool probe_3d { type: touch_probe, stylus_dia: 6mm, reach: 50mm }`) in `tools { ... }`, or set `datum_pickup: auto` / `guided_macro` / `manual`."),
                        );
                    }
                }
                _ => {
                    let shown = dp.as_str().unwrap_or("<non-string>");
                    report.add_error(
                        "CNC-U00",
                        "invalid_datum_pickup_mode",
                        format!(
                            "Unknown safety.datum_pickup '{shown}'. Expected one of: auto, guided_macro, manual, probe."
                        ),
                        Some(setup.span),
                        Some(s_title),
                        None,
                        Some("Set `datum_pickup: auto`, `guided_macro`, `manual`, or `probe` inside `safety { ... }`."),
                    );
                }
            }
        }
    }

    // Cross-setup work-offset overlap warning when any setup uses multi-vise `datum.work_offsets`
    if prog.flavor == "mill_3axis"
        && prog
            .setups
            .iter()
            .any(|s| s.datum.contains_key("work_offsets"))
    {
        let mut claimed_offsets: HashMap<String, String> = HashMap::new();
        for setup in &prog.setups {
            let multi = crate::datum_frame::resolve_setup_work_offsets(setup);
            let active_offsets: Vec<String> = if !multi.is_empty() {
                multi
            } else {
                let single = setup
                    .datum
                    .get("work_offset")
                    .and_then(EvalVal::as_str)
                    .and_then(crate::datum_frame::normalize_work_offset)
                    .unwrap_or_else(|| format!("G{}", 53 + setup.index));
                vec![single]
            };
            for wo in active_offsets {
                if let Some(prev_setup_title) = claimed_offsets.get(&wo) {
                    report.add_warning(
                        "CNC-M17",
                        "shared_work_offset_across_setups",
                        format!(
                            "Setup '{}' uses work offset '{}' which is already active in setup '{}'. Confirm fixture offsets are intentionally shared across setups.",
                            setup.title, wo, prev_setup_title
                        ),
                        Some(setup.span),
                        Some(setup.title.as_str()),
                        None,
                        Some("Assign distinct work offsets (e.g. G54..G59 or G54.1 P1..P6) if both setups remain clamped on the machine table simultaneously."),
                    );
                } else {
                    claimed_offsets.insert(wo, setup.title.clone());
                }
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn validate_common_op(
    op: &ExpandedOp,
    prog: &ExpandedProgram,
    tool_name: &str,
    tool: &HashMap<String, EvalVal>,
    flavor: &str,
    s_title: &str,
    st_title: &str,
    report: &mut ValidationReport,
) {
    // 1. Unknown op parameters (Bug #22)
    validate_op_unknown_keys(op, s_title, st_title, report);

    // 2. Tool-type vs operation compatibility (Bugs #15 & #16)
    let ttype = tool.get("type").and_then(EvalVal::as_str).unwrap_or("");
    if let Some(allowed_types) = allowed_tool_types_for_op(&op.kind, op) {
        if !allowed_types.contains(&ttype) {
            let code = match flavor {
                "lathe" => "CNC-L10",
                "mill_turn" => "CNC-MT04",
                _ => "CNC-M08",
            };
            report.add_error(
                code,
                "tool_type_mismatch",
                format!(
                    "Operation '{}' cannot use tool '{tool_name}' of type '{ttype}' (expected one of: {}).",
                    op.kind,
                    allowed_types.join(", ")
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Assign a tool whose declared `type` matches the machining operation."),
            );
        }
    }

    // 3. Spindle speed unit & strict positivity (Bugs #5 & #6)
    if let Some(sv) = op.fields.get("speed") {
        check_qty_unit_and_sign(
            sv,
            &[Dimension::SpindleSpeed, Dimension::SurfaceSpeed],
            SignRule::Positive,
            &format!("{}.speed", op.kind),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            report,
        );
    }

    // 4. Feed rate unit & strict positivity (Bug #6)
    if let Some(fv) = op.fields.get("feed") {
        let allowed_feed = if flavor == "lathe" {
            &[Dimension::FeedPerRev, Dimension::FeedPerMin][..]
        } else {
            &[Dimension::FeedPerMin, Dimension::FeedPerRev, Dimension::FeedPerTooth][..]
        };
        check_qty_unit_and_sign(
            fv,
            allowed_feed,
            SignRule::Positive,
            &format!("{}.feed", op.kind),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            report,
        );
    }
    if let Some(pf) = op.fields.get("plunge_feed") {
        check_qty_unit_and_sign(
            pf,
            &[Dimension::FeedPerMin, Dimension::FeedPerRev, Dimension::FeedPerTooth],
            SignRule::Positive,
            &format!("{}.plunge_feed", op.kind),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            report,
        );
    }

    // 5. Stock allowance non-negative & unit checks (Bug #7 & #13/#14)
    for k in ["leave_floor", "leave_wall", "leave_z", "leave_stock", "finish_allowance", "leave_x"] {
        if let Some(v) = op.fields.get(k) {
            if let Some(q) = v.as_qty() {
                if q.dimension == Dimension::Length && q.value < -1e-9 {
                    report.add_error(
                        "CNC-U04",
                        "negative_stock_allowance",
                        format!(
                            "Operation '{}' {k} ({q}) cannot be negative — negative stock allowance cuts below finished part geometry.",
                            op.kind
                        ),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some("Use a non-negative stock allowance (>= 0mm)."),
                    );
                } else {
                    check_qty_unit_and_sign(v, &[Dimension::Length], SignRule::NonNeg, &format!("{}.{k}", op.kind), Some(op.span), Some(s_title), Some(st_title), report);
                }
            } else {
                check_qty_unit_and_sign(v, &[Dimension::Length], SignRule::NonNeg, &format!("{}.{k}", op.kind), Some(op.span), Some(s_title), Some(st_title), report);
            }
        }
    }
    if let Some(v) = op.fields.get("leave_dia") {
        check_qty_unit_and_sign(
            v,
            &[Dimension::Length, Dimension::Diameter],
            SignRule::NonNeg,
            &format!("{}.leave_dia", op.kind),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            report,
        );
    }

    // 6. Op dimensional field units & signs (Bugs #13, #14, #20)
    for (k, allowed, sign) in [
        ("z_top", &[Dimension::Length][..], SignRule::Any),
        ("z_bottom", &[Dimension::Length][..], SignRule::Any),
        ("from_z", &[Dimension::Length][..], SignRule::Any),
        ("to_z", &[Dimension::Length][..], SignRule::Any),
        ("z_start", &[Dimension::Length][..], SignRule::Any),
        ("z_end", &[Dimension::Length][..], SignRule::Any),
        ("at_z", &[Dimension::Length][..], SignRule::Any),
        ("z_face", &[Dimension::Length][..], SignRule::Any),
        ("z_surface", &[Dimension::Length][..], SignRule::Any),
        ("retract_z", &[Dimension::Length][..], SignRule::Any),
        ("depth", &[Dimension::Length][..], SignRule::Positive),
        ("peck", &[Dimension::Length][..], SignRule::Positive),
        ("doc", &[Dimension::Length][..], SignRule::Positive),
        ("depth_of_cut", &[Dimension::Length][..], SignRule::Positive),
        ("step_down", &[Dimension::Length][..], SignRule::Positive),
        ("width", &[Dimension::Length][..], SignRule::Positive),
        ("size", &[Dimension::Length][..], SignRule::Positive),
        ("edge_chamfer", &[Dimension::Length][..], SignRule::NonNeg),
        ("back_chamfer", &[Dimension::Length][..], SignRule::NonNeg),
        ("first_pass", &[Dimension::Length][..], SignRule::Positive),
        ("min_pass", &[Dimension::Length][..], SignRule::Positive),
        ("sub_grip_len", &[Dimension::Length][..], SignRule::Positive),
        ("scallop", &[Dimension::Length][..], SignRule::Positive),
        ("to_dia", &[Dimension::Length, Dimension::Diameter][..], SignRule::NonNeg),
        ("at_dia", &[Dimension::Length, Dimension::Diameter][..], SignRule::Positive),
        ("dia", &[Dimension::Length, Dimension::Diameter][..], SignRule::Positive),
        ("csk_dia", &[Dimension::Length, Dimension::Diameter][..], SignRule::Positive),
        ("hole_dia", &[Dimension::Length, Dimension::Diameter][..], SignRule::Positive),
        ("pilot_dia", &[Dimension::Length, Dimension::Diameter][..], SignRule::Positive),
        ("max_step", &[Dimension::Length][..], SignRule::Positive),
        ("tip_offset", &[Dimension::Length][..], SignRule::NonNeg),
        ("finish_step_down", &[Dimension::Length][..], SignRule::Positive),
        ("finish_feed", &[Dimension::FeedPerMin, Dimension::FeedPerTooth, Dimension::FeedPerRev][..], SignRule::Positive),
        ("finish_speed", &[Dimension::SpindleSpeed, Dimension::SurfaceSpeed][..], SignRule::Positive),
        ("slow_feed_below", &[Dimension::Length, Dimension::Diameter][..], SignRule::NonNeg),
        ("step_over", &[Dimension::Percent, Dimension::Length][..], SignRule::Positive),
        ("micro_lift", &[Dimension::Length][..], SignRule::NonNeg),
        ("retract_backoff", &[Dimension::Length][..], SignRule::NonNeg),
        ("max_engagement", &[Dimension::Angle, Dimension::Percent][..], SignRule::Positive),
        ("prev_tool_dia", &[Dimension::Length, Dimension::Diameter][..], SignRule::Positive),
    ] {
        if let Some(v) = op.fields.get(k) {
            check_qty_unit_and_sign(v, allowed, sign, &format!("{}.{k}", op.kind), Some(op.span), Some(s_title), Some(st_title), report);
        }
    }
    if let Some(sv) = op.fields.get("strategy") {
        if op.kind == "face_mill" {
            if let Err(bad) = crate::adaptive_mill::parse_face_mill_strategy(Some(sv)) {
                report.add_error(
                    "CNC-U12",
                    "invalid_face_mill_strategy",
                    format!(
                        "Operation 'face_mill' has unknown strategy '{bad}'. Expected 'auto', 'conventional', or 'hem'."
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Set strategy to 'auto' (default), 'conventional', or 'hem' (deep-flute side-facing for solid endmills)."),
                );
            }
        } else if matches!(op.kind.as_str(), "profile_outside" | "profile_inside") {
            if let Err(bad) = crate::adaptive_mill::parse_profile_strategy(Some(sv)) {
                report.add_error(
                    "CNC-U12",
                    "invalid_profile_strategy",
                    format!(
                        "Operation '{}' has unknown strategy '{bad}'. Expected 'auto', 'conventional', or 'hem'.",
                        op.kind
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Set strategy to 'auto' (default), 'conventional', or 'hem' (deep-flute HEM outside-in peeling for solid endmills)."),
                );
            }
        } else if let Err(bad) = crate::adaptive_mill::parse_pocket_strategy(Some(sv)) {
            report.add_error(
                "CNC-U12",
                "invalid_pocket_strategy",
                format!(
                    "Operation '{}' has unknown strategy '{bad}'. Expected 'auto', 'concentric', 'trochoidal', 'adaptive', or 'hem'.",
                    op.kind
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Set strategy to 'auto', 'concentric', 'trochoidal', 'adaptive', or 'hem'."),
            );
        }
    }
    if let Some(ov) = op.fields.get("open_sides") {
        if let Err(bad) = crate::adaptive_mill::parse_open_sides(Some(ov)) {
            report.add_error(
                "CNC-U12",
                "invalid_open_sides",
                format!(
                    "Operation '{}' has invalid open_sides value '{bad}'. Expected 'auto', 'none', or a list of stock sides from [\"+x\", \"-x\", \"+y\", \"-y\"].",
                    op.kind
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Use `open_sides: auto` or explicit sides such as `open_sides: [\"+x\"]` or `open_sides: [\"+x\", \"+y\"]`."),
            );
        }
    }
    if op.kind == "face_mill" {
        if let Some(pv) = op.fields.get("pattern") {
            let ok_pat = pv
                .as_str()
                .is_some_and(|s| matches!(s.to_ascii_lowercase().as_str(), "zigzag" | "one_way"));
            if !ok_pat {
                let bad = pv.as_str().unwrap_or("<non-string>");
                report.add_error(
                    "CNC-U12",
                    "invalid_face_mill_pattern",
                    format!(
                        "Operation 'face_mill' has unknown pattern '{bad}'. Expected 'zigzag' or 'one_way'."
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Set `pattern: zigzag` (default bidirectional) or `pattern: one_way` (unidirectional climb)."),
                );
            }
        }
        if let Some(tv) = op.fields.get("trim_to_profile") {
            let ok_trim = tv.as_bool().is_some()
                || tv.as_str().is_some_and(|s| {
                    matches!(
                        s.to_ascii_lowercase().as_str(),
                        "auto" | "true" | "false" | "on" | "off"
                    )
                });
            if !ok_trim {
                let bad = tv.as_str().unwrap_or("<invalid>");
                report.add_error(
                    "CNC-U12",
                    "invalid_face_mill_trim_to_profile",
                    format!(
                        "Operation 'face_mill' has unknown trim_to_profile '{bad}'. Expected auto, true, or false."
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Set `trim_to_profile: auto` (default), `trim_to_profile: true`, or `trim_to_profile: false`."),
                );
            }
        }
        if let Some(mv) = op.fields.get("trim_margin") {
            let ok_m = mv.as_qty().is_some_and(|q| q.value >= 0.0 && q.value.is_finite());
            if !ok_m {
                report.add_error(
                    "CNC-U12",
                    "invalid_face_mill_trim_margin",
                    "Operation 'face_mill' field 'trim_margin' must be a non-negative length (e.g. 2mm).",
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Set `trim_margin: 2mm` (default 2mm radial margin around downstream profile_outside)."),
                );
            }
        }
    }
    if let Some(ct) = op.fields.get("chip_thinning") {
        if ct.as_bool().is_none() {
            report.add_error(
                "CNC-U12",
                "invalid_chip_thinning",
                format!("Operation '{}' field 'chip_thinning' must be a boolean (true or false).", op.kind),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Set `chip_thinning: true` or `chip_thinning: false`."),
            );
        }
    }

    // 7. Unknown contour / island / points / from_tool identifiers (Bug #8)
    for k in ["boundary", "contour"] {
        if let Some(v) = op.fields.get(k) {
            if let Some(cname) = v.as_str() {
                if !prog.contours.contains_key(cname) {
                    report.add_error(
                        "CNC-U12",
                        "unknown_contour",
                        format!("Operation '{}' references unknown contour '{cname}' in '{k}'.", op.kind),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some("Check contour spelling or declare `contour {name} { ... }` before use."),
                    );
                }
            }
        }
    }
    if let Some(v) = op.fields.get("path") {
        if let Some(cname) = v.as_str() {
            if !prog.contours.contains_key(cname) {
                report.add_error(
                    "CNC-U12",
                    "unknown_contour",
                    format!("Operation '{}' references unknown path contour '{cname}'.", op.kind),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    None,
                );
            }
        }
    }
    if let Some(iv) = op.fields.get("islands") {
        match iv {
            EvalVal::List(items) => {
                for it in items {
                    match it.as_str() {
                        Some(iname) if prog.contours.contains_key(iname) => {}
                        Some(iname) => {
                            report.add_error(
                                "CNC-U12",
                                "unknown_island_contour",
                                format!(
                                    "Operation '{}' references unknown island contour '{iname}' (not declared in program).",
                                    op.kind
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Check island contour spelling — an unrecognized island name would mill away the boss."),
                            );
                        }
                        None => {
                            report.add_error(
                                "CNC-U12",
                                "invalid_island_entry",
                                format!("Operation '{}' islands list entries must be contour names.", op.kind),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                None,
                            );
                        }
                    }
                }
            }
            _ => {
                report.add_error(
                    "CNC-U12",
                    "invalid_island_entry",
                    format!("Operation '{}' islands field must be a list of contour names (e.g. islands: [boss]).", op.kind),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    None,
                );
            }
        }
    }
    for tk in ["from_tool", "prev_tool"] {
        if let Some(ft) = op.fields.get(tk).and_then(EvalVal::as_str) {
            if !prog.tools.contains_key(ft) {
                report.add_error(
                    "CNC-U10",
                    "unknown_tool",
                    format!("Operation '{}' references unknown {tk} '{ft}'.", op.kind),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    None,
                );
            }
        }
    }
    if let Some(av) = op.fields.get("at") {
        fn validate_at_val(
            v: &EvalVal,
            op: &ExpandedOp,
            prog: &ExpandedProgram,
            s_title: &str,
            st_title: &str,
            report: &mut ValidationReport,
        ) {
            match v {
                EvalVal::Ident(pname) | EvalVal::Str(pname) => {
                    if !prog.points.contains_key(pname) {
                        report.add_error(
                            "CNC-U13",
                            "unknown_points",
                            format!("Operation '{}' references unknown points list '{pname}' in 'at'.", op.kind),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Declare `points {name} { ... }` or check the spelling of `at:`."),
                        );
                    } else if prog.points[pname].is_empty() {
                        report.add_error(
                            "CNC-U13",
                            "empty_points",
                            format!("Points list '{pname}' referenced by '{}' is empty.", op.kind),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            None,
                        );
                    }
                }
                EvalVal::List(items) if items.is_empty() => {
                    report.add_error(
                        "CNC-U13",
                        "empty_points",
                        format!("Operation '{}' 'at' point list cannot be empty.", op.kind),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                }
                EvalVal::List(items) => {
                    for it in items {
                        validate_at_val(it, op, prog, s_title, st_title, report);
                    }
                }
                _ => {}
            }
        }
        validate_at_val(av, op, prog, s_title, st_title, report);
    }

    // 8. Required parameters (Bug #19) — reject missing values rather than silently machining hardcoded defaults
    let is_hole_op = matches!(
        op.kind.as_str(),
        "center_drill" | "spot_drill" | "drill" | "countersink" | "ream" | "bore" | "circle_mill" | "tap" | "thread_mill"
    );
    if is_hole_op {
        let has_csk_dia = op.kind == "countersink"
            && (op.fields.contains_key("dia") || op.fields.contains_key("csk_dia"));
        let has_depth = op.fields.contains_key("depth") || op.fields.contains_key("z_bottom") || has_csk_dia;
        if !has_depth {
            report.add_error(
                "CNC-U14",
                "missing_required_parameter",
                format!("Hole operation '{}' must explicitly specify 'depth' (or 'z_bottom').", op.kind),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Add an explicit `depth: <N>mm` instead of relying on defaults."),
            );
        }
        if op.kind == "circle_mill" && !op.fields.contains_key("dia") {
            report.add_error(
                "CNC-U14",
                "missing_required_parameter",
                "Operation 'circle_mill' must explicitly specify target bore diameter 'dia'.".to_string(),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Add an explicit `dia: <N>mm` larger than the end mill diameter."),
            );
        }
        if matches!(flavor, "mill_3axis" | "mill_5axis") && !op.fields.contains_key("at") {
            report.add_error(
                "CNC-U14",
                "missing_required_parameter",
                format!("Milling hole operation '{}' must explicitly specify 'at' coordinates or points list.", op.kind),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                None,
            );
        }
        if op.kind == "tap" {
            let spec = op
                .fields
                .get("spec")
                .or_else(|| tool.get("spec"))
                .and_then(EvalVal::as_str)
                .unwrap_or("");
            if parse_iso_metric(spec).is_none() && turning_geom::parse_thread_spec(spec).is_none() {
                report.add_error(
                    "CNC-U14",
                    "invalid_tap_spec",
                    format!(
                        "Tap operation using tool '{tool_name}' requires a valid thread spec (e.g. \"M8x1.25\", \"1/4-20 UNC\", \"G1/2\", \"1/2-14 NPT\"), got '{spec}'."
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Declare a valid thread `spec` on the rigid_tap tool (ISO metric, UN, BSP, NPT, Tr, or Acme)."),
                );
            }
        }
    }

    match op.kind.as_str() {
        "thread" => {
            let spec = op.fields.get("spec").and_then(EvalVal::as_str).unwrap_or("");
            if turning_geom::resolve_lathe_thread_spec(&op.fields).is_none() {
                report.add_error(
                    "CNC-L05",
                    "invalid_thread_spec",
                    format!(
                        "Thread operation requires a valid thread 'spec' (e.g. \"M24x1.5\", \"1/2-13 UNC\", \"G1/2\", \"1/2-14 NPT\", \"Tr20x4\", \"M20x1.5-LH\") or explicit 'major_dia' + 'pitch', got '{spec}'."
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Provide a standard thread `spec` (ISO metric, UN, BSP, NPT, Tr, Acme, optional -LH) or explicit `major_dia` and `pitch`."),
                );
            }
            if let Some(h_raw) = op.fields.get("hand").and_then(EvalVal::as_str) {
                if turning_geom::ThreadHand::parse(h_raw).is_err() {
                    report.add_error(
                        "CNC-L05",
                        "invalid_thread_hand",
                        format!("Unknown thread hand '{h_raw}'. Expected 'right'/'rh' or 'left'/'lh'."),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some("Use `hand: right` or `hand: left`."),
                    );
                }
            }
            for req in ["z_start", "z_end", "speed"] {
                if !op.fields.contains_key(req) {
                    report.add_error(
                        "CNC-U14",
                        "missing_required_parameter",
                        format!("Operation 'thread' requires explicit parameter '{req}'."),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                }
            }
            if let Some(inf) = op.fields.get("infeed").and_then(EvalVal::as_str) {
                if !matches!(inf, "flank_29deg" | "flank_60deg" | "flank" | "modified_flank" | "radial" | "alternating") {
                    report.add_error(
                        "CNC-L05",
                        "invalid_thread_infeed",
                        format!("Unknown thread infeed '{inf}'. Expected 'flank_29deg', 'flank', 'modified_flank', 'radial', or 'alternating'."),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                }
            }
        }
        "knurl" => {
            for req in ["z_start", "z_end", "speed"] {
                if !op.fields.contains_key(req) {
                    report.add_error(
                        "CNC-U14",
                        "missing_required_parameter",
                        format!("Operation 'knurl' requires explicit parameter '{req}'."),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                }
            }
            if let Some(pat) = op.fields.get("pattern").and_then(EvalVal::as_str) {
                if !matches!(pat, "diamond" | "straight" | "diagonal") {
                    report.add_error(
                        "CNC-L05",
                        "invalid_knurl_pattern",
                        format!("Unknown knurl pattern '{pat}'. Expected 'diamond', 'straight', or 'diagonal'."),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                }
            }
            if let Some(md) = op.fields.get("mode").and_then(EvalVal::as_str) {
                if !matches!(md, "form" | "cut") {
                    report.add_error(
                        "CNC-L05",
                        "invalid_knurl_mode",
                        format!("Unknown knurl mode '{md}'. Expected 'form' or 'cut'."),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                }
            }
            if let Some(sd) = op.fields.get("side").and_then(EvalVal::as_str) {
                if !matches!(sd, "od" | "face") {
                    report.add_error(
                        "CNC-L05",
                        "invalid_knurl_side",
                        format!("Unknown knurl side '{sd}'. Expected 'od' or 'face'."),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                }
            }
        }
        "part_off" => {
            for req in ["at_z", "speed", "feed"] {
                if !op.fields.contains_key(req) {
                    report.add_error(
                        "CNC-U14",
                        "missing_required_parameter",
                        format!("Operation 'part_off' requires explicit parameter '{req}'."),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                }
            }
        }
        "groove" => {
            let is_face = op.fields.get("side").and_then(EvalVal::as_str) == Some("face");
            if !is_face && !op.fields.contains_key("z_start") {
                report.add_error(
                    "CNC-U14",
                    "missing_required_parameter",
                    "Operation 'groove' requires explicit parameter 'z_start'.",
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    None,
                );
            }
            for req in ["to_dia", "speed", "feed"] {
                if !op.fields.contains_key(req) {
                    report.add_error(
                        "CNC-U14",
                        "missing_required_parameter",
                        format!("Operation 'groove' requires explicit parameter '{req}'."),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                }
            }
        }
        "corner_break" => {
            if !op.fields.contains_key("at_dia") && !op.fields.contains_key("dia") {
                report.add_error(
                    "CNC-U14",
                    "missing_required_parameter",
                    "Operation 'corner_break' requires explicit 'at_dia' (or 'dia').",
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    None,
                );
            }
            for req in ["at_z", "size", "speed", "feed"] {
                if !op.fields.contains_key(req) {
                    report.add_error(
                        "CNC-U14",
                        "missing_required_parameter",
                        format!("Operation 'corner_break' requires explicit parameter '{req}'."),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                }
            }
        }
        "pocket" | "rest_pocket" | "profile_outside" | "profile_inside" | "slot" => {
            if !op.fields.contains_key("z_bottom") && !op.fields.contains_key("depth") {
                report.add_error(
                    "CNC-U14",
                    "missing_required_parameter",
                    format!("Operation '{}' requires explicit 'z_bottom' (or 'depth').", op.kind),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    None,
                );
            }
        }
        "face_mill" | "face" | "back_face" => {
            if !op.fields.contains_key("to_z") {
                report.add_error(
                    "CNC-U14",
                    "missing_required_parameter",
                    format!("Operation '{}' requires explicit 'to_z'.", op.kind),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    None,
                );
            }
        }
        _ => {}
    }

    // 9. Inverted Z bounds (Bug #20)
    if matches!(
        op.kind.as_str(),
        "pocket" | "rest_pocket" | "profile_outside" | "profile_inside" | "slot" | "level_rough" | "surface_finish"
    ) {
        if let Some(zb) = q_val(op.fields.get("z_bottom"), &[Dimension::Length]) {
            let zt = q_val(op.fields.get("z_top"), &[Dimension::Length]).unwrap_or(0.0);
            if zb >= zt - 1e-6 {
                report.add_error(
                    "CNC-M10",
                    "invalid_z_bounds",
                    format!(
                        "Operation '{}' z_bottom ({zb:.2}mm) must be strictly below z_top ({zt:.2}mm).",
                        op.kind
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Set `z_bottom` lower than `z_top` so the operation removes material."),
                );
            }
        }
    } else if matches!(op.kind.as_str(), "face_mill" | "face") {
        if let (Some(fz), Some(tz)) = (
            q_val(op.fields.get("from_z"), &[Dimension::Length]),
            q_val(op.fields.get("to_z"), &[Dimension::Length]),
        ) {
            if tz >= fz - 1e-6 {
                report.add_error(
                    "CNC-M10",
                    "invalid_z_bounds",
                    format!(
                        "Operation '{}' to_z ({tz:.2}mm) must be strictly below from_z ({fz:.2}mm).",
                        op.kind
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    None,
                );
            }
        }
    } else if op.kind == "back_face" {
        if let (Some(fz), Some(tz)) = (
            q_val(op.fields.get("from_z"), &[Dimension::Length]),
            q_val(op.fields.get("to_z"), &[Dimension::Length]),
        ) {
            if tz <= fz + 1e-6 {
                report.add_error(
                    "CNC-MT03",
                    "invalid_z_bounds",
                    format!("Operation 'back_face' to_z ({tz:.2}mm) must be strictly greater than from_z ({fz:.2}mm)."),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    None,
                );
            }
        }
    } else if op.kind == "thread" {
        if let (Some(zs), Some(ze)) = (
            q_val(op.fields.get("z_start"), &[Dimension::Length]),
            q_val(op.fields.get("z_end"), &[Dimension::Length]),
        ) {
            if (zs - ze).abs() < 1e-6 {
                report.add_error(
                    "CNC-L05",
                    "invalid_z_bounds",
                    format!("Thread z_start ({zs:.2}mm) and z_end ({ze:.2}mm) produce zero thread length."),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    None,
                );
            }
        }
    }
}

/// Validate that an explicit `feed` on a `tap` operation matches the thread pitch of `spec`.
fn validate_tap_feed_vs_pitch(
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    code: &str,
    s_title: &str,
    st_title: &str,
    report: &mut ValidationReport,
) {
    let spec = op
        .fields
        .get("spec")
        .or_else(|| tool.get("spec"))
        .and_then(EvalVal::as_str)
        .unwrap_or("");
    let Some(pitch) = parse_iso_metric(spec)
        .map(|(_, p)| p)
        .or_else(|| turning_geom::parse_thread_spec(spec).map(|t| t.pitch_mm))
    else {
        return;
    };
    let Some(fqty) = op.fields.get("feed").and_then(EvalVal::as_qty) else {
        return;
    };
    match fqty.dimension {
        Dimension::FeedPerRev => {
            if (fqty.value - pitch).abs() > 0.02 {
                report.add_error(
                    code,
                    "tap_feed_pitch_mismatch",
                    format!(
                        "Tap feed ({fqty}) does not match thread '{spec}' pitch ({pitch:.3} mm/rev) — would strip threads or break the tap."
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Set tap `feed` equal to the thread pitch in mm/rev (or omit `feed` to auto-compute from `spec`)."),
                );
            }
        }
        Dimension::FeedPerMin => {
            if let Some(sp) = op.fields.get("speed").and_then(EvalVal::as_qty) {
                if sp.dimension == Dimension::SpindleSpeed && sp.value > 0.0 {
                    let expected = sp.value * pitch;
                    if (fqty.value - expected).abs() > (expected * 0.02).max(1.0) {
                        report.add_error(
                            code,
                            "tap_feed_pitch_mismatch",
                            format!(
                                "Tap feed ({fqty}) does not match {spec} pitch × RPM ({expected:.1} mm/min at {:.0} rpm).",
                                sp.value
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
        _ => {}
    }
}

/// Axial length of a standard twist drill point cone (tip to full cylindrical shoulder).
/// Delegates to [`crate::turning_geom::drill_point_cone_mm`].
#[inline]
pub(crate) fn drill_point_cone_mm(dia_mm: f64, tip_angle_deg: f64) -> f64 {
    turning_geom::drill_point_cone_mm(dia_mm, tip_angle_deg)
}

/// Validate blind-hole tap bottoming against cylindrical drilled depth (`drill_depth - point_cone`).
/// - Hard error (`tap_bottoming_collision`) when shortfall > 0.50mm (tap chamfer bottoms in drill cone).
/// - Warning (`tap_tight_bottom_clearance`) when shortfall is in (0.25mm, 0.50mm].
#[allow(clippy::too_many_arguments)]
fn check_tap_blind_bottoming(
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    pilot_dia: f64,
    pilot_depth: f64,
    pilot_tip_angle_deg: f64,
    tap_depth: f64,
    code: &str,
    loc_label: &str,
    s_title: &str,
    st_title: &str,
    report: &mut ValidationReport,
) {
    let is_through = op.fields.get("through").and_then(EvalVal::as_bool).unwrap_or(false);
    if is_through || pilot_dia <= 0.0 || pilot_depth <= 0.0 || tap_depth <= 0.0 {
        return;
    }
    let spec = op
        .fields
        .get("spec")
        .or_else(|| tool.get("spec"))
        .and_then(EvalVal::as_str)
        .unwrap_or("");
    let pitch = parse_iso_metric(spec).map(|(_, p)| p).unwrap_or(1.0);
    let lead_threads = tool
        .get("lead_threads")
        .and_then(EvalVal::as_qty)
        .map(|q| q.value)
        .unwrap_or(2.5);
    let cone_mm = turning_geom::drill_point_cone_mm(pilot_dia, pilot_tip_angle_deg);
    let cyl_depth = (pilot_depth - cone_mm).max(0.0);
    let req_cyl = tap_depth + lead_threads * pitch;
    let Err(shortfall) = turning_geom::blind_tap_clearance_check(
        pilot_depth,
        pilot_dia,
        pilot_tip_angle_deg,
        tap_depth,
        pitch,
        lead_threads,
    ) else {
        return;
    };

    if shortfall > 0.50 {
        report.add_error(
            code,
            "tap_bottoming_collision",
            format!(
                "Blind tap '{spec}' {loc_label} bottoms into drill cone: full-thread depth ({tap_depth:.2}mm) + {lead_threads:.1} lead threads ({:.2}mm) requires {req_cyl:.2}mm cylindrical hole depth, but Ø{pilot_dia:.2}mm drill ({pilot_depth:.2}mm deep, {pilot_tip_angle_deg:.0}° cone = {cone_mm:.2}mm) only leaves {cyl_depth:.2}mm cylindrical depth (short by {shortfall:.2}mm).",
                lead_threads * pitch
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some(&format!(
                "Increase pilot drill depth to at least {:.1}mm (or set `through: true` if this is a through-hole).",
                req_cyl + cone_mm + 0.5
            )),
        );
    } else if shortfall > 0.25 {
        report.add_warning(
            code,
            "tap_tight_bottom_clearance",
            format!(
                "Blind tap '{spec}' {loc_label} has tight bottom clearance: {req_cyl:.2}mm required cylindrical depth vs {cyl_depth:.2}mm available above Ø{pilot_dia:.2}mm drill point cone ({cone_mm:.2}mm; short by {shortfall:.2}mm).",
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some(&format!(
                "Deepen pilot drill by ~{:.1}mm for safe chip clearance at the hole bottom.",
                shortfall + 0.5
            )),
        );
    }
}

fn turning_tool_envelope_from_tool(
    tool: &HashMap<String, EvalVal>,
    is_id: bool,
    turret: turning_geom::TurretPosition,
    default_mounting: turning_geom::ToolMounting,
) -> Option<TurningToolEnvelope> {
    if crate::process_health::tool_is_udrill(tool) {
        // Indexable U-drill eccentric boring does not use an ISO rhombic boring-bar wedge envelope.
        return None;
    }
    let insert_code = tool.get("insert").and_then(EvalVal::as_str);
    let eff_hand = turning_geom::resolve_effective_tool_hand(tool, turret, default_mounting);
    let approach_deg = q_val(tool.get("approach"), &[Dimension::Angle]);
    let default_nose = if is_id { 0.4 } else { 0.8 };
    let nose_rad = q_val(tool.get("nose_rad"), &[Dimension::Length])
        .or_else(|| q_val(tool.get("tip_rad"), &[Dimension::Length]))
        .unwrap_or(default_nose);
    TurningToolEnvelope::from_tool_params(
        insert_code,
        Some(eff_hand.as_str()),
        approach_deg,
        nose_rad,
        is_id,
    )
    .ok()
}

/// Shop-floor safety & process validation rules shared across Milling, Lathe, and Mill-Turn
/// for indexable U-drills (`u_drill` / `indexable_drill`):
/// - `udrill_peck_discouraged`: warn if explicit `peck` causes multi-peck retracts (`peck < depth`; pecking chips/breaks indexable inserts)
/// - `udrill_needs_tsc`: warn if coolant is off/mist/air or `depth > 2.0 * D` without through-spindle coolant
/// - `udrill_ld_limit`: warn if hole depth exceeds standard `5.0 * D` max U-drill L/D
#[allow(clippy::too_many_arguments)]
fn validate_udrill_common_safety(
    op: &ExpandedOp,
    tool_name: &str,
    tool: &HashMap<String, EvalVal>,
    depth_mm: f64,
    code: &str,
    s_title: &str,
    st_title: &str,
    report: &mut ValidationReport,
) {
    if !crate::process_health::tool_is_udrill(tool) {
        return;
    }
    let tdia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(0.0);

    // 1. No full-retract peck on indexable U-drills (only when peck < depth so actual pecking occurs;
    //    when peck >= depth, the hole finishes in a single continuous plunge with zero peck retracts)
    if let Some(peck_v) = q_val(op.fields.get("peck"), &[Dimension::Length]) {
        if peck_v > 1e-6 && (depth_mm <= 1e-6 || peck_v < depth_mm - 1e-6) {
            report.add_warning(
                code,
                "udrill_peck_discouraged",
                format!(
                    "Indexable U-drill '{tool_name}' has explicit peck ({peck_v:.2}mm) — pecking shocks and chips/breaks indexable carbide inserts."
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Omit `peck` and run continuous feed with `coolant: through_spindle` instead of G83 pecking."),
            );
        }
    }

    // 2. Through-spindle coolant advisory
    let cool = op
        .fields
        .get("coolant")
        .and_then(EvalVal::as_str)
        .unwrap_or("")
        .to_ascii_lowercase();
    let is_tsc = crate::process_health::is_tsc_coolant(op, Some(tool));
    let bad_cool = matches!(cool.as_str(), "off" | "dry" | "mist" | "air");
    let deep_no_tsc = tdia > 0.5 && depth_mm > 2.0 * tdia + 1e-6 && !is_tsc;
    if bad_cool {
        report.add_warning(
            code,
            "udrill_needs_tsc",
            format!(
                "Indexable U-drill '{tool_name}' is running with coolant '{cool}' — U-drills require high-pressure through-spindle coolant to flush chips and prevent insert fracture."
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Set `coolant: through_spindle` (or at minimum high-pressure flood on shallow <= 2×D holes)."),
        );
    } else if deep_no_tsc {
        report.add_warning(
            code,
            "udrill_needs_tsc",
            format!(
                "Indexable U-drill '{tool_name}' (Ø{tdia:.1}mm) drills {depth_mm:.1}mm ({:.1}×D > 2.0×D) without through-spindle coolant — severe chip-packing and insert breakage risk.",
                depth_mm / tdia
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Enable `coolant: through_spindle` for U-drill holes deeper than 2.0×D."),
        );
    }

    // 3. L/D depth limit check (> 5.0 * D)
    if tdia > 0.5 && depth_mm > 5.0 * tdia + 1e-6 {
        report.add_warning(
            code,
            "udrill_ld_limit",
            format!(
                "Indexable U-drill '{tool_name}' (Ø{tdia:.1}mm) hole depth {depth_mm:.1}mm ({:.2}×D) exceeds standard 5.0×D U-drill limit ({:.1}mm).",
                depth_mm / tdia,
                5.0 * tdia
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Keep U-drill depth <= 5.0×D or switch to a deep-hole solid carbide / gun drill."),
        );
    }
}

/// Lathe / Mill-Turn eccentric offset boring validation for `u_drill` / `indexable_drill`.
#[allow(clippy::too_many_arguments)]
fn validate_udrill_eccentric_bore(
    op: &ExpandedOp,
    tool_name: &str,
    tool: &HashMap<String, EvalVal>,
    pname: &str,
    prof: &EvaluatedProfile,
    bore_depth_mm: f64,
    s_title: &str,
    st_title: &str,
    report: &mut ValidationReport,
) {
    if !crate::process_health::tool_is_udrill(tool) {
        return;
    }
    let tdia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(0.0);
    let min_bore_d = prof.segments.iter().map(|s| s.dia_mm).reduce(f64::min).unwrap_or(0.0);
    let max_bore_d = prof.segments.iter().map(|s| s.dia_mm).reduce(f64::max).unwrap_or(0.0);

    if tdia > 0.5 && min_bore_d < tdia - 1e-6 {
        report.add_error(
            "CNC-L04",
            "udrill_bore_smaller_than_tool",
            format!(
                "Target bore profile '{pname}' minimum diameter (Ø{min_bore_d:.2}mm) is smaller than U-drill '{tool_name}' diameter (Ø{tdia:.2}mm)."
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Use a U-drill smaller than or equal to the target bore diameter, or use an `id_bore` boring bar."),
        );
    } else if tdia > 0.5 {
        let radial_offset = ((max_bore_d - tdia) * 0.5).max(0.0);
        let safe_radial_limit = 1.5_f64.max(0.10 * tdia);
        if radial_offset > safe_radial_limit + 1e-6 {
            report.add_warning(
                "CNC-L17",
                "udrill_eccentric_oversize_limit",
                format!(
                    "Eccentric U-drill '{tool_name}' (Ø{tdia:.2}mm) radial offset ({radial_offset:.2}mm to bore Ø{max_bore_d:.2}mm) exceeds safe oversize limit ({safe_radial_limit:.2}mm radial / Ø{:.2}mm max) — risk of center-core pillar interference and insert fracture.",
                    tdia + 2.0 * safe_radial_limit
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Keep U-drill eccentric radial shift within max(1.5mm, 0.10×D), or finish opening the bore with an `id_bore` bar."),
            );
        }
    }

    if let Some(md) = q_val(tool.get("max_depth"), &[Dimension::Length])
        .or_else(|| q_val(tool.get("reach"), &[Dimension::Length]))
    {
        if bore_depth_mm > md + 1e-6 {
            report.add_error(
                "CNC-L04",
                "lathe_boring_bar_reach",
                format!(
                    "Eccentric U-drill bore depth ({bore_depth_mm:.2}mm) exceeds U-drill '{tool_name}' max_depth/reach ({md:.2}mm)."
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Use a longer-reach U-drill or reduce bore depth."),
            );
        }
    }

    if op.kind == "bore_finish" {
        report.add_warning(
            "CNC-L17",
            "udrill_bore_finish_tolerance",
            format!(
                "Operation 'bore_finish' uses indexable U-drill '{tool_name}' — eccentric U-drill boring typically holds ±0.10–0.20mm tolerance; use a dedicated `id_bore` finishing bar for tight bore tolerances."
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Follow eccentric U-drill roughing with a dedicated `id_bore` finishing bar when tight IT7/IT8 tolerance or fine Ra is required."),
        );
    }

    validate_udrill_common_safety(op, tool_name, tool, bore_depth_mm, "CNC-L17", s_title, st_title, report);
}

/// Enforce Issue #20 turning insert & approach-angle profile accessibility (`CNC-L15`).
#[allow(clippy::too_many_arguments)]
fn validate_turning_profile_accessibility(
    op: &ExpandedOp,
    tool_name: &str,
    tool: &HashMap<String, EvalVal>,
    pname: &str,
    prof: &EvaluatedProfile,
    expected_side: &str,
    headstock: HeadstockSide,
    turret: turning_geom::TurretPosition,
    default_mounting: turning_geom::ToolMounting,
    prior_od_profile: Option<&EvaluatedProfile>,
    bar_front_z: f64,
    relief_zones: &[turning_geom::ClearedReliefZone],
    stock_rad: Option<f64>,
    s_title: &str,
    st_title: &str,
    report: &mut ValidationReport,
) {
    let is_id = expected_side.eq_ignore_ascii_case("id");
    let Some(env) = turning_tool_envelope_from_tool(tool, is_id, turret, default_mounting) else {
        return;
    };
    let segs: Vec<(f64, f64)> = prof
        .segments
        .iter()
        .map(|s| (s.dia_mm * 0.5, s.z_mm))
        .collect();
    let prior_segs: Vec<(f64, f64)> = if !is_id {
        prior_od_profile
            .filter(|pp| pp.name != prof.name)
            .map(|pp| pp.segments.iter().map(|s| (s.dia_mm * 0.5, s.z_mm)).collect())
            .unwrap_or_default()
    } else {
        Vec::new()
    };
    let live_ctx = turning_geom::LiveWorkpieceContext {
        prior_profile_pts: &prior_segs,
        bar_front_z,
        stock_rad,
        relief_zones,
    };
    let violations = turning_geom::check_turning_profile_accessibility_with_relief(
        &segs,
        expected_side,
        &env,
        headstock,
        &live_ctx,
    );
    let disp_env = TurningToolEnvelope {
        edge_len_mm: env.edge_len_mm.min(9.5),
        shank_len_mm: 0.0,
        ..env.clone()
    };
    for v in violations {
        // Build a crisp rhombic insert polygon (trimming out zero-length shank duplicates and closing the back corner)
        let raw_poly = disp_env.wedge_polygon_at(v.rad_mm, v.z_mm, expected_side, headstock);
        let mut wedge_pts: Vec<(f64, f64)> = Vec::with_capacity(raw_poly.len() + 1);
        for pt in raw_poly {
            if wedge_pts
                .last()
                .map_or(true, |prev| (prev.0 - pt.0).hypot(prev.1 - pt.1) > 1e-3)
            {
                wedge_pts.push(pt);
            }
        }
        let mut angle_cue: Option<crate::diagnostics::DiagnosticAngleCue> = None;
        if wedge_pts.len() >= 3 && !env.insert.is_round {
            let p_lead = wedge_pts[0];
            let p_trail = *wedge_pts.last().unwrap();
            let fmt_deg = |d: f64| {
                if (d - d.round()).abs() < 0.05 {
                    format!("{:.0}°", d.round())
                } else {
                    format!("{:.1}°", d)
                }
            };
            let r2 = |x: f64| (x * 100.0).round() / 100.0;
            if v.kind == "trailing_clearance" || v.kind == "wedge_gouge" || v.kind == "wedge_overlap" {
                angle_cue = Some(crate::diagnostics::DiagnosticAngleCue {
                    origin_rz: [r2(v.rad_mm), r2(v.z_mm)],
                    edge_end_rz: [r2(p_trail.0), r2(p_trail.1)],
                    ref_end_rz: [r2(v.rad_mm), r2(p_trail.1)],
                    clearance_deg: v.tool_clearance_deg,
                    wall_deg: v.required_angle_deg,
                    overlap_mm: v.radial_overlap_mm,
                    label: format!("{} back clearance", fmt_deg(v.tool_clearance_deg)),
                });
            } else if v.kind == "leading_approach" {
                angle_cue = Some(crate::diagnostics::DiagnosticAngleCue {
                    origin_rz: [r2(v.rad_mm), r2(v.z_mm)],
                    edge_end_rz: [r2(p_lead.0), r2(p_lead.1)],
                    ref_end_rz: [r2(v.rad_mm), r2(p_lead.1)],
                    clearance_deg: v.tool_clearance_deg,
                    wall_deg: v.required_angle_deg,
                    overlap_mm: v.radial_overlap_mm,
                    label: format!("{} approach", fmt_deg(v.tool_clearance_deg)),
                });
            }
            // Rhombic/square inserts (C, D, V, W, S) close at a 4th back corner;
            // triangular inserts (T = 60° TNMG/TCMT/TPMT) close cleanly as a 3-sided triangle!
            if env.insert.shape_char != 'T' {
                let p_back = (p_lead.0 + p_trail.0 - v.rad_mm, p_lead.1 + p_trail.1 - v.z_mm);
                wedge_pts.push(p_back);
            }
        }
        let wedge_poly: Vec<[f64; 2]> = wedge_pts
            .into_iter()
            .map(|(r, z)| [(r * 100.0).round() / 100.0, (z * 100.0).round() / 100.0])
            .collect();

        // Extract local commanded profile polyline around the violating segment (clipped +/-18mm axially)
        let mut prof_local: Vec<[f64; 2]> = Vec::new();
        let seg_i = v.segment_index.min(segs.len().saturating_sub(2));
        let lo_i = seg_i.saturating_sub(1);
        let hi_i = (seg_i + 2).min(segs.len().saturating_sub(1));
        for idx in lo_i..=hi_i {
            let (pr, pz) = segs[idx];
            // Clip long straight runs to +/-18mm around the clash Z so the local commanded wall pops clearly
            let mut rz = [pr, pz];
            if idx == lo_i && idx < seg_i && (pz - segs[seg_i].1).abs() > 18.0 {
                let t = 18.0 / (pz - segs[seg_i].1).abs();
                rz = [
                    segs[seg_i].0 + (pr - segs[seg_i].0) * t,
                    segs[seg_i].1 + (pz - segs[seg_i].1) * t,
                ];
            } else if idx == hi_i && idx > seg_i + 1 && (pz - segs[seg_i + 1].1).abs() > 18.0 {
                let t = 18.0 / (pz - segs[seg_i + 1].1).abs();
                rz = [
                    segs[seg_i + 1].0 + (pr - segs[seg_i + 1].0) * t,
                    segs[seg_i + 1].1 + (pz - segs[seg_i + 1].1) * t,
                ];
            }
            prof_local.push([(rz[0] * 100.0).round() / 100.0, (rz[1] * 100.0).round() / 100.0]);
        }

        let fmt_deg_msg = |d: f64| {
            if (d - d.round()).abs() < 0.05 {
                format!("{:.0}°", d.round())
            } else {
                format!("{:.1}°", d)
            }
        };
        let concise_msg = match v.kind {
            "trailing_clearance" => format!(
                "Insert back-edge clash on '{pname}' at Z={:.2}mm (Ø{:.2}mm): '{tool_name}' ({}) has only {} back clearance and cannot cut a {} drop — insert digs {:.1}mm radially into the shoulder.",
                v.z_mm,
                v.rad_mm * 2.0,
                env.insert.code,
                fmt_deg_msg(v.tool_clearance_deg),
                fmt_deg_msg(v.required_angle_deg),
                v.radial_overlap_mm,
            ),
            "leading_approach" => format!(
                "Insert front-edge clash on '{pname}' at Z={:.2}mm (Ø{:.2}mm): '{tool_name}' ({}) has {} approach and cannot cut a {} shoulder — insert digs {:.1}mm into the wall.",
                v.z_mm,
                v.rad_mm * 2.0,
                env.insert.code,
                fmt_deg_msg(v.tool_clearance_deg),
                fmt_deg_msg(v.required_angle_deg),
                v.radial_overlap_mm,
            ),
            "insert_rubbing" => format!(
                "Insert rubbing on '{pname}': '{tool_name}' ({}) at {} approach has negative back clearance ({}) and rubs even a straight cut.",
                env.insert.code,
                fmt_deg_msg(env.approach_deg),
                fmt_deg_msg(env.trailing_clearance_deg),
            ),
            "wedge_overlap" => format!(
                "Insert back-edge clash on '{pname}' at Z={:.2}mm (Ø{:.2}mm): '{tool_name}' ({}) has only {} back clearance and digs {:.1}mm radially into the adjacent flange/stock.",
                v.z_mm,
                v.rad_mm * 2.0,
                env.insert.code,
                fmt_deg_msg(v.tool_clearance_deg),
                v.radial_overlap_mm,
            ),
            _ => format!(
                "Insert/holder clash on '{pname}' at Z={:.2}mm (Ø{:.2}mm): '{tool_name}' ({}) overlaps the part by {:.1}mm radially.",
                v.z_mm,
                v.rad_mm * 2.0,
                env.insert.code,
                v.radial_overlap_mm,
            ),
        };
        let badge_label = match v.kind {
            "trailing_clearance" | "wedge_overlap" => {
                format!("CNC-L15 · Back-edge clash ({:.1}mm deep)", v.radial_overlap_mm)
            }
            "leading_approach" => format!("CNC-L15 · Front-edge clash ({:.1}mm deep)", v.radial_overlap_mm),
            _ => format!("CNC-L15 · Insert clash ({:.1}mm deep)", v.radial_overlap_mm),
        };

        report.add_error(
            "CNC-L15",
            "lathe_insert_geometry_collision",
            concise_msg,
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some(&v.hint),
        );
        report.attach_last_location(DiagnosticLocation {
            setup_index: None,
            x: (v.rad_mm * 100.0).round() / 100.0,
            y: 0.0,
            z: (v.z_mm * 100.0).round() / 100.0,
            dia: Some((v.rad_mm * 200.0).round() / 100.0),
            overlay_kind: Some("insert_wedge".into()),
            short_label: Some(badge_label),
            wedge_rz: Some(wedge_poly),
            profile_rz: if prof_local.len() >= 2 { Some(prof_local) } else { None },
            angle_cue,
            radius_mm: None,
            z_span: None,
            ..Default::default()
        });
    }
}

/// Evaluate Euler-Bernoulli cantilever beam deflection & slenderness ($L/D$) on lathe OD cuts (`CNC-L12`).
#[allow(clippy::too_many_arguments)]
fn validate_lathe_cut_deflection(
    op: &ExpandedOp,
    candidates: &[(f64, f64, f64)], // (z_mm, live_od_mm, bore_mm)
    jaw_z: f64,
    doc_mm: f64,
    feed_mm_rev: f64,
    material: &turning_geom::MaterialMechanics,
    tailstock_active: bool,
    steady_rest: bool,
    s_title: &str,
    st_title: &str,
    report: &mut ValidationReport,
) {
    if steady_rest || candidates.is_empty() {
        return;
    }
    // The tailstock centre sits in the front face (Z0), not at the last station cut: a single
    // groove or thread station would otherwise be treated as sitting on the centre (no deflection).
    let total_span = candidates
        .iter()
        .map(|&(z, _, _)| (z - jaw_z).max(0.0))
        .fold(0.0_f64, f64::max)
        .max((0.0 - jaw_z).max(0.0));

    let mut worst: Option<(f64, turning_geom::BeamDeflectionResult)> = None;
    for &(z_mm, live_od, bore_mm) in candidates {
        if live_od < 1.0 {
            continue;
        }
        let overhang = (z_mm - jaw_z).max(0.0);
        if overhang <= 1e-3 {
            continue;
        }
        let mut res = if tailstock_active && total_span > 1e-3 {
            // Fixed-pinned beam (fixed at chuck jaws, pinned at tailstock live center):
            // points right on the live center (u -> 1) are directly supported (zero deflection);
            // peak compliance occurs near mid-span (u ≈ 0.586).
            let u = (overhang / total_span).clamp(0.0, 1.0);
            let pos_scale = turning_geom::tailstock_compliance_scale(u);
            // Use the full between-centers span for L/D at unsupported mid-span stations,
            // scaled by local compliance so a short thin nose pinned on the live center doesn't
            // masquerade as a uniform thin wire along the entire bar.
            let mut r = turning_geom::evaluate_lathe_beam_deflection(
                total_span,
                live_od,
                bore_mm,
                doc_mm,
                feed_mm_rev,
                material,
                true,
            );
            r.deflection_mm *= pos_scale;
            if pos_scale < 0.25 {
                // Directly supported at the chuck face or live center tip — not mid-span whip.
                r.ld_ratio = overhang / live_od.max(0.5);
                r.ld_ratio *= pos_scale * 4.0;
            }
            r
        } else {
            turning_geom::evaluate_lathe_beam_deflection(
                overhang,
                live_od,
                bore_mm,
                doc_mm,
                feed_mm_rev,
                material,
                false,
            )
        };
        if tailstock_active && total_span > 1e-3 {
            res.overhang_mm = total_span;
        }
        let replace = match worst {
            None => true,
            Some((_, prev)) => {
                // Rank by severity: higher deflection or higher L/D
                (res.ld_ratio > prev.ld_ratio + 1e-6 && res.deflection_mm >= prev.deflection_mm * 0.5)
                    || res.deflection_mm > prev.deflection_mm + 1e-6
            }
        };
        if replace {
            worst = Some((z_mm, res));
        }
    }
    let Some((worst_z, res)) = worst else {
        return;
    };

    if tailstock_active {
        // With tailstock live center active, only warn when mid-span L/D > 10 AND cutting load
        // causes meaningful radial push-off (> 0.035mm), or extreme whip (L/D > 16).
        if (res.ld_ratio > 10.0 + 1e-6 && res.deflection_mm > 0.035) || res.ld_ratio > 16.0 + 1e-6 {
            report.add_warning(
                "CNC-L12",
                "lathe_chatter_deflection_risk",
                format!(
                    "Slender shaft '{}' at Z={worst_z:.1}mm has mid-span L/D={:.2} (L={:.1}mm between jaws & live center, Ø{:.1}mm, est. radial push-off {:.3}mm) — chatter risk even with tailstock active.",
                    op.kind, res.ld_ratio, res.overhang_mm, res.eff_od_mm, res.deflection_mm
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Reduce depth of cut/feed, shorten stick-out, or add a steady rest (`workholding { steady_rest: true }`) to prevent mid-span whip and chatter."),
            );
            report.attach_last_location(DiagnosticLocation {
                setup_index: None,
                x: (res.eff_od_mm * 50.0).round() / 100.0,
                y: 0.0,
                z: (worst_z * 100.0).round() / 100.0,
                dia: Some((res.eff_od_mm * 100.0).round() / 100.0),
                overlay_kind: Some("zone_ring".into()),
                short_label: Some(format!("CNC-L12 · L/D {:.1} chatter", res.ld_ratio)),
                wedge_rz: None,
                profile_rz: None,
                angle_cue: None,
                radius_mm: Some((res.eff_od_mm * 50.0).round() / 100.0),
                z_span: None,
                ..Default::default()
            });
        }
        return;
    }

    // Unsupported cantilever cut (!tailstock_active && !steady_rest)
    if (res.ld_ratio > 6.5 + 1e-6 && res.deflection_mm > 0.20 + 1e-6) || res.ld_ratio > 8.0 + 1e-6 {
        report.add_error(
            "CNC-L12",
            "lathe_severe_overhang_deflection",
            format!(
                "Severe unsupported overhang in '{}' at Z={worst_z:.1}mm: L={:.1}mm from chuck jaws on live Ø{:.1}mm (L/D={:.2}, est. radial push-off {:.3}mm in {}) — high risk of part bending, chatter, or ejection.",
                op.kind, res.overhang_mm, res.eff_od_mm, res.ld_ratio, res.deflection_mm, material.name
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Center-drill and engage a tailstock live center (`tailstock { action: engage }`) or steady rest (`workholding { steady_rest: true }`), or shorten bar stick-out."),
        );
        report.attach_last_location(DiagnosticLocation {
            setup_index: None,
            x: (res.eff_od_mm * 50.0).round() / 100.0,
            y: 0.0,
            z: (worst_z * 100.0).round() / 100.0,
            dia: Some((res.eff_od_mm * 100.0).round() / 100.0),
            overlay_kind: Some("zone_ring".into()),
            short_label: Some(format!("CNC-L12 · L/D {:.1} deflection", res.ld_ratio)),
            wedge_rz: None,
            profile_rz: None,
            angle_cue: None,
            radius_mm: Some((res.eff_od_mm * 50.0).round() / 100.0),
            z_span: None,
            ..Default::default()
        });
    } else if res.ld_ratio > 3.5 + 1e-6 || res.deflection_mm > 0.05 + 1e-6 {
        report.add_warning(
            "CNC-L12",
            "lathe_chatter_deflection_risk",
            format!(
                "Unsupported overhang chatter/deflection risk in '{}' at Z={worst_z:.1}mm: L={:.1}mm from chuck jaws on live Ø{:.1}mm (L/D={:.2}, est. radial push-off {:.3}mm in {}).",
                op.kind, res.overhang_mm, res.eff_od_mm, res.ld_ratio, res.deflection_mm, material.name
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Engage a tailstock live center (`center_drill` + `tailstock { action: engage }`), reduce depth of cut/feed, or shorten overhang."),
        );
        report.attach_last_location(DiagnosticLocation {
            setup_index: None,
            x: (res.eff_od_mm * 50.0).round() / 100.0,
            y: 0.0,
            z: (worst_z * 100.0).round() / 100.0,
            dia: Some((res.eff_od_mm * 100.0).round() / 100.0),
            overlay_kind: Some("zone_ring".into()),
            short_label: Some(format!("CNC-L12 · L/D {:.1} chatter", res.ld_ratio)),
            wedge_rz: None,
            profile_rz: None,
            angle_cue: None,
            radius_mm: Some((res.eff_od_mm * 50.0).round() / 100.0),
            z_span: None,
            ..Default::default()
        });
    }
}

/// Return `(min_od, max_od)` across axial range `[z_lo, z_hi]` from the turned OD profile
/// (skipping pure-radial face segments at endpoints so Z=0 front-face `dia 0 -> dia 24` does not skew min_od).
fn od_dia_range_on_z(
    prof: Option<&EvaluatedProfile>,
    z_lo: f64,
    z_hi: f64,
    fallback_stock_dia: Option<f64>,
) -> Option<(f64, f64)> {
    let lo = z_lo.min(z_hi);
    let hi = z_lo.max(z_hi);
    let Some(p) = prof else {
        return fallback_stock_dia.map(|d| (d, d));
    };
    let mut min_d = f64::INFINITY;
    let mut max_d = f64::NEG_INFINITY;
    for pair in p.segments.windows(2) {
        let (a, b) = (&pair[0], &pair[1]);
        let dz = b.z_mm - a.z_mm;
        if dz.abs() > 1e-6 {
            let seg_lo = a.z_mm.min(b.z_mm);
            let seg_hi = a.z_mm.max(b.z_mm);
            let ov_lo = lo.max(seg_lo);
            let ov_hi = hi.min(seg_hi);
            if ov_hi >= ov_lo - 1e-5 {
                let t0 = ((ov_lo - a.z_mm) / dz).clamp(0.0, 1.0);
                let t1 = ((ov_hi - a.z_mm) / dz).clamp(0.0, 1.0);
                let d0 = a.dia_mm + t0 * (b.dia_mm - a.dia_mm);
                let d1 = a.dia_mm + t1 * (b.dia_mm - a.dia_mm);
                min_d = min_d.min(d0).min(d1);
                max_d = max_d.max(d0).max(d1);
            }
        } else {
            // Vertical shoulder strictly inside the Z interval (not at the endpoints)
            let z = a.z_mm;
            if z > lo + 1e-3 && z < hi - 1e-3 {
                let top_d = a.dia_mm.max(b.dia_mm);
                max_d = max_d.max(top_d);
            }
        }
    }
    if min_d.is_finite() && max_d.is_finite() {
        Some((min_d, max_d))
    } else {
        fallback_stock_dia.map(|d| (d, d))
    }
}

/// Check that a pocket with `islands` leaves non-empty machinable clearance for the tool (Bug #20).
fn validate_pocket_islands_clearance(
    op: &ExpandedOp,
    prog: &ExpandedProgram,
    setup: Option<&ExpandedSetup>,
    tool_name: &str,
    tool: &HashMap<String, EvalVal>,
    s_title: &str,
    st_title: &str,
    report: &mut ValidationReport,
) {
    let Some(EvalVal::List(island_vals)) = op.fields.get("islands") else {
        return;
    };
    if island_vals.is_empty() {
        return;
    }
    let Some(bname) = op
        .fields
        .get("boundary")
        .or_else(|| op.fields.get("contour"))
        .and_then(EvalVal::as_str)
    else {
        return;
    };
    let Some(pcont) = prog.contours.get(bname) else {
        return;
    };
    let Some(ppoly) = contour_to_polygon(pcont) else {
        return;
    };
    let Some((px0, px1, py0, py1)) = polygon_bounds(&ppoly) else {
        return;
    };
    let Some(tdia) = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]) else {
        return;
    };
    let lw = q_val(op.fields.get("leave_wall"), &[Dimension::Length]).unwrap_or(0.0).max(0.0);
    let req = tdia * 0.5 + lw - 0.05;

    let mut island_polys: Vec<(String, Vec<(f64, f64)>)> = Vec::new();
    for iv in island_vals {
        if let Some(iname) = iv.as_str() {
            if let Some(icont) = prog.contours.get(iname) {
                if let Some(ipoly) = contour_to_polygon(icont) {
                    // Immediate check: island completely covers the pocket boundary
                    let covers_all = ppoly
                        .iter()
                        .all(|&(x, y)| point_to_polygon_signed_dist(x, y, &ipoly) <= 1e-3);
                    if covers_all || polygon_signed_area(&ipoly).abs() >= polygon_signed_area(&ppoly).abs() - 1e-3 {
                        if covers_all {
                            report.add_error(
                                "CNC-M10",
                                "mill_pocket_island_larger_than_pocket",
                                format!(
                                    "Island '{iname}' completely covers pocket '{bname}' — operation would produce no cutting moves."
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Reduce the island dimensions or enlarge the pocket boundary."),
                            );
                            return;
                        }
                    }
                    island_polys.push((iname.to_string(), ipoly));
                }
            }
        }
    }
    if island_polys.is_empty() {
        return;
    }

    // Grid check: verify at least one tool-center point exists inside pocket and outside all islands.
    // For open-sided pockets (`open_sides: auto | [...]`), the cutter may legally overhang open
    // stock edges while still clearing all closed walls and every declared island.
    let open_info = if op.kind == "pocket" {
        setup
            .and_then(|su| crate::adaptive_mill::resolve_setup_stock_box_2d(prog, su, None))
            .map(|st| {
                let open = crate::adaptive_mill::resolve_open_pocket_edges(
                    op,
                    pcont,
                    &op.transform,
                    st,
                    tdia,
                    lw,
                );
                (st, open)
            })
            .filter(|(_, open)| open.any())
    } else {
        None
    };

    let mut found_fit = false;
    if let Some((st, open)) = open_info {
        let wppoly: Vec<(f64, f64)> = ppoly
            .iter()
            .map(|&(x, y)| op.transform.apply_xy(x, y))
            .collect();
        let wislands: Vec<Vec<(f64, f64)>> = island_polys
            .iter()
            .map(|(_, ip)| {
                ip.iter()
                    .map(|&(x, y)| op.transform.apply_xy(x, y))
                    .collect()
            })
            .collect();
        if let Some((wx0, wx1, wy0, wy1)) = polygon_bounds(&wppoly) {
            let over = tdia * 0.5 + lw + 1.0;
            let sx0 = if open.neg_x { wx0 - over } else { wx0 };
            let sx1 = if open.pos_x { wx1 + over } else { wx1 };
            let sy0 = if open.neg_y { wy0 - over } else { wy0 };
            let sy1 = if open.pos_y { wy1 + over } else { wy1 };
            let n = 36usize;
            let dx = (sx1 - sx0) / (n as f64);
            let dy = (sy1 - sy0) / (n as f64);
            'open_outer: for ix in 1..n {
                let x = sx0 + (ix as f64) * dx;
                for iy in 1..n {
                    let y = sy0 + (iy as f64) * dy;
                    let clears_closed = crate::adaptive_mill::open_pocket_signed_dist(
                        (x, y),
                        pcont,
                        &op.transform,
                        st,
                        open,
                        tdia,
                    )
                    .is_some_and(|d| d >= req);
                    if clears_closed
                        && point_to_polygon_signed_dist(x, y, &wppoly) <= tdia * 0.5 - 0.05
                        && wislands
                            .iter()
                            .all(|wip| point_to_polygon_signed_dist(x, y, wip) >= req)
                    {
                        found_fit = true;
                        break 'open_outer;
                    }
                }
            }
        }
    } else {
        let n = 28usize;
        let dx = (px1 - px0) / (n as f64);
        let dy = (py1 - py0) / (n as f64);
        'outer: for ix in 1..n {
            let x = px0 + (ix as f64) * dx;
            for iy in 1..n {
                let y = py0 + (iy as f64) * dy;
                if point_to_polygon_signed_dist(x, y, &ppoly) <= -req
                    && island_polys
                        .iter()
                        .all(|(_, ip)| point_to_polygon_signed_dist(x, y, ip) >= req)
                {
                    found_fit = true;
                    break 'outer;
                }
            }
        }
    }
    if !found_fit {
        report.add_error(
            "CNC-M10",
            "mill_pocket_island_no_clearance",
            format!(
                "Cutter '{tool_name}' (Ø{tdia:.2}mm) has no machinable clearance inside pocket '{bname}' around declared islands."
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Use a smaller-diameter cutter or reduce the island size so the tool can fit between walls."),
        );
    }
}

/// Check that a `slot` operation referencing a contour or explicit `width` fits the cutter diameter (Bug #20).
fn validate_slot_cutter_fit(
    op: &ExpandedOp,
    prog: &ExpandedProgram,
    tool_name: &str,
    tool: &HashMap<String, EvalVal>,
    s_title: &str,
    st_title: &str,
    report: &mut ValidationReport,
) {
    let Some(tdia) = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]) else {
        return;
    };
    if let Some(slot_w) = q_val(op.fields.get("width"), &[Dimension::Length]) {
        if tdia > slot_w + 1e-6 {
            report.add_error(
                "CNC-M10",
                "mill_slot_tool_oversize",
                format!(
                    "Cutter '{tool_name}' (Ø{tdia:.2}mm) is wider than slot width ({slot_w:.2}mm)."
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Select a cutter with diameter <= slot width."),
            );
            return;
        }
    }
    let Some(cname) = op
        .fields
        .get("path")
        .or_else(|| op.fields.get("contour"))
        .or_else(|| op.fields.get("boundary"))
        .and_then(EvalVal::as_str)
    else {
        return;
    };
    let Some(cont) = prog.contours.get(cname) else {
        return;
    };
    if let Some(min_span) = contour_min_span_mm(cont) {
        if tdia > min_span + 1e-6 {
            report.add_error(
                "CNC-M10",
                "mill_slot_tool_oversize",
                format!(
                    "Cutter '{tool_name}' (Ø{tdia:.2}mm) is wider than slot contour '{cname}' (min width {min_span:.2}mm)."
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Select a cutter with diameter <= slot width."),
            );
        }
    }
}

pub(crate) fn parse_tool_holder_stages(
    tool: &HashMap<String, EvalVal>,
    reach: Option<f64>,
) -> Vec<turning_geom::SteppedHolderStage> {
    let mut stages = Vec::new();
    if let Some(EvalVal::List(items)) = tool.get("holder_stages") {
        for item in items {
            if let EvalVal::Tuple(t) = item {
                if t.len() == 2 {
                    if let (Some(d), Some(z)) = (
                        q_val(Some(&t[0]), &[Dimension::Length, Dimension::Diameter]),
                        q_val(Some(&t[1]), &[Dimension::Length]),
                    ) {
                        stages.push(turning_geom::SteppedHolderStage {
                            dia_mm: d,
                            z_from_tip_mm: z,
                        });
                    }
                }
            }
        }
    }
    if let (Some(hd), Some(r)) = (
        q_val(tool.get("holder_dia"), &[Dimension::Length, Dimension::Diameter]),
        reach,
    ) {
        stages.push(turning_geom::SteppedHolderStage {
            dia_mm: hd,
            z_from_tip_mm: (r - 2.0).max(0.0),
        });
    }
    stages
}

/// 3-Tier Turning Cutting-Load, Insert-Capacity, Roughness & Spindle-Power Validator (`CNC-L16` / `CNC-L17`).
#[allow(clippy::too_many_arguments)]
fn validate_turning_cutting_load(
    op: &ExpandedOp,
    prog: &ExpandedProgram,
    tool_name: &str,
    tool: &HashMap<String, EvalVal>,
    stock_dia: Option<f64>,
    machine: Option<&crate::machines::MachineProfile>,
    s_title: &str,
    st_title: &str,
    report: &mut ValidationReport,
) {
    if matches!(
        op.kind.as_str(),
        "tailstock" | "dwell" | "thread" | "tap" | "ream" | "raw_toolpath" | "corner_break"
    ) {
        return;
    }

    let env = turning_geom::material_cutting_envelope(&prog.material);
    let machine_kw = q_val(prog.machine.get("spindle_power_kw"), &[Dimension::Count])
        .unwrap_or_else(|| machine.map(|m| m.rated_spindle_power_kw()).unwrap_or(11.0));
    let wiper = tool.get("wiper").and_then(EvalVal::as_bool).unwrap_or(false);
    let high_feed = tool.get("high_feed").and_then(EvalVal::as_bool).unwrap_or(false);
    let nose_rad = q_val(tool.get("nose_rad"), &[Dimension::Length]).unwrap_or(0.0);
    let tool_max_doc = q_val(tool.get("max_doc"), &[Dimension::Length]);
    let tool_max_feed = tool.get("max_feed").and_then(EvalVal::as_qty);
    let tool_vc_min = q_val(tool.get("vc_min"), &[Dimension::SurfaceSpeed]);
    let tool_vc_max = q_val(tool.get("vc_max"), &[Dimension::SurfaceSpeed]);

    let doc = q_val(op.fields.get("doc"), &[Dimension::Length])
        .or_else(|| q_val(op.fields.get("depth_of_cut"), &[Dimension::Length]));
    let speed = op.fields.get("speed").and_then(EvalVal::as_qty);
    let feed = op.fields.get("feed").and_then(EvalVal::as_qty);
    let ref_dia = stock_dia.unwrap_or(40.0).max(5.0);

    // Resolve surface speed Vc (m/min) and RPM
    let (vc_m_min, eff_rpm) = match speed {
        Some(q) if q.dimension == Dimension::SurfaceSpeed && q.value > 0.0 => {
            let rpm = (1000.0 * q.value) / (std::f64::consts::PI * ref_dia);
            (Some(q.value), Some(rpm))
        }
        Some(q) if q.dimension == Dimension::SpindleSpeed && q.value > 0.0 => {
            let vc = (std::f64::consts::PI * ref_dia * q.value) / 1000.0;
            (Some(vc), Some(q.value))
        }
        _ => (None, None),
    };

    // Resolve feed per rev (mm/rev)
    let feed_mm_rev = match feed {
        Some(q) if q.dimension == Dimension::FeedPerRev && q.value > 0.0 => Some(q.value),
        Some(q) if q.dimension == Dimension::FeedPerMin && q.value > 0.0 => {
            eff_rpm.filter(|&r| r > 1.0).map(|r| q.value / r)
        }
        _ => None,
    };

    // Tier 1: Tool-declared manufacturer box limits (max_doc, max_feed, vc_min/vc_max)
    if let (Some(d), Some(md)) = (doc, tool_max_doc) {
        if d > md + 1e-6 {
            report.add_error(
                "CNC-L16",
                "lathe_tool_max_doc_exceeded",
                format!(
                    "Operation '{}' depth of cut ({d:.2}mm) exceeds tool '{tool_name}' rated max_doc ({md:.2}mm).",
                    op.kind
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Reduce `doc` to <= tool `max_doc` or use a heavier insert."),
            );
        }
    }
    if let (Some(fq), Some(mfq)) = (feed, tool_max_feed) {
        // Compare in mm/rev so `feed: 300 mm/min` is still checked against `max_feed: 0.25 mm/rev`.
        let to_mm_rev = |q: &crate::units::Quantity| match q.dimension {
            Dimension::FeedPerRev => Some(q.value),
            Dimension::FeedPerMin => eff_rpm.filter(|&r| r > 1.0).map(|r| q.value / r),
            _ => None,
        };
        let (f, mf) = if fq.dimension == mfq.dimension {
            (Some(fq.value), Some(mfq.value))
        } else {
            (to_mm_rev(&fq), to_mm_rev(&mfq))
        };
        if let Some((f, mf)) = f.zip(mf).filter(|(f, mf)| *f > *mf + 1e-6) {
            let conv = if fq.dimension == mfq.dimension { String::new() } else { format!(" ≈ {f:.3} mm/rev vs {mf:.3} mm/rev") };
            report.add_error(
                "CNC-L16",
                "lathe_tool_max_feed_exceeded",
                format!(
                    "Operation '{}' feed ({fq}) exceeds tool '{tool_name}' rated max_feed ({mfq}){conv}.",
                    op.kind
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Reduce `feed` to <= tool `max_feed`."),
            );
        }
    }
    if let Some(vc) = vc_m_min {
        if let Some(vmin) = tool_vc_min {
            if vc < vmin - 1e-3 {
                report.add_error(
                    "CNC-L16",
                    "lathe_tool_vc_below_min",
                    format!(
                        "Operation '{}' cutting speed ({vc:.0} m/min) is below tool '{tool_name}' rated vc_min ({vmin:.0} m/min).",
                        op.kind
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    None,
                );
            }
        }
        if let Some(vmax) = tool_vc_max {
            if vc > vmax + 1e-3 {
                report.add_error(
                    "CNC-L16",
                    "lathe_tool_vc_exceeds_max",
                    format!(
                        "Operation '{}' cutting speed ({vc:.0} m/min) exceeds tool '{tool_name}' rated vc_max ({vmax:.0} m/min).",
                        op.kind
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    None,
                );
            }
        }
    }

    // Tier 1: Insert cutting-edge length DOC limit (od_turn / id_bore)
    let ttype = tool.get("type").and_then(EvalVal::as_str).unwrap_or("");
    if matches!(ttype, "od_turn" | "id_bore") {
        let insert_spec = tool
            .get("insert")
            .and_then(EvalVal::as_str)
            .and_then(|s| IsoInsertSpec::parse(s).ok())
            .unwrap_or_else(|| {
                if ttype == "id_bore" {
                    IsoInsertSpec::default_id_bore()
                } else {
                    IsoInsertSpec::default_od_turn()
                }
            });
        if let Some(d) = doc {
            let max_edge_doc = 0.85 * insert_spec.edge_len_mm;
            if d > max_edge_doc + 1e-6 {
                report.add_error(
                    "CNC-L16",
                    "lathe_insert_doc_exceeds_edge",
                    format!(
                        "Operation '{}' radial depth of cut ({d:.2}mm) exceeds 85% of insert {} cutting-edge length ({:.2}mm max for {:.1}mm edge) — toolholder clamp will crash into uncut stock.",
                        op.kind, insert_spec.code, max_edge_doc, insert_spec.edge_len_mm
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Reduce `doc` to fit comfortably within the insert cutting edge, or select a larger insert size."),
                );
            }
        }
    }

    // Tier 1 & Tier 2: Feed capacity vs insert/blade/drill geometry
    if let Some(fpr) = feed_mm_rev {
        match op.kind.as_str() {
            "face" | "back_face" | "turn_rough" | "turn_finish" | "bore_rough" | "bore_finish" => {
                let is_finish = matches!(op.kind.as_str(), "turn_finish" | "bore_finish");
                // Physical impossibility: feed > 2 * nose_rad cuts screw threads instead of turning,
                // or feed > 1.5 mm/rev without explicit wiper / high_feed rating.
                let nose_cap = if nose_rad > 0.05 { 2.0 * nose_rad } else { 1.5 };
                if !wiper && !high_feed && (fpr > 1.5 + 1e-6 || (nose_rad > 0.05 && fpr > nose_cap + 1e-6)) {
                    report.add_error(
                        "CNC-L16",
                        "lathe_feed_exceeds_insert_geometry",
                        format!(
                            "Operation '{}' feed ({fpr:.3} mm/rev) is physically impossible for tool '{tool_name}' (nose_rad={nose_rad:.2}mm, geometric ceiling {:.2} mm/rev) — would carve screw grooves or shatter the insert.",
                            op.kind,
                            nose_cap.min(1.5)
                        ),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some("Check for a decimal-point slip (e.g. 0.30 mm/rev vs 3.0 mm/rev), use a larger nose radius, or declare `wiper: true` / `high_feed: true` if using specialty tooling."),
                    );
                } else if tool_max_feed.is_none() && !wiper && !high_feed {
                    let soft_cap = if is_finish {
                        env.turn_feed_finish_max
                    } else {
                        env.turn_feed_rough_max
                    };
                    if fpr > soft_cap + 1e-6 {
                        report.add_warning(
                            "CNC-L17",
                            "lathe_aggressive_feed_warning",
                            format!(
                                "Operation '{}' feed ({fpr:.3} mm/rev) exceeds typical {} ceiling ({soft_cap:.2} mm/rev) for '{}'.",
                                op.kind, env.name, tool_name
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Verify insert chipbreaker & rigidity, or declare explicit `max_feed` / `wiper: true` on the tool."),
                        );
                    }
                }
                // Theoretical surface roughness check on finishing passes
                if is_finish && !wiper && nose_rad > 0.05 && fpr <= nose_cap + 1e-6 {
                    let ra_um = turning_geom::theoretical_turning_ra_um(fpr, nose_rad);
                    if ra_um > 6.3 {
                        report.add_warning(
                            "CNC-L17",
                            "lathe_finish_roughness_warning",
                            format!(
                                "Finishing pass '{}' at {fpr:.3} mm/rev on R{nose_rad:.2}mm nose yields theoretical surface roughness Ra ≈ {ra_um:.1} µm (> 6.3 µm).",
                                op.kind
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Lower finishing feed or increase insert `nose_rad` (or mark `wiper: true` for wiper geometry)."),
                        );
                    }
                }
            }
            "part_off" | "groove" => {
                let bw = q_val(tool.get("width"), &[Dimension::Length]).unwrap_or(3.0);
                let phys_cap = (0.15 * bw).max(0.25).min(0.45);
                if tool_max_feed.is_none() && fpr > phys_cap + 1e-6 {
                    report.add_error(
                        "CNC-L16",
                        "lathe_partoff_groove_feed_excessive",
                        format!(
                            "Operation '{}' radial plunge feed ({fpr:.3} mm/rev) exceeds safe blade limit ({phys_cap:.2} mm/rev for {bw:.1}mm blade '{tool_name}') — high risk of blade breakage.",
                            op.kind
                        ),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some("Use 0.05–0.15 mm/rev for grooving/parting, or declare an explicit `max_feed` on the blade."),
                    );
                }
            }
            "drill" | "center_drill" => {
                let ddia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(10.0);
                let drill_cap = (0.06 * ddia).max(0.15);
                if tool_max_feed.is_none() && fpr > drill_cap + 1e-6 {
                    report.add_error(
                        "CNC-L16",
                        "lathe_drill_feed_excessive",
                        format!(
                            "Operation '{}' feed ({fpr:.3} mm/rev) exceeds physical drill limit ({drill_cap:.2} mm/rev for Ø{ddia:.1}mm '{tool_name}') — drill will snap.",
                            op.kind
                        ),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some("Reduce drill feed to ~1–3% of drill diameter per revolution (e.g. 0.08–0.25 mm/rev)."),
                    );
                }
            }
            _ => {}
        }
    }

    // Tier 2: Material surface speed sanity & Spindle power estimate
    if let Some(vc) = vc_m_min {
        if tool_vc_min.is_none() && tool_vc_max.is_none()
            && matches!(op.kind.as_str(), "face" | "back_face" | "turn_rough" | "turn_finish" | "bore_rough" | "bore_finish")
        {
            if vc > env.turn_vc_m_min.1 * 1.25 {
                report.add_warning(
                    "CNC-L17",
                    "lathe_excessive_surface_speed",
                    format!(
                        "Operation '{}' cutting speed ({vc:.0} m/min) is far above typical carbide range for {} ({:.0}–{:.0} m/min).",
                        op.kind, env.name, env.turn_vc_m_min.0, env.turn_vc_m_min.1
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Confirm ceramic/CBN grade (`vc_max`) or reduce surface speed for carbide tooling."),
                );
            }
        }
        if let (Some(d), Some(fpr)) = (doc, feed_mm_rev) {
            let req_kw = turning_geom::estimate_turning_power_kw(
                env.specific_cutting_force_n_mm2,
                d,
                fpr,
                vc,
                0.80,
            );
            if req_kw > machine_kw * 1.10 {
                let mlabel = machine.map(|m| m.name.as_str()).unwrap_or("default lathe");
                report.add_warning(
                    "CNC-L17",
                    "lathe_spindle_power_exceeded",
                    format!(
                        "Operation '{}' estimated cutting power ({req_kw:.1} kW in {} at doc={d:.2}mm, f={fpr:.3}mm/rev, Vc={vc:.0}m/min) exceeds rated spindle power ({machine_kw:.1} kW on {mlabel}).",
                        op.kind, env.name
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Reduce depth of cut, feed, or surface speed to avoid stalling the spindle."),
                );
            }
        }
    }
}

/// 3-Tier Milling Cutting-Load, Chip-Load & Spindle-Power Validator (`CNC-M13` / `CNC-M14`).
#[allow(clippy::too_many_arguments)]
fn validate_milling_cutting_load(
    op: &ExpandedOp,
    setup: &ExpandedSetup,
    prog: &ExpandedProgram,
    tool_name: &str,
    tool: &HashMap<String, EvalVal>,
    machine: Option<&crate::machines::MachineProfile>,
    s_title: &str,
    st_title: &str,
    report: &mut ValidationReport,
) {
    let is_orbital_csk = is_orbital_countersink_op(op, tool);
    let is_helical_bore = is_helical_bore_op(op, tool);
    if matches!(
        op.kind.as_str(),
        "tap" | "ream" | "dwell" | "optional_stop" | "clamp_swap" | "datum_pickup" | "reclamp" | "locate_datum" | "probe_adjust" | "raw_toolpath" | "sampled_5axis"
    ) || (op.kind == "bore" && !is_helical_bore)
    {
        return;
    }

    let env = turning_geom::material_cutting_envelope(&prog.material);
    let machine_kw = machine.map(|m| m.rated_spindle_power_kw()).unwrap_or(15.0);
    let high_feed = tool.get("high_feed").and_then(EvalVal::as_bool).unwrap_or(false);
    let ttype = tool.get("type").and_then(EvalVal::as_str).unwrap_or("");
    let tdia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(0.0);
    let flutes = tool
        .get("flutes")
        .and_then(EvalVal::as_qty)
        .map(|q| q.value)
        .unwrap_or_else(|| turning_geom::default_milling_flutes(&op.kind))
        .max(1.0);
    let tool_max_doc = q_val(tool.get("max_doc"), &[Dimension::Length]);
    let tool_max_fz = q_val(tool.get("max_fz"), &[Dimension::FeedPerTooth, Dimension::Length]);
    let tool_max_feed = tool.get("max_feed").and_then(EvalVal::as_qty);
    let tool_vc_min = q_val(tool.get("vc_min"), &[Dimension::SurfaceSpeed]);
    let tool_vc_max = q_val(tool.get("vc_max"), &[Dimension::SurfaceSpeed]);

    let ap = q_val(op.fields.get("step_down"), &[Dimension::Length]);
    let speed = op.fields.get("speed").and_then(EvalVal::as_qty);
    let feed = op.fields.get("feed").and_then(EvalVal::as_qty);

    let eff_dia_vc = if op.kind == "engrave" {
        crate::engrave_tslot::engrave_effective_dia_mm(op, tool)
    } else if matches!(op.kind.as_str(), "chamfer" | "edge_break") || is_orbital_csk {
        (tdia * 0.75).max(1.5)
    } else {
        tdia
    };
    let (eff_rpm, vc_m_min) = match speed {
        Some(q) if q.dimension == Dimension::SpindleSpeed && q.value > 0.0 => {
            let vc = if eff_dia_vc > 0.1 {
                Some((std::f64::consts::PI * eff_dia_vc * q.value) / 1000.0)
            } else {
                None
            };
            (Some(q.value), vc)
        }
        Some(q) if q.dimension == Dimension::SurfaceSpeed && q.value > 0.0 => {
            let rpm = if eff_dia_vc > 0.1 {
                Some((1000.0 * q.value) / (std::f64::consts::PI * eff_dia_vc))
            } else {
                None
            };
            (rpm, Some(q.value))
        }
        _ => (None, None),
    };

    let (vf_mm_min, fz_mm_tooth) = match feed {
        Some(q) if q.dimension == Dimension::FeedPerMin && q.value > 0.0 => {
            let fz = eff_rpm.filter(|&r| r > 1.0).map(|r| q.value / (r * flutes));
            (Some(q.value), fz)
        }
        Some(q) if q.dimension == Dimension::FeedPerTooth && q.value > 0.0 => {
            let vf = eff_rpm.map(|r| q.value * r * flutes);
            (vf, Some(q.value))
        }
        Some(q) if q.dimension == Dimension::FeedPerRev && q.value > 0.0 => {
            let vf = eff_rpm.map(|r| q.value * r);
            (vf, Some(q.value / flutes))
        }
        _ => (None, None),
    };

    // Tier 1: Tool-declared manufacturer ratings
    if let (Some(d), Some(md)) = (ap, tool_max_doc) {
        if d > md + 1e-6 {
            report.add_error(
                "CNC-M13",
                "mill_tool_max_doc_exceeded",
                format!(
                    "Operation '{}' step_down ({d:.2}mm) exceeds tool '{tool_name}' rated max_doc ({md:.2}mm).",
                    op.kind
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Reduce `step_down` to <= tool `max_doc`."),
            );
        }
    }
    if let (Some(fq), Some(mfq)) = (feed, tool_max_feed) {
        // Compare in mm/min so `feed: 1500 mm/min` is still checked against `max_feed: 0.15 mm/rev`.
        let to_mm_min = |q: &crate::units::Quantity| {
            let rpm = eff_rpm.filter(|&r| r > 1.0);
            match q.dimension {
                Dimension::FeedPerMin => Some(q.value),
                Dimension::FeedPerRev => rpm.map(|r| q.value * r),
                Dimension::FeedPerTooth => rpm.map(|r| q.value * r * flutes),
                _ => None,
            }
        };
        let (f, mf) = if fq.dimension == mfq.dimension {
            (Some(fq.value), Some(mfq.value))
        } else {
            (to_mm_min(&fq), to_mm_min(&mfq))
        };
        if let Some((f, mf)) = f.zip(mf).filter(|(f, mf)| *f > *mf + 1e-6) {
            let conv = if fq.dimension == mfq.dimension { String::new() } else { format!(" ≈ {f:.0} mm/min vs {mf:.0} mm/min") };
            report.add_error(
                "CNC-M13",
                "mill_tool_max_feed_exceeded",
                format!(
                    "Operation '{}' feed ({fq}) exceeds tool '{tool_name}' rated max_feed ({mfq}){conv}.",
                    op.kind
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Reduce `feed` to <= tool `max_feed`."),
            );
        }
    }
    if let (Some(fz), Some(mfz)) = (fz_mm_tooth, tool_max_fz) {
        if fz > mfz + 1e-6 {
            report.add_error(
                "CNC-M13",
                "mill_tool_max_fz_exceeded",
                format!(
                    "Operation '{}' chip load ({fz:.4} mm/tooth) exceeds tool '{tool_name}' rated max_fz ({mfz:.4} mm/tooth).",
                    op.kind
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Reduce feed rate or increase spindle RPM."),
            );
        }
    }
    if let Some(vc) = vc_m_min {
        if let Some(vmin) = tool_vc_min {
            if vc < vmin - 1e-3 {
                report.add_error(
                    "CNC-M13",
                    "mill_tool_vc_below_min",
                    format!("Operation '{}' surface speed ({vc:.0} m/min) is below tool '{tool_name}' rated vc_min ({vmin:.0} m/min).", op.kind),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    None,
                );
            }
        }
        if let Some(vmax) = tool_vc_max {
            if vc > vmax + 1e-3 {
                report.add_error(
                    "CNC-M13",
                    "mill_tool_vc_exceeds_max",
                    format!("Operation '{}' surface speed ({vc:.0} m/min) exceeds tool '{tool_name}' rated vc_max ({vmax:.0} m/min).", op.kind),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    None,
                );
            }
        }
    }

    // Tier 1 & Tier 2: Tool substrate + coolant-aware surface speed check (applies to BOTH drilling and milling!)
    let is_tsc = crate::process_health::is_tsc_coolant(op, Some(tool));
    let substrate = crate::process_health::tool_substrate_class(tool);
    let vc_op_kind = if is_orbital_csk {
        "edge_break"
    } else if is_helical_bore {
        "profile_inside"
    } else {
        op.kind.as_str()
    };
    let (vc_opt_min, vc_opt_max) = crate::process_health::mill_vc_window_for(&prog.material, vc_op_kind, Some(tool), is_tsc);
    let is_stainless = env.name.to_ascii_lowercase().contains("stainless");
    let is_plain_hss_stainless_drill = is_stainless
        && matches!(vc_op_kind, "drill" | "spot_drill" | "cross_drill" | "axial_drill" | "countersink")
        && matches!(substrate, "hss" | "hss_oxide")
        && !is_tsc;
    let prior_pilot_dia = if op.kind == "drill" && is_plain_hss_stainless_drill {
        crate::process_health::prior_pilot_drill_dia_mm(prog, setup, op, tdia)
    } else {
        None
    };
    if tool_vc_max.is_none() {
        if let Some(vc) = vc_m_min {
            let tip_ang = q_val(tool.get("angle"), &[Dimension::Angle]).unwrap_or(118.0);
            let vc_warn_mult = if substrate == "hss_co"
                && is_stainless
                && matches!(vc_op_kind, "drill" | "spot_drill")
                && tip_ang >= 130.0
            {
                // 135° split-point HSS-Co tolerates slightly higher external-flood Vc (~15 m/min)
                1.18
            } else {
                1.15
            };
            if is_plain_hss_stainless_drill {
                let warn_vc = if prior_pilot_dia.is_some() {
                    if substrate == "hss_oxide" { 8.0 } else { 7.5 }
                } else {
                    vc_opt_max
                };
                let risk_vc = if prior_pilot_dia.is_some() {
                    if substrate == "hss_oxide" { 11.5 } else { 10.5 }
                } else if substrate == "hss_oxide" {
                    13.0
                } else {
                    12.0
                };
                if vc > warn_vc + 1e-6 {
                    let severity_tag = if vc > risk_vc + 1e-6 {
                        "high risk of severe outer-corner burning & chip welding"
                    } else {
                        "outer-corner overheating & chip-welding risk"
                    };
                    let msg = if let Some(pdia) = prior_pilot_dia {
                        format!(
                            "Operation '{}' surface speed ({vc:.1} m/min with {substrate} '{tool_name}') exceeds {warn_vc:.1} m/min when enlarging Ø{pdia:.1}mm pilot hole in {} — {severity_tag}.",
                            op.kind, env.name
                        )
                    } else {
                        format!(
                            "Operation '{}' surface speed ({vc:.1} m/min with {substrate} '{tool_name}') exceeds {warn_vc:.1} m/min limit for {} — {severity_tag}.",
                            op.kind, env.name
                        )
                    };
                    let burn_hint = format!(
                        "Reduce RPM so Vc stays within {vc_opt_min:.1}–{warn_vc:.1} m/min for {substrate} in {} (or switch to `hss_co` / `carbide`).",
                        env.name
                    );
                    report.add_warning(
                        "CNC-M14",
                        "mill_surface_speed_too_high",
                        msg,
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some(&burn_hint),
                    );
                }
            } else if vc > vc_opt_max * vc_warn_mult {
                let burn_hint = if matches!(substrate, "hss" | "hss_oxide" | "hss_co") {
                    format!(
                        "Reduce RPM so Vc stays within {vc_opt_min:.0}–{vc_opt_max:.0} m/min for {substrate} in {} (tool will burn rapidly at {vc:.1} m/min).",
                        env.name
                    )
                } else {
                    format!(
                        "Reduce RPM so Vc stays within {vc_opt_min:.0}–{vc_opt_max:.0} m/min for {substrate} ({}) in {}, or declare explicit `vc_max` / `coolant_type: tsc`.",
                        if is_tsc { "TSC" } else { "external flood" },
                        env.name
                    )
                };
                report.add_warning(
                    "CNC-M14",
                    "mill_surface_speed_too_high",
                    format!(
                        "Operation '{}' surface speed ({vc:.1} m/min with {substrate} '{tool_name}') exceeds recommended {} range ({vc_opt_min:.0}–{vc_opt_max:.0} m/min).",
                        op.kind, env.name
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some(&burn_hint),
                );
            }
        }
    }

    // Tier 1: Physically impossible drill feed-per-rev, rubbing floor, and peck depth checks
    if matches!(op.kind.as_str(), "drill" | "spot_drill")
        || (op.kind == "countersink" && !is_orbital_csk)
    {
        if let (Some(vf), Some(rpm)) = (vf_mm_min, eff_rpm) {
            if rpm > 1.0 && tdia > 0.5 && tool_max_feed.is_none() {
                let fpr = vf / rpm;
                let drill_cap = (0.06 * tdia).max(0.15);
                if fpr > drill_cap + 1e-6 {
                    report.add_error(
                        "CNC-M13",
                        "mill_drill_feed_impossible",
                        format!(
                            "Operation '{}' feed-per-rev ({fpr:.3} mm/rev at {vf:.0} mm/min, {rpm:.0} rpm) exceeds physical limit ({drill_cap:.2} mm/rev) for Ø{tdia:.1}mm '{tool_name}' — drill will snap.",
                            op.kind
                        ),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some("Check for a feed/RPM typo; typical drilling feed is 1–3% of drill diameter per revolution."),
                    );
                } else if is_plain_hss_stainless_drill && op.kind == "drill" && tdia >= 2.0 {
                    let (opt_min, opt_max, low_lim, warn_lim, risk_lim) =
                        crate::process_health::plain_hss_stainless_drill_fpr_limits(tdia);
                    if fpr > warn_lim + 1e-6 {
                        let severity = if fpr > risk_lim + 1e-6 {
                            "severe risk of outer-corner heat, chip welding, and torsional snap"
                        } else {
                            "outer-corner heat, chip welding, and torsional snap risk"
                        };
                        let hint = format!(
                            "Reduce feed rate so feed-per-rev stays within {opt_min:.2}–{opt_max:.2} mm/rev for plain HSS Ø{tdia:.1}mm in Stainless Steel."
                        );
                        report.add_warning(
                            "CNC-M14",
                            "mill_drill_feed_too_high",
                            format!(
                                "Operation '{}' feed-per-rev ({fpr:.3} mm/rev at {vf:.0} mm/min, {rpm:.0} rpm) exceeds {warn_lim:.3} mm/rev limit for {substrate} Ø{tdia:.1}mm '{tool_name}' in {} — {severity}.",
                                op.kind, env.name
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some(&hint),
                        );
                    } else if fpr < low_lim - 1e-6 {
                        let hint = format!(
                            "Target {opt_min:.2}–{opt_max:.2} mm/rev (adjust feed or RPM proportionally) so the plain HSS drill shears clean chips."
                        );
                        report.add_warning(
                            "CNC-M14",
                            "mill_drill_rubbing_work_hardening",
                            format!(
                                "Operation '{}' feed-per-rev ({fpr:.3} mm/rev at {vf:.0} mm/min, {rpm:.0} rpm) is below {low_lim:.3} mm/rev minimum for {substrate} Ø{tdia:.1}mm '{tool_name}' in {} — rubbing, work-hardening, and stringy gummy ribbons.",
                                op.kind, env.name
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some(&hint),
                        );
                    }
                } else if env.work_hardening
                    && fpr
                        < if crate::process_health::tool_is_udrill(tool) {
                            0.04
                        } else if op.kind == "spot_drill" {
                            (0.0033 * tdia).max(0.015)
                        } else {
                            (0.006 * tdia).max(0.02)
                        }
                {
                    report.add_warning(
                        "CNC-M14",
                        "mill_drill_rubbing_work_hardening",
                        format!(
                            "Operation '{}' feed-per-rev ({fpr:.3} mm/rev) is very low for work-hardening {} with Ø{tdia:.1}mm '{tool_name}' — drill tip may rub and work-harden the hole bottom.",
                            op.kind, env.name
                        ),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some("Increase feed per rev or lower RPM proportionally so the drill shears a clean chip."),
                    );
                }
            }
        }
        if op.kind == "drill" && env.work_hardening && tdia > 0.5 && !crate::process_health::tool_is_udrill(tool) {
            let hole_depth = q_val(op.fields.get("depth"), &[Dimension::Length])
                .or_else(|| {
                    match (
                        q_val(op.fields.get("z_top"), &[Dimension::Length]),
                        q_val(op.fields.get("z_bottom"), &[Dimension::Length]),
                    ) {
                        (Some(zt), Some(zb)) if zt > zb => Some(zt - zb),
                        _ => None,
                    }
                })
                .unwrap_or(0.0);
            let is_deep_hss = matches!(substrate, "hss" | "hss_oxide" | "hss_co")
                && !is_tsc
                && hole_depth >= tdia * 2.5 - 1e-6;
            if let Some(peck_v) = q_val(op.fields.get("peck"), &[Dimension::Length]) {
                // If peck >= hole_depth, no multi-peck cycle occurs — effective single-pass plunge
                // depth is hole_depth, not the nominal peck value.
                let eff_peck = if hole_depth > 1e-6 && peck_v >= hole_depth - 1e-6 {
                    hole_depth
                } else {
                    peck_v
                };
                let (_, mut peck_max) = crate::process_health::mill_peck_window_for(&prog.material, tdia, Some(tool), is_tsc);
                let is_strict_hss_peck = matches!(substrate, "hss" | "hss_oxide") && !is_tsc;
                if is_deep_hss {
                    peck_max = peck_max.min((tdia * 0.28).max(0.8));
                }
                let peck_limit = if is_strict_hss_peck || is_deep_hss { peck_max + 1e-6 } else { peck_max * 1.15 };
                if eff_peck > peck_limit {
                    let risk_suffix = if is_strict_hss_peck && eff_peck > (tdia * 0.40).max(peck_max * 1.25) + 1e-6 {
                        "severe flute-gullet packing & chip-welding risk (> 0.40×D)"
                    } else {
                        "high chip-packing and overheating risk"
                    };
                    let peck_hint = if is_strict_hss_peck {
                        format!(
                            "Reduce `peck` to <= {peck_max:.2}mm (0.15–0.25×D, capped at 1.5mm for Ø<=7mm and 1.8mm for Ø8–10mm) with G83 full retract for coolant wash."
                        )
                    } else if is_deep_hss {
                        "Reduce `peck` to <= 0.25–0.28×D for deep external-flood HSS/Co or <= 1.0×D for external-flood carbide in stainless/titanium.".to_string()
                    } else {
                        "Reduce `peck` to <= 0.5×D for HSS-Co or <= 1.0×D for external-flood carbide in stainless/titanium.".to_string()
                    };
                    report.add_warning(
                        "CNC-M14",
                        "mill_drill_peck_too_deep",
                        format!(
                            "Drill peck depth ({eff_peck:.2}mm = {:.2}×D) is too deep for {} with {substrate} Ø{tdia:.1}mm '{tool_name}' (recommended <= {peck_max:.2}mm) — {risk_suffix}.",
                            eff_peck / tdia, env.name
                        ),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some(&peck_hint),
                    );
                }
            }
            if is_deep_hss {
                if substrate == "hss_co" && tdia >= 3.0 {
                    if let (Some(vf), Some(rpm)) = (vf_mm_min, eff_rpm) {
                        if rpm > 1.0 && tool_max_feed.is_none() {
                            let fpr = vf / rpm;
                            let light_fpr_floor = (0.0145 * tdia).clamp(0.045, 0.095);
                            if fpr >= (0.006 * tdia).max(0.02) && fpr < light_fpr_floor - 1e-6 {
                                let hint = format!(
                                    "Raise feed-per-rev to >= {light_fpr_floor:.3} mm/rev (and keep Vc <= 13 m/min for HSS-Co) so chips break cleanly."
                                );
                                report.add_warning(
                                    "CNC-M14",
                                    "mill_drill_deep_stainless_light_feed",
                                    format!(
                                        "Light feed-per-rev ({fpr:.3} mm/rev) in {:.1}×D deep {} hole with {substrate} Ø{tdia:.1}mm '{tool_name}' produces gummy ribbons that pack spiral flutes.",
                                        hole_depth / tdia, env.name
                                    ),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some(&hint),
                                );
                            }
                        }
                    }
                }
                let tip_ang = q_val(tool.get("angle"), &[Dimension::Angle]).unwrap_or(118.0);
                if tdia >= 6.0
                    && tip_ang <= 125.0
                    && !crate::process_health::has_prior_spot_or_pilot_drill(prog, setup, op, tdia)
                {
                    report.add_warning(
                        "CNC-M14",
                        "mill_stainless_drill_missing_spot",
                        format!(
                            "Deep {:.1}×D Ø{tdia:.1}mm {} hole with {tip_ang:.0}° '{tool_name}' lacks a prior spot_drill or pilot hole — chisel-edge wander, high thrust & BUE risk.",
                            hole_depth / tdia, env.name
                        ),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some("Add a prior `spot_drill` / pilot drill or use a 135° split-point self-centering drill."),
                    );
                }
            }
        }
        return;
    }

    if tdia > 0.5 {
        if let Some(fz) = fz_mm_tooth {
            let phys_fz_cap = 0.25 * tdia;
            if !high_feed && fz > phys_fz_cap + 1e-6 {
                report.add_error(
                    "CNC-M13",
                    "mill_chip_load_impossible",
                    format!(
                        "Operation '{}' chip load ({fz:.3} mm/tooth) exceeds 25% of cutter diameter ({phys_fz_cap:.2} mm/tooth for Ø{tdia:.1}mm '{tool_name}') — chip cannot fit in flute and cutter will shatter.",
                        op.kind
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Check for a feed or RPM decimal-point slip, or declare `high_feed: true` for specialty high-feed cutters."),
                );
            } else if tool_max_fz.is_none() && !high_feed {
                let bounds = turning_geom::milling_chip_load_bounds_for_envelope(
                    &env, &op.kind, ttype, tdia,
                );
                let soft_max = bounds.diag_aggressive_max;
                let soft_min = bounds.diag_rubbing_min;
                if fz > soft_max + 1e-6 {
                    report.add_warning(
                        "CNC-M14",
                        "mill_aggressive_chip_load",
                        format!(
                            "Operation '{}' chip load ({fz:.3} mm/tooth) is aggressive for {} with Ø{tdia:.1}mm '{tool_name}' (typical <= {soft_max:.3} mm/tooth).",
                            op.kind, env.name
                        ),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some("Confirm tool rigidity or set explicit `max_fz` / `high_feed: true` on the tool."),
                    );
                } else if env.work_hardening && fz < soft_min - 1e-6 {
                    report.add_warning(
                        "CNC-M14",
                        "mill_rubbing_work_hardening",
                        format!(
                            "Operation '{}' chip load ({fz:.4} mm/tooth) is very low for work-hardening {} (recommended >= {soft_min:.4} mm/tooth) — tool may rub and work-harden the surface.",
                            op.kind, env.name
                        ),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some("Increase feed per tooth or reduce RPM so the edge shears cleanly instead of rubbing."),
                    );
                }
            }
        }
    }

    // Tier 2: Minimum facing DOC plowing guard, coupled (ap, ae, L/D) load check, stickout warning, and spindle power
    let cut_span_z = if op.kind == "face_mill" {
        match (
            q_val(op.fields.get("from_z"), &[Dimension::Length]),
            q_val(op.fields.get("to_z"), &[Dimension::Length]),
        ) {
            (Some(fz), Some(tz)) => Some((fz - tz).abs()).filter(|&d| d > 1e-4),
            _ => None,
        }
    } else {
        match (
            q_val(op.fields.get("z_top"), &[Dimension::Length]),
            q_val(op.fields.get("z_bottom"), &[Dimension::Length]),
        ) {
            (Some(zt), Some(zb)) => Some((zt - zb).abs()).filter(|&d| d > 1e-4),
            _ => None,
        }
    };
    let eff_ap = ap.map(|sd| cut_span_z.map_or(sd, |span| sd.min(span)));
    let gentle_skim_override = op
        .fields
        .get("gentle_skim")
        .and_then(EvalVal::as_bool)
        == Some(true)
        || op
            .fields
            .get("worn_insert")
            .and_then(EvalVal::as_bool)
            == Some(true)
        || tool.get("worn_insert").and_then(EvalVal::as_bool) == Some(true);

    if op.kind == "face_mill" {
        for bkey in ["gentle_skim", "worn_insert"] {
            if let Some(v) = op.fields.get(bkey) {
                if v.as_bool().is_none() {
                    report.add_error(
                        "CNC-U04",
                        "invalid_boolean_param",
                        format!("Operation 'face_mill' parameter `{bkey}` must be a boolean (`true` or `false`)."),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some(&format!("Write `{bkey}: true` or `{bkey}: false`.")),
                    );
                }
            }
        }
    }

    if op.kind == "face_mill" && env.work_hardening && !gentle_skim_override {
        if let Some(doc_mm) = eff_ap {
            let force_eq_z = op
                .fields
                .get("equal_z_steps")
                .and_then(EvalVal::as_bool)
                .unwrap_or(false);
            let leftover_sliver_mm: Option<f64> = match (cut_span_z, ap) {
                (Some(total), Some(sd)) if !force_eq_z && total > 1e-6 && sd > 0.05 => {
                    let n_floor = ((total + 1e-6) / sd).floor() as usize;
                    let rem = (total - (n_floor as f64) * sd).max(0.0);
                    if n_floor >= 1 && rem > sd * 0.18 + 1e-4 {
                        Some(rem)
                    } else {
                        None
                    }
                }
                _ => None,
            };
            let min_pass_mm = leftover_sliver_mm.map_or(doc_mm, |rem| doc_mm.min(rem));
            let is_leftover_only = |thresh: f64| -> bool {
                doc_mm >= thresh - 1e-6 && leftover_sliver_mm.is_some_and(|rem| rem < thresh - 1e-6)
            };

            let explicit_corner_rad = q_val(tool.get("corner_rad"), &[Dimension::Length])
                .or_else(|| q_val(tool.get("corner_radius"), &[Dimension::Length]))
                .or_else(|| q_val(tool.get("nose_rad"), &[Dimension::Length]))
                .filter(|&r| r > 1e-4);
            let lead_angle_deg = q_val(tool.get("lead_angle"), &[Dimension::Angle])
                .or_else(|| q_val(tool.get("approach"), &[Dimension::Angle]));
            let tool_mat = tool
                .get("material")
                .and_then(EvalVal::as_str)
                .unwrap_or(if ttype == "face_mill" { "indexable_carbide" } else { "carbide" })
                .to_ascii_lowercase();
            let is_solid_endmill = matches!(
                ttype,
                "flat_end_mill" | "bull_nose_end_mill" | "end_mill" | "roughing_end_mill" | "ball_end_mill"
            ) && !tool_mat.contains("indexable");
            let is_indexable_face_mill = !is_solid_endmill
                && (ttype == "face_mill" || tool_mat.contains("indexable"));

            if is_solid_endmill {
                // Solid carbide / HSS flat or bull-nose endmill facing: sharp ground bottom flutes
                // shear cleanly down to ~0.10mm (or explicit `corner_rad` if declared on a bull-nose cutter).
                if let Some(cr) = explicit_corner_rad {
                    if min_pass_mm < cr - 1e-6 {
                        let pass_desc = if is_leftover_only(cr) {
                            format!("Final leftover facing pass ({min_pass_mm:.2}mm)")
                        } else {
                            format!("Shallow facing skim ({min_pass_mm:.2}mm)")
                        };
                        report.add_warning(
                            "CNC-M14",
                            "face_mill_min_doc_plowing",
                            format!(
                                "{pass_desc} with solid endmill '{tool_name}' is below its corner radius R{cr:.2}mm in work-hardening {} and may rub instead of shearing cleanly.",
                                env.name
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some(&format!(
                                "Increase facing `step_down` to >= {cr:.2}mm (or set `equal_z_steps: true` to eliminate shallow final Z-slivers), switch to a sharp-cornered flat endmill, or set `gentle_skim: true` to acknowledge an intentional light skim."
                            )),
                        );
                    }
                } else if min_pass_mm < 0.10 - 1e-6 {
                    report.add_warning(
                        "CNC-M14",
                        "face_mill_min_doc_plowing",
                        format!(
                            "Shallow facing skim ({min_pass_mm:.2}mm) with solid endmill '{tool_name}' in work-hardening {} may rub instead of shearing cleanly.",
                            env.name
                        ),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some("Increase facing `step_down` to >= 0.10mm (or set `equal_z_steps: true`), or set `gentle_skim: true` for an intentional light skim."),
                    );
                }
            } else if let Some(cr) = explicit_corner_rad {
                if min_pass_mm < cr - 1e-6 {
                    let lead_ctx = lead_angle_deg
                        .map(|a| format!(" ({a:.0}° lead angle)"))
                        .unwrap_or_default();
                    let edge_ctx = lead_angle_deg
                        .map(|a| format!(" the {a:.0}° straight cutting edge"))
                        .unwrap_or_else(|| " the straight cutting edge".to_string());
                    let msg = if is_leftover_only(cr) {
                        format!(
                            "Face mill final leftover Z-pass (ap={min_pass_mm:.2}mm after {doc_mm:.2}mm steps) is below insert nose radius R{cr:.2}mm{lead_ctx} on '{tool_name}' in work-hardening {} — insert tip will rub/plow on the final pass without engaging{edge_ctx}.",
                            env.name
                        )
                    } else {
                        format!(
                            "Face mill depth of cut (ap={min_pass_mm:.2}mm) is below insert nose radius R{cr:.2}mm{lead_ctx} on '{tool_name}' in work-hardening {} — insert tip will rub/plow below its nose radius without engaging{edge_ctx}.",
                            env.name
                        )
                    };
                    report.add_warning(
                        "CNC-M14",
                        "face_mill_min_doc_plowing",
                        msg,
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some(&format!(
                            "Keep every facing pass >= {cr:.2}mm (>= 1× insert `corner_rad`, or add `equal_z_steps: true` to absorb shallow leftover Z-slivers) so{edge_ctx} shears cleanly, or set `gentle_skim: true` / `worn_insert: true` when intentionally skimming gently."
                        )),
                    );
                }
            } else if is_indexable_face_mill {
                // Default advisory for indexable carbide face mills (typical APMT1604 / SEHT R0.8mm nose radius):
                // - Roughing / general facing with >= 0.80mm stock span: warn whenever any pass (or leftover Z-sliver) is < 0.80mm.
                // - Thin single-pass finish/skin cut (< 0.80mm total stock) without explicit `corner_rad`: warn when ap < 0.50mm (catches 0.30mm rubbing passes).
                let is_general_or_rough = cut_span_z.map_or(true, |span| span >= 0.80 - 1e-6);
                let min_doc_mm = if is_general_or_rough { 0.80 } else { 0.50 };
                if min_pass_mm < min_doc_mm - 1e-6 {
                    let lead_ctx = lead_angle_deg
                        .map(|a| format!(" ({a:.0}° lead angle)"))
                        .unwrap_or_default();
                    let msg = if is_leftover_only(min_doc_mm) {
                        format!(
                            "Face mill final leftover Z-pass (ap={min_pass_mm:.2}mm after {doc_mm:.2}mm steps) is shallow for indexable carbide '{tool_name}'{lead_ctx} in work-hardening {} (recommended >= {min_doc_mm:.2}mm for typical R0.8mm insert nose radius) — inserts may plow/rub and work-harden the surface on the final pass.",
                            env.name
                        )
                    } else {
                        format!(
                            "Face mill depth of cut (ap={min_pass_mm:.2}mm) is shallow for indexable carbide '{tool_name}'{lead_ctx} in work-hardening {} (recommended >= {min_doc_mm:.2}mm for typical R0.8mm insert nose radius) — inserts may plow/rub and work-harden the surface instead of shearing cleanly.",
                            env.name
                        )
                    };
                    report.add_warning(
                        "CNC-M14",
                        "face_mill_min_doc_plowing",
                        msg,
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some(&format!(
                            "Keep facing passes >= {min_doc_mm:.2}mm (or add `equal_z_steps: true` to balance multi-pass depths), declare explicit `corner_rad` on '{tool_name}' if using a sharper R0.4mm/wiper insert, or set `gentle_skim: true` / `worn_insert: true` for a gentle/worn-insert override."
                        )),
                    );
                }
            } else if min_pass_mm < 0.35 - 1e-6 {
                report.add_warning(
                    "CNC-M14",
                    "face_mill_min_doc_plowing",
                    format!(
                        "Face mill depth of cut ({min_pass_mm:.2}mm) is very shallow for work-hardening {} — inserts may plow below their edge hone/nose radius instead of shearing cleanly.",
                        env.name
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Increase facing depth of cut to >= 0.35–0.50mm, add `equal_z_steps: true`, or set `gentle_skim: true` for an intentional light skim."),
                );
            }
        }
    }

    let troch_peel_ae = crate::adaptive_mill::effective_pocket_ae_mm(prog, Some(setup), op, tdia);
    let prior_inside_ae = crate::process_health::prior_internal_rough_ae_mm(prog, setup, op);
    let nominal_ae_v = match op.fields.get("step_over").and_then(EvalVal::as_qty) {
        Some(q) if q.dimension == Dimension::Percent => tdia * (q.value / 100.0),
        Some(q) if q.dimension == Dimension::Length => q.value,
        _ => if op.kind == "slot" {
            tdia
        } else if op.kind == "face_mill" {
            let cap_frac = tool
                .get("max_step_over")
                .and_then(EvalVal::as_qty)
                .map(|q| {
                    if q.dimension == Dimension::Percent {
                        (q.value / 100.0).clamp(0.10, 0.90)
                    } else if q.dimension == Dimension::Length && tdia > 0.5 {
                        (q.value / tdia).clamp(0.10, 0.90)
                    } else {
                        0.75
                    }
                })
                .unwrap_or(0.75);
            tdia * cap_frac.min(0.75)
        } else if op.kind == "profile_outside" {
            let (eff_ae, _) = crate::process_health::profile_outside_radial_engagement_mm(prog, op, tdia, Some(tool));
            eff_ae
        } else if op.kind == "profile_inside" {
            prior_inside_ae.unwrap_or(tdia * 0.45)
        } else {
            tdia * 0.45
        },
    };
    // Closed pockets incur 100% full-width engagement on their opening pass EXCEPT narrow
    // work-hardening slots automatically cleared with low-engagement trochoidal peeling.
    let ae_v = if op.kind == "pocket" {
        troch_peel_ae.unwrap_or_else(|| tdia.max(nominal_ae_v))
    } else {
        nominal_ae_v
    };

    if op.kind == "face_mill" && tdia > 0.5 {
        let fm_strategy = crate::adaptive_mill::parse_face_mill_strategy(op.fields.get("strategy"))
            .unwrap_or(crate::adaptive_mill::FaceMillStrategy::Auto);
        if fm_strategy == crate::adaptive_mill::FaceMillStrategy::Hem
            && crate::adaptive_mill::tool_is_indexable_face_mill(tool)
        {
            report.add_warning(
                "CNC-W02",
                "face_mill_hem_requires_solid_endmill",
                format!(
                    "Operation 'face_mill' requests `strategy: hem` with indexable cutter '{tool_name}' ({ttype}), but HEM deep-flute side-facing is designed for solid endmills — indexable face mills do not have long helical side flutes for full-depth radial peeling."
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Switch to a solid carbide endmill for `strategy: hem`, or use `strategy: conventional` (or `auto`) with an indexable face mill."),
            );
        }

        // End-Mill Bottom-Tip Wear / Low Flute Utilization Advisory:
        // Solid endmill (flute_len >= 1.5*D) facing thick stock (>= 3.0mm, >= 3 Z-levels)
        // with wide radial step-over (>= 45% D) and shallow axial depth (<= 20% flute_len & <= 25% D).
        if crate::adaptive_mill::tool_is_solid_endmill(tool) {
            let flute_len = q_val(tool.get("flute_len"), &[Dimension::Length]).unwrap_or(tdia * 2.0);
            if let (Some(span), Some(ap_v)) = (cut_span_z, eff_ap) {
                let z_levels = if ap_v > 1e-4 {
                    ((span / ap_v) - 1e-6).ceil().max(1.0) as u32
                } else {
                    1
                };
                if flute_len >= 1.5 * tdia - 1e-6
                    && span >= 3.0 - 1e-6
                    && z_levels >= 3
                    && ae_v >= 0.45 * tdia - 1e-6
                    && ap_v <= 0.20 * flute_len + 1e-6
                    && ap_v <= 0.25 * tdia + 1e-6
                {
                    let ae_pct = (ae_v / tdia) * 100.0;
                    let flute_str = if (flute_len - flute_len.round()).abs() < 1e-4 {
                        format!("{flute_len:.0}")
                    } else {
                        format!("{flute_len:.1}")
                    };
                    report.add_warning(
                        "CNC-W02",
                        "endmill_tip_wear_shallow_facing",
                        format!(
                            "Bottom-tip wear risk: end mill is only using {ap_v:.2}mm of its {flute_str}mm flute across {z_levels} passes at {ae_pct:.0}% step-over. Omit step_over (or set strategy: hem) for deep-flute side-facing (12–15% radial × full depth) to spread wear across the flute, or switch to an indexable face mill."
                        ),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some("Omit `step_over` (or set `strategy: hem`) for deep-flute HEM side-facing (12–15% radial × full depth), or switch to an indexable face mill."),
                    );
                }
            }
        }
    }

    if matches!(op.kind.as_str(), "profile_outside" | "profile_inside" | "pocket" | "rest_pocket" | "slot") && tdia > 0.5 {
        let reach_mm = q_val(tool.get("reach"), &[Dimension::Length]).unwrap_or(0.0);
        let ld_ratio = if reach_mm > 0.1 { reach_mm / tdia } else { 0.0 };
        if let Some(ap_v) = eff_ap {
            if env.work_hardening && ap_v > tdia * 0.50 && ae_v > tdia * 0.22 {
                report.add_warning(
                    "CNC-M14",
                    "mill_coupled_load_excessive",
                    format!(
                        "Operation '{}' combines deep axial cut (ap={ap_v:.2}mm = {:.0}%D) with heavy radial engagement (peak ae={ae_v:.2}mm = {:.0}%D) in work-hardening {} — high chatter/breakage risk.",
                        op.kind, (ap_v / tdia) * 100.0, (ae_v / tdia) * 100.0, env.name
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Reduce `step_down` to <= 0.25–0.35×D for full-width/pocket opening passes, or use a lighter radial step-over (<= 15% D) for deep axial HSM passes."),
                );
            } else if env.work_hardening
                && matches!(op.kind.as_str(), "pocket" | "slot")
                && ae_v > tdia * 0.22
                && ld_ratio >= 3.5
                && ap_v > tdia * 0.15
            {
                report.add_warning(
                    "CNC-M14",
                    "mill_pocket_slender_full_slot_load",
                    format!(
                        "Operation '{}' with slender Ø{tdia:.1}mm '{tool_name}' (L/D={ld_ratio:.2}) cuts ap={ap_v:.2}mm ({:.0}%D) with 100% opening-pass engagement in work-hardening {} — high deflection and breakage risk.",
                        op.kind, (ap_v / tdia) * 100.0, env.name
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Use a larger, stiffer cutter (stiffness scales with D^4), choke up stickout, or reduce `step_down` <= 0.12–0.15×D."),
                );
            }
        }
        let ld_thresh = if env.work_hardening {
            3.0
        } else if env.specific_cutting_force_n_mm2 >= 1500.0 {
            4.5
        } else {
            7.0
        };
        if ld_ratio > ld_thresh {
            let actual_depth = cut_span_z.or(eff_ap).unwrap_or(0.0);
            if actual_depth > 0.0 && reach_mm > actual_depth * 2.2 + 8.0 {
                report.add_warning(
                    "CNC-M14",
                    "mill_tool_stickout_excessive",
                    format!(
                        "Tool '{tool_name}' stickout ratio L/D = {ld_ratio:.2} ({reach_mm:.1}mm reach / Ø{tdia:.1}mm) exceeds {ld_thresh:.1}×D while cutting only {actual_depth:.1}mm deep — unnecessary deflection and chatter risk."
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Choke up tool stickout (<= 2.5–3.0×D) or use a stub-length end mill to dramatically increase rigidity."),
                );
            } else if env.work_hardening
                && matches!(op.kind.as_str(), "pocket" | "slot" | "profile_outside")
                && ae_v > tdia * 0.22
                && (ld_ratio >= 3.75 || (tdia <= 5.0 && ld_ratio > 3.25))
            {
                report.add_warning(
                    "CNC-M14",
                    "mill_slender_tool_deflection",
                    format!(
                        "Tool '{tool_name}' stickout ratio L/D = {ld_ratio:.2} ({reach_mm:.1}mm reach / Ø{tdia:.1}mm) is structurally slender for high-engagement '{}' in work-hardening {} — severe bending deflection and breakage risk even when feature depth requires the reach.",
                        op.kind, env.name
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Step up to a larger cutter diameter (bending stiffness scales with D^4) or reduce axial/radial load significantly."),
                );
            }
        }
        // Small 4-flute endmill slotting/pocketing chip-packing guard in work-hardening alloys
        if env.work_hardening
            && matches!(op.kind.as_str(), "pocket" | "slot")
            && tdia <= 6.0
            && flutes >= 4.0
            && !is_tsc
        {
            let feature_depth = cut_span_z.or(eff_ap).unwrap_or(0.0);
            if feature_depth >= tdia * 2.2 || tdia <= 4.5 {
                report.add_warning(
                    "CNC-M14",
                    "mill_small_4flute_chip_packing",
                    format!(
                        "Deep/confined '{}' with small Ø{tdia:.1}mm {:.0}-flute '{tool_name}' (depth {feature_depth:.1}mm = {:.1}×D, external flood) in work-hardening {} — narrow flute gullets risk chip packing, recutting, and sudden tool snap.",
                        op.kind, flutes, feature_depth / tdia, env.name
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Prefer a larger cutter (e.g. Ø6mm+), a 3-flute/variable-helix cutter for chip space, or lighter step-down with high-pressure coolant."),
                );
            }
        }
    }

    if let (Some(ap_v), Some(vf)) = (eff_ap, vf_mm_min) {
        if tdia > 0.5 && ap_v > 0.0 {
            let req_kw = turning_geom::estimate_milling_power_kw(
                env.specific_cutting_force_n_mm2,
                ap_v,
                ae_v,
                vf,
                0.80,
            );
            let rpm_for_env = eff_rpm.unwrap_or(2000.0).max(1.0);
            let req_tq_nm = 9549.3 * req_kw / rpm_for_env;
            let has_dsl_kw = prog.machine.contains_key("spindle_power_kw");
            let (avail_kw, avail_tq_nm) = match machine.filter(|_| !has_dsl_kw) {
                Some(m) => m.available_spindle_envelope(rpm_for_env),
                None => {
                    let base_rpm = machine.map_or(1800.0, |m| m.spindle_base_rpm()).max(100.0);
                    let max_tq = 9549.3 * machine_kw / base_rpm;
                    if rpm_for_env <= base_rpm {
                        ((max_tq * rpm_for_env / 9549.3).min(machine_kw), max_tq)
                    } else {
                        (machine_kw, 9549.3 * machine_kw / rpm_for_env)
                    }
                }
            };
            if req_kw > avail_kw * 1.10 || req_tq_nm > avail_tq_nm * 1.10 {
                let mlabel = machine.map(|m| m.name.as_str()).unwrap_or("default mill");
                report.add_warning(
                    "CNC-M14",
                    "mill_spindle_power_exceeded",
                    format!(
                        "Operation '{}' estimated cutting demand ({req_kw:.2} kW / {req_tq_nm:.1} N·m in {} at {rpm_for_env:.0} rpm, ap={ap_v:.2}mm, ae={ae_v:.1}mm, Vf={vf:.0}mm/min) exceeds available spindle envelope ({avail_kw:.2} kW / {avail_tq_nm:.1} N·m on {mlabel}).",
                        op.kind, env.name
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Reduce `step_down`, `step_over`, or feed rate (or raise RPM above base speed if Vc permits) to stay within the machine's 3-zone spindle torque/power envelope."),
                );
            }
        }
    }
}

/// Validate chamfer mill cone bevel capacity, tip-to-floor clearance, and upper-cone wall clearance (`CNC-M15`).
#[allow(clippy::too_many_arguments)]
fn validate_chamfer_clearance(
    op: &ExpandedOp,
    prog: &ExpandedProgram,
    tool_name: &str,
    tool: &HashMap<String, EvalVal>,
    jaw_top_z: Option<f64>,
    parallels_top_z: Option<f64>,
    s_title: &str,
    st_title: &str,
    report: &mut ValidationReport,
) {
    let ttype = tool.get("type").and_then(EvalVal::as_str).unwrap_or("");
    if !matches!(ttype, "chamfer_mill" | "spot_drill") {
        return;
    }
    let Some(size) = q_val(op.fields.get("size"), &[Dimension::Length]) else {
        return;
    };
    let major_dia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(10.0);
    let tip_dia = q_val(tool.get("tip_dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(0.0);
    let angle_deg = q_val(tool.get("angle"), &[Dimension::Angle]).unwrap_or(90.0);
    let half_tan = (angle_deg.clamp(10.0, 170.0) * 0.5).to_radians().tan();
    let max_bevel = ((major_dia - tip_dia).max(0.0) * 0.5) / half_tan.max(1e-3);

    if size > max_bevel + 1e-4 {
        report.add_error(
            "CNC-M15",
            "mill_chamfer_exceeds_bevel",
            format!(
                "Chamfer size ({size:.2}mm) exceeds cutting bevel capacity ({max_bevel:.2}mm) of '{tool_name}' (Ø{major_dia:.1}mm, tip Ø{tip_dia:.1}mm, {angle_deg:.0}°).",
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Use a larger-diameter chamfer mill or reduce chamfer `size`."),
        );
    }

    let edge_z = q_val(op.fields.get("z_face"), &[Dimension::Length])
        .or_else(|| q_val(op.fields.get("z_top"), &[Dimension::Length]))
        .unwrap_or(0.0);
    let tip_offset = q_val(op.fields.get("tip_offset"), &[Dimension::Length]).unwrap_or(0.5);
    let side = op.fields.get("side").and_then(EvalVal::as_str).unwrap_or("outside");
    let explicit_floor_z = q_val(op.fields.get("floor_z"), &[Dimension::Length]);

    // Check tip collision against explicit step floor below, vise jaws (outside), or parallels
    let floor_obstacle: Option<(&str, f64)> = if let Some(fz) = explicit_floor_z {
        Some(("step floor", fz))
    } else if side == "outside" {
        jaw_top_z.map(|jtz| ("vise jaw top", jtz))
    } else {
        parallels_top_z.map(|ptz| ("parallels top", ptz))
    };

    let internal_span: Option<(&str, f64)> = if side == "inside" {
        let cname = op
            .fields
            .get("contour")
            .or_else(|| op.fields.get("path"))
            .and_then(EvalVal::as_str)
            .unwrap_or("");
        prog.contours
            .get(cname)
            .and_then(contour_min_span_mm)
            .map(|span| (cname, span))
    } else {
        None
    };

    let res = turning_geom::evaluate_chamfer_cone_clearance(
        edge_z,
        size,
        tip_offset,
        tip_dia,
        major_dia,
        angle_deg,
        floor_obstacle.map(|(_, z)| z),
        internal_span.map(|(_, span)| span),
    );

    if res.floor_penetration_mm > 1e-3 {
        let (lbl, fz) = floor_obstacle.unwrap();
        report.add_error(
            "CNC-M15",
            "mill_chamfer_tip_floor_collision",
            format!(
                "Chamfer mill '{tool_name}' bottom tip reaches Z={:.2}mm (edge Z={edge_z:.2}mm, size={size:.2}mm, tip_offset={tip_offset:.2}mm), colliding {:.2}mm into {lbl} at Z={fz:.2}mm.",
                res.tip_z_mm, res.floor_penetration_mm
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Reduce `tip_offset`, use a chamfer mill with larger `tip_dia`, or reduce chamfer `size`."),
        );
    }

    if res.wall_penetration_mm > 1e-3 {
        let (cname, span) = internal_span.unwrap();
        report.add_error(
            "CNC-M15",
            "mill_chamfer_wall_collision",
            format!(
                "Chamfer mill '{tool_name}' upper cone (Ø{major_dia:.1}mm, center offset {:.2}mm) collides {:.2}mm with opposite wall of internal contour '{cname}' (min width {span:.2}mm).",
                res.tool_center_offset_mm, res.wall_penetration_mm
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Use a smaller-diameter chamfer mill so its full upper cone clears inside the cavity/slot."),
        );
    }
}

/// Check that a 5-axis tilted work plane keeps the part + riser envelope inside machine X/Y/Z travels (`CNC-5X06`).
fn validate_mill5_tilted_travel_envelope(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    wp: &crate::expander::WorkPlaneSpec,
    machine: Option<&crate::machines::MachineProfile>,
    s_title: &str,
    st_title: &str,
    report: &mut ValidationReport,
) {
    let Some(m) = machine else {
        return;
    };
    let riser_h = q_val(setup.workholding.get("riser_height"), &[Dimension::Length])
        .or_else(|| q_val(prog.stock.get("dovetail_height"), &[Dimension::Length]))
        .unwrap_or(0.0);
    let (sx, sy, sz) = {
        let form = prog.stock.get("form").and_then(EvalVal::as_str).unwrap_or("block");
        match form {
            "tube" => {
                let od = q_val(prog.stock.get("od"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(80.0);
                let len = q_val(prog.stock.get("length"), &[Dimension::Length])
                    .or_else(|| q_val(prog.stock.get("height"), &[Dimension::Length]))
                    .unwrap_or(60.0);
                (od, od, len)
            }
            "revolved" | "revolved_blank" | "turned_blank" | "stepped_cylinder" | "stepped_bar" => {
                turning_geom::extract_revolved_stock(prog)
                    .map(|r| r.bounding_box_dims())
                    .unwrap_or((100.0, 40.0, 40.0))
            }
            "round_blank" | "plate_blank" | "disc" | "flange_blank" => {
                let dia = q_val(
                    prog.stock.get("dia").or_else(|| prog.stock.get("od")),
                    &[Dimension::Length, Dimension::Diameter],
                )
                .unwrap_or(80.0);
                let thick = q_val(prog.stock.get("thickness"), &[Dimension::Length])
                    .or_else(|| q_val(prog.stock.get("length"), &[Dimension::Length]))
                    .or_else(|| q_val(prog.stock.get("stick_out"), &[Dimension::Length]))
                    .or_else(|| q_val(prog.stock.get("height"), &[Dimension::Length]))
                    .unwrap_or(25.0);
                (dia, dia, thick)
            }
            "cylinder" => {
                let dia = q_val(prog.stock.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(80.0);
                let h = q_val(prog.stock.get("height"), &[Dimension::Length])
                    .or_else(|| q_val(prog.stock.get("length"), &[Dimension::Length]))
                    .unwrap_or(60.0);
                (dia, dia, h)
            }
            _ => {
                if let Some(EvalVal::Tuple(t)) = prog.stock.get("size") {
                    if t.len() == 3 {
                        (
                            t[0].as_qty().map(|q| q.value).unwrap_or(100.0),
                            t[1].as_qty().map(|q| q.value).unwrap_or(100.0),
                            t[2].as_qty().map(|q| q.value).unwrap_or(50.0),
                        )
                    } else {
                        (100.0, 100.0, 50.0)
                    }
                } else {
                    (100.0, 100.0, 50.0)
                }
            }
        }
    };

    let (mx, my, mz) = turning_geom::tilted_bbox_machine_span(
        -sx * 0.5,
        sx * 0.5,
        -sy * 0.5,
        sy * 0.5,
        -(sz + riser_h),
        0.0,
        wp.tilt_a_deg,
        wp.tilt_b_deg,
        wp.rotate_c_deg,
    );

    if mx > m.kinematics.x_travel_mm + 1e-3
        || my > m.kinematics.y_travel_mm + 1e-3
        || mz > m.kinematics.z_travel_mm + 1e-3
    {
        report.add_error(
            "CNC-5X06",
            "mill5_tilted_travel_exceeded",
            format!(
                "Tilted work plane '{}' (A={:.1}°, B={:.1}°, C={:.1}°) swings part + riser envelope to ({mx:.1} × {my:.1} × {mz:.1}mm), exceeding '{}' travels ({:.0} × {:.0} × {:.0}mm).",
                wp.name,
                wp.tilt_a_deg,
                wp.tilt_b_deg,
                wp.rotate_c_deg,
                m.name,
                m.kinematics.x_travel_mm,
                m.kinematics.y_travel_mm,
                m.kinematics.z_travel_mm
            ),
            Some(wp.span),
            Some(s_title),
            Some(st_title),
            Some("Reduce fixture `riser_height`, reposition the workpiece closer to trunnion center, or select a larger-travel 5-axis machine."),
        );
    }
}

fn validate_lathe(
    prog: &ExpandedProgram,
    machine: Option<&crate::machines::MachineProfile>,
    report: &mut ValidationReport,
) {
    let (lathe_headstock, lathe_turret, lathe_default_mounting) =
        turning_geom::resolve_lathe_machine_layout(&prog.machine, machine);
    let stock_spec = turning_geom::resolve_turning_stock(&prog.stock, 40.0);
    let stock_dia = if stock_spec.has_explicit_size {
        Some(stock_spec.envelope_dia_mm)
    } else {
        None
    };
    let stock_stiffness_dia = if stock_spec.has_explicit_size {
        Some(stock_spec.stiffness_eq_dia_mm)
    } else {
        None
    };
    let stock_bore = q_val(
        prog.stock
            .get("pre_bore")
            .or_else(|| prog.stock.get("id"))
            .or_else(|| prog.stock.get("bore")),
        &[Dimension::Length, Dimension::Diameter],
    )
    .unwrap_or(0.0);
    let mut finished_lathe_bores: HashMap<usize, (&ExpandedSetup, LatheBoreProfile)> = HashMap::new();
    let mut setup_stick_outs: HashMap<usize, f64> = HashMap::new();

    for setup in &prog.setups {
        let s_title = setup.title.as_str();
        validate_hex_bar_workholding(&stock_spec, setup, s_title, report);
        // Validate lathe datum.z_zero / datum.z0 and datum.z_shift
        let z_zero_mode = match parse_lathe_z_zero(setup) {
            Ok(Some(m)) => m,
            Ok(None) => LatheZZeroMode::FinishedFrontFace,
            Err(bad) => {
                report.add_error(
                    "CNC-L28",
                    "invalid_lathe_z_zero",
                    format!(
                        "Unsupported lathe datum z_zero '{bad}'. Expected 'finished_front_face', 'raw_front_face', 'jaw_stop', 'back_face', or 'chuck_face'."
                    ),
                    Some(setup.span),
                    Some(s_title),
                    None,
                    Some("Set z_zero to 'finished_front_face' (default, part in -Z) or 'jaw_stop' / 'back_face' / 'chuck_face' (part in +Z from back stop)."),
                );
                LatheZZeroMode::FinishedFrontFace
            }
        };
        if let Err(bad) = parse_lathe_z_shift(setup) {
            report.add_error(
                "CNC-L28",
                "invalid_lathe_z_shift",
                format!(
                    "Unsupported lathe datum z_shift '{bad}'. Expected 'auto' or 'manual'."
                ),
                Some(setup.span),
                Some(s_title),
                None,
                Some("Set z_shift to 'auto' (emit automatic G52/TRANS work shift on remaining_stock) or 'manual'."),
            );
        }
        match parse_lathe_setup_pause(setup) {
            Ok(Some(pm)) => {
                let wp_for_pause = resolve_lathe_workpiece_mode(setup);
                if setup.index > 1
                    && wp_for_pause != LatheWorkpieceMode::RemainingStock
                    && pm != LatheSetupPauseMode::M00
                {
                    report.add_error(
                        "CNC-L28",
                        "lathe_pause_requires_remaining_stock",
                        format!(
                            "workholding.pause '{}' cannot suppress mandatory M00 stop on setup '{}' (workpiece '{}') because physical re-chucking or flipping is required.",
                            pm.as_str(),
                            s_title,
                            wp_for_pause.as_str()
                        ),
                        Some(setup.span),
                        Some(s_title),
                        None,
                        Some("Use pause: m01 or pause: none only on workpiece: remaining_stock setups where the bar stays clamped in the chuck."),
                    );
                }
            }
            Ok(None) => {}
            Err(bad) => {
                report.add_error(
                    "CNC-L28",
                    "invalid_lathe_setup_pause",
                    format!(
                        "Unsupported workholding.pause '{bad}'. Expected 'm00', 'm01', or 'none'."
                    ),
                    Some(setup.span),
                    Some(s_title),
                    None,
                    Some("Set pause to 'm00' (mandatory stop, default), 'm01' (optional stop), or 'none' (continuous bar run on remaining_stock)."),
                );
            }
        }
        let is_back_datum = z_zero_mode.is_back_datum();
        let setup_front_z = lathe_front_face_z(prog, setup);
        let setup_raw_front_z = lathe_raw_front_face_z(prog, setup);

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
                } else {
                    if let (Some(sd), Some(sid)) = (stock_dia, si_dia) {
                        if sid <= sd {
                            let msg = if stock_spec.is_hex_bar {
                                format!(
                                    "safe_index diameter ({sid:.2}mm) must exceed raw hex bar across-corners envelope (Ø{sd:.2}mm, AF {:.2}mm).",
                                    stock_spec.across_flats_mm
                                )
                            } else {
                                format!("safe_index diameter ({sid}mm) must exceed raw bar diameter ({sd}mm).")
                            };
                            report.add_error(
                                "CNC-L02",
                                "lathe_safe_index",
                                msg,
                                Some(setup.span),
                                Some(s_title),
                                None,
                                None,
                            );
                        }
                    }
                    if is_back_datum {
                        if let Some(siz) = si_z {
                            if siz <= setup_raw_front_z + 1e-6 {
                                report.add_error(
                                    "CNC-L02",
                                    "lathe_safe_index",
                                    format!(
                                        "safe_index Z ({siz:.2}mm) must exceed +Z front face ({setup_raw_front_z:.2}mm) in '{}' back-face datum mode.",
                                        z_zero_mode.as_str()
                                    ),
                                    Some(setup.span),
                                    Some(s_title),
                                    None,
                                    Some("Increase safe_index Z to clear the front of the workpiece in +Z."),
                                );
                            }
                        }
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

        let from_setup_idx = setup
            .workholding
            .get("from_setup")
            .and_then(EvalVal::as_qty)
            .map(|q| q.value.round() as usize)
            .or_else(|| if setup.index > 1 { Some(setup.index - 1) } else { None });
        let wp_mode = match parse_lathe_workpiece_mode(setup) {
            Ok(Some(m)) => m,
            Ok(None) => {
                if setup.index <= 1 {
                    LatheWorkpieceMode::Stock
                } else {
                    LatheWorkpieceMode::Parted
                }
            }
            Err(bad) => {
                report.add_error(
                    "CNC-L22",
                    "invalid_workholding_workpiece",
                    format!(
                        "Unsupported workholding.workpiece '{bad}'. Use 'parted', 'stock', or 'remaining_stock'."
                    ),
                    Some(setup.span),
                    Some(s_title),
                    None,
                    Some("Set workpiece: parted (parted-off piece), stock (fresh bar stock), or remaining_stock (bar stub left in chuck)."),
                );
                if setup.index <= 1 {
                    LatheWorkpieceMode::Stock
                } else {
                    LatheWorkpieceMode::Parted
                }
            }
        };
        if matches!(wp_mode, LatheWorkpieceMode::Stock | LatheWorkpieceMode::RemainingStock) {
            let explicit_flip = setup
                .workholding
                .get("flipped")
                .and_then(EvalVal::as_bool)
                .unwrap_or(false)
                || setup
                    .workholding
                    .get("flip")
                    .and_then(EvalVal::as_str)
                    .is_some_and(|s| !matches!(s.trim().to_ascii_lowercase().as_str(), "" | "none" | "same" | "keep" | "false"));
            if explicit_flip {
                report.add_warning(
                    "CNC-L23",
                    "lathe_workpiece_ignores_flip",
                    format!(
                        "workholding.workpiece '{}' continues on bar stock, so flip/flipped is ignored.",
                        wp_mode.as_str()
                    ),
                    Some(setup.span),
                    Some(s_title),
                    None,
                    Some("Use workpiece: parted to flip and re-chuck the parted-off piece, or remove flip/flipped when continuing on stock."),
                );
            }
        }
        let raw_prev_setup_bore = from_setup_idx.and_then(|k| finished_lathe_bores.get(&k));
        let prev_part_off_info: Option<(f64, f64)> = raw_prev_setup_bore.and_then(|(ps, _)| {
            for st in &ps.steps {
                for op in &st.ops {
                    if op.kind == "part_off" {
                        if let Some(pz) = q_val(op.fields.get("at_z"), &[Dimension::Length])
                            .or_else(|| q_val(op.fields.get("z"), &[Dimension::Length]))
                        {
                            let t_name = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("");
                            let bw = prog
                                .tools
                                .get(t_name)
                                .and_then(|tf| q_val(tf.get("width"), &[Dimension::Length]))
                                .unwrap_or(3.0);
                            return Some((pz, bw));
                        }
                    }
                }
            }
            None
        });
        let prev_had_part_off = prev_part_off_info.is_some()
            || raw_prev_setup_bore.is_some_and(|(ps, _)| {
                ps.steps.iter().any(|st| st.ops.iter().any(|op| op.kind == "part_off"))
            });
        if wp_mode == LatheWorkpieceMode::RemainingStock && setup.index > 1 && !prev_had_part_off {
            report.add_warning(
                "CNC-L24",
                "lathe_remaining_stock_without_part_off",
                "workholding.workpiece 'remaining_stock' requested, but the referenced setup has no part_off operation; continuing on bar stock.",
                Some(setup.span),
                Some(s_title),
                None,
                Some("Add a part_off step in the prior setup, or switch workpiece to 'stock' or 'parted'."),
            );
        }
        let prev_setup_bore = match wp_mode {
            LatheWorkpieceMode::Stock => None,
            LatheWorkpieceMode::Parted | LatheWorkpieceMode::RemainingStock => raw_prev_setup_bore,
        };

        let max_spindle = q_val(setup.safety.get("max_spindle"), &[Dimension::SpindleSpeed]);
        let jaw_face_z = q_val(setup.workholding.get("jaw_face_z"), &[Dimension::Length]);
        let eff_jaw_face_z_opt = if is_back_datum {
            Some(jaw_face_z.unwrap_or(0.0))
        } else {
            jaw_face_z
        };
        let jaw_margin = q_val(setup.safety.get("jaw_margin"), &[Dimension::Length]).unwrap_or(2.0);
        let explicit_clr_rad = q_val(setup.safety.get("clearance_rad"), &[Dimension::Length]);
        let grip_len = q_val(setup.workholding.get("grip_len"), &[Dimension::Length]);
        let carried_stick_out = match wp_mode {
            LatheWorkpieceMode::Stock => None,
            LatheWorkpieceMode::RemainingStock => {
                if jaw_face_z.is_some() {
                    jaw_face_z.map(f64::abs)
                } else if let Some((po_z, kerf)) = prev_part_off_info {
                    let prev_so = from_setup_idx
                        .and_then(|k| setup_stick_outs.get(&k).copied())
                        .or_else(|| {
                            raw_prev_setup_bore.and_then(|(ps, _)| {
                                q_val(ps.workholding.get("jaw_face_z"), &[Dimension::Length]).map(f64::abs)
                            })
                        })
                        .or_else(|| q_val(prog.stock.get("stick_out"), &[Dimension::Length]))
                        .or_else(|| q_val(prog.stock.get("length"), &[Dimension::Length]))
                        .or_else(|| q_val(prog.stock.get("thickness"), &[Dimension::Length]))
                        .unwrap_or(80.0);
                    let setup_face_alw = lathe_setup_face_allowance(setup);
                    Some((prev_so - (po_z.abs() + kerf + setup_face_alw)).max(5.0))
                } else {
                    None
                }
            }
            LatheWorkpieceMode::Parted => prev_setup_bore.and_then(|(ps, _)| {
                if jaw_face_z.is_some() {
                    jaw_face_z.map(f64::abs)
                } else if prev_had_part_off || lathe_setup_flipped(setup) {
                    infer_lathe_flip_length(prog, ps, setup)
                        .map(|l| (l - grip_len.unwrap_or(0.0)).max(0.0))
                } else {
                    None
                }
            }),
        };
        // A parted part re-chucked with a declared grip_len sits that deep in the jaws, so its jaw
        // face is known without jaw_face_z. Without this every chuck-jaw check below was skipped.
        let eff_jaw_face_z_opt = eff_jaw_face_z_opt.or(match (wp_mode, grip_len, carried_stick_out) {
            (LatheWorkpieceMode::Parted, Some(_), Some(so)) => Some(-so),
            _ => None,
        });
        let stock_stick_out = carried_stick_out
            .or_else(|| q_val(prog.stock.get("stick_out"), &[Dimension::Length]))
            .or_else(|| q_val(prog.stock.get("length"), &[Dimension::Length]))
            .or_else(|| q_val(prog.stock.get("thickness"), &[Dimension::Length]))
            .or_else(|| jaw_face_z.map(f64::abs));
        let eff_jaw_z = if is_back_datum {
            jaw_face_z.unwrap_or(0.0)
        } else {
            jaw_face_z.unwrap_or_else(|| -stock_stick_out.unwrap_or(0.0))
        };
        let mat_mech = turning_geom::material_mechanics(&prog.material);
        let steady_rest = setup
            .workholding
            .get("steady_rest")
            .and_then(EvalVal::as_bool)
            .unwrap_or(false);
        let setup_uses_tailstock = steady_rest
            || setup
                .workholding
                .get("tailstock_active")
                .and_then(EvalVal::as_bool)
                .unwrap_or(false)
            || setup.steps.iter().any(|st| {
                st.ops.iter().any(|op| {
                    op.kind == "tailstock"
                        && matches!(
                            op.fields.get("action").and_then(EvalVal::as_str),
                            Some("engage" | "advance" | "in")
                        )
                })
            });
        if let Some(gl) = grip_len {
            let so = stock_stick_out.unwrap_or(0.0);
            if gl < 5.0 - 1e-6 && so > 40.0 + 1e-6 {
                report.add_error(
                    "CNC-L13",
                    "lathe_insufficient_chuck_grip",
                    format!(
                        "Chuck grip_len ({gl:.1}mm) is dangerously shallow (< 5.0mm) for bar stick_out {so:.1}mm — high risk of part pull-out or ejection under cutting load."
                    ),
                    Some(setup.span),
                    Some(s_title),
                    None,
                    Some("Increase chuck grip_len to at least 15mm (or >= 15% of stick_out) and engage a tailstock live center."),
                );
            } else if setup_uses_tailstock {
                if gl < 15.0 - 1e-6 {
                    report.add_warning(
                        "CNC-L13",
                        "lathe_insufficient_chuck_grip",
                        format!(
                            "Chuck grip_len ({gl:.1}mm) is below recommended minimum (15.0mm) for secure torque drive even with tailstock/steady-rest support."
                        ),
                        Some(setup.span),
                        Some(s_title),
                        None,
                        Some("Increase chuck jaw grip_len to at least 15mm so the jaws transmit turning torque without slipping."),
                    );
                }
            } else if gl < 10.0 - 1e-6 || (so > 1e-3 && gl < 0.15 * so - 1e-6) {
                let min_rec = (0.15 * so).max(10.0);
                report.add_warning(
                    "CNC-L13",
                    "lathe_insufficient_chuck_grip",
                    format!(
                        "Chuck grip_len ({gl:.1}mm) is below recommended shop-floor minimum ({min_rec:.1}mm for stick_out {so:.1}mm; >= 10mm and >= 15% of stick_out)."
                    ),
                    Some(setup.span),
                    Some(s_title),
                    None,
                    Some("Increase chuck jaw grip_len or support the free end with a tailstock live center / steady rest."),
                );
            }
        }
        let is_between_centers = setup
            .workholding
            .get("chuck")
            .or_else(|| setup.workholding.get("type"))
            .and_then(EvalVal::as_str)
            == Some("between_centers");
        let mut tailstock_active = setup
            .workholding
            .get("tailstock_active")
            .and_then(EvalVal::as_bool)
            .unwrap_or(is_between_centers);
        let mut tailstock_z = q_val(setup.workholding.get("tailstock_center_z"), &[Dimension::Length])
            .or_else(|| if is_between_centers { Some(8.0) } else { None });
        let mut center_drilled = match setup.workholding.get("tailstock_pre_centered") {
            Some(v) => match v.as_bool() {
                Some(b) => b,
                None => {
                    report.add_error(
                        "CNC-U00",
                        "invalid_tailstock_pre_centered",
                        "Field 'workholding.tailstock_pre_centered' must be a boolean ('true' or 'false').",
                        Some(setup.span),
                        Some(s_title),
                        None,
                        None,
                    );
                    false
                }
            },
            None => false,
        };
        let mut center_drill_seat: Option<(String, String, f64, f64, f64)> = None;

        let mut bore_profile = match (wp_mode, prev_setup_bore) {
            (LatheWorkpieceMode::Stock, _) => LatheBoreProfile::new(stock_bore),
            (LatheWorkpieceMode::RemainingStock, Some((_, prev_bore))) => {
                if let Some((po_z, kerf)) = prev_part_off_info {
                    prev_bore.shift_for_remaining_bar(po_z - kerf)
                } else {
                    prev_bore.clone()
                }
            }
            (_, Some((prev_setup, prev_bore))) => {
                if lathe_setup_flipped(setup) {
                    if is_back_datum && !resolve_lathe_z_zero(prev_setup).is_back_datum() {
                        prev_bore.flip_to_back_datum()
                    } else if let Some(flip_len) = infer_lathe_flip_length(prog, prev_setup, setup) {
                        prev_bore.flip(flip_len)
                    } else {
                        LatheBoreProfile::new(stock_bore)
                    }
                } else {
                    prev_bore.clone()
                }
            }
            (_, None) => LatheBoreProfile::new(stock_bore),
        };
        let mut current_front_z = setup_front_z;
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
        let mut prior_relief_zones: Vec<turning_geom::ClearedReliefZone> = Vec::new();
        let mut last_centerline_drill: Option<(f64, f64, f64)> = None;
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
                    validate_op_unknown_keys(op, s_title, st_title, report);
                    if let Some(cz_val) = op.fields.get("center_z") {
                        check_qty_unit_and_sign(
                            cz_val,
                            &[Dimension::Length],
                            SignRule::Any,
                            "tailstock.center_z",
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            report,
                        );
                    }
                    if let Some(mval) = op.fields.get("mode") {
                        let ms = mval.as_str().unwrap_or("");
                        if !matches!(ms, "auto" | "manual") {
                            report.add_error(
                                "CNC-U00",
                                "invalid_tailstock_mode",
                                format!("Unknown tailstock mode '{ms}'. Expected 'auto' or 'manual'."),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Use 'mode: auto' for programmable OEM M-codes or 'mode: manual' for an M00 operator stop."),
                            );
                        }
                    }
                    let op_pre_centered = match op.fields.get("pre_centered") {
                        Some(v) => match v.as_bool() {
                            Some(b) => b,
                            None => {
                                report.add_error(
                                    "CNC-U00",
                                    "invalid_tailstock_pre_centered",
                                    "Field 'tailstock.pre_centered' must be a boolean ('true' or 'false').",
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    None,
                                );
                                false
                            }
                        },
                        None => false,
                    };
                    let act = op.fields.get("action").and_then(EvalVal::as_str).unwrap_or("retract");
                    match act {
                        "engage" | "advance" | "in" => {
                            if tailstock_active {
                                report.add_warning(
                                    "CNC-L11",
                                    "lathe_tailstock_already_active",
                                    "Tailstock 'engage' commanded while tailstock live center is already active.",
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Remove duplicate tailstock engage or retract first."),
                                );
                            }
                            if !center_drilled && !op_pre_centered {
                                report.add_error(
                                    "CNC-L11",
                                    "lathe_tailstock_requires_center_drill",
                                    "Engaging tailstock live center requires a prior 'center_drill' operation (or 'pre_centered: true' / 'workholding.tailstock_pre_centered: true').",
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Add a centerline 'center_drill' step before engaging the tailstock, or set 'pre_centered: true' for pre-centered bar stock."),
                                );
                            } else if !op_pre_centered {
                                if let Some((cd_tool, cd_type, cd_angle, cd_depth, cd_pilot_len)) = &center_drill_seat {
                                    if (*cd_angle - 60.0).abs() > 2.0 {
                                        report.add_warning(
                                            "CNC-L11",
                                            "lathe_center_drill_angle_mismatch",
                                            format!(
                                                "Center-drill tool '{cd_tool}' has {cd_angle:.1}deg angle, but standard lathe tailstock live centers require a 60deg countersink seat."
                                            ),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            Some("Use a 60deg ISO/DIN 333 center drill (angle: 60deg) so the live center seats evenly on the conical wall."),
                                        );
                                    } else if cd_type == "center_drill" && *cd_depth <= *cd_pilot_len + 0.25 {
                                        report.add_warning(
                                            "CNC-L11",
                                            "lathe_center_drill_too_shallow",
                                            format!(
                                                "Prior center_drill depth ({cd_depth:.2}mm) does not clear the {cd_pilot_len:.2}mm pilot length of '{cd_tool}', leaving no 60deg conical bearing seat for the tailstock live center."
                                            ),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            Some("Increase center_drill depth past pilot_len (typically 1.5x-2.0x pilot diameter, e.g. 5.0mm for a Ø3.15mm ISO center drill)."),
                                        );
                                    }
                                }
                            }
                            tailstock_active = true;
                            if let Some(cz) = q_val(op.fields.get("center_z"), &[Dimension::Length]) {
                                tailstock_z = Some(cz);
                            }
                        }
                        "retract" | "out" => {
                            if !tailstock_active {
                                report.add_warning(
                                    "CNC-L11",
                                    "lathe_tailstock_not_active",
                                    "Tailstock 'retract' commanded while tailstock live center is not active.",
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Engage the tailstock before retracting, or remove the redundant retract."),
                                );
                            }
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
                if matches!(op.kind.as_str(), "dwell" | "optional_stop") {
                    validate_op_unknown_keys(op, s_title, st_title, report);
                    continue;
                }
                if op.kind == "bar_stop" {
                    validate_op_unknown_keys(op, s_title, st_title, report);
                    if tailstock_active {
                        report.add_error(
                            "CNC-L03",
                            "lathe_tailstock_collision",
                            "Cannot run 'bar_stop' while tailstock live center is active.",
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Retract the tailstock before advancing the turret bar stop."),
                        );
                    }
                    let tname = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("");
                    match prog.tools.get(tname) {
                        None => {
                            report.add_error(
                                "CNC-U10",
                                "unknown_tool",
                                format!("Tool '{tname}' referenced by 'bar_stop' is not declared in 'tools'."),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Declare a bar stop tool (e.g. `tool stop { type: bar_stop }`) in the tools block."),
                            );
                        }
                        Some(tf) => {
                            let tt = tf.get("type").and_then(EvalVal::as_str).unwrap_or("");
                            if tt != "bar_stop" {
                                report.add_warning(
                                    "CNC-L29",
                                    "bar_stop_tool_type",
                                    format!("bar_stop tool '{tname}' has type '{tt}' rather than 'bar_stop'."),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Declare the turret stop with `type: bar_stop` for clearest setup sheets and collision modeling."),
                                );
                            }
                        }
                    }
                    if let Some(zv) = op.fields.get("z") {
                        check_qty_unit_and_sign(zv, &[Dimension::Length], SignRule::Any, "bar_stop.z", Some(op.span), Some(s_title), Some(st_title), report);
                    }
                    if let Some(dv) = op.fields.get("dia") {
                        check_qty_unit_and_sign(dv, &[Dimension::Length, Dimension::Diameter], SignRule::NonNeg, "bar_stop.dia", Some(op.span), Some(s_title), Some(st_title), report);
                    }
                    if let Some(fv) = op.fields.get("feed") {
                        check_qty_unit_and_sign(fv, &[Dimension::FeedPerMin, Dimension::FeedPerRev], SignRule::Positive, "bar_stop.feed", Some(op.span), Some(s_title), Some(st_title), report);
                    }
                    continue;
                }
                if op.kind == "locate_datum" {
                    validate_op_unknown_keys(op, s_title, st_title, report);
                    validate_datum_pickup_method(prog, op, s_title, st_title, report);
                    if tailstock_active {
                        report.add_error(
                            "CNC-L03",
                            "lathe_tailstock_collision",
                            "Cannot run 'locate_datum' while tailstock live center is active.",
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Retract the tailstock before probing or locating Z0."),
                        );
                    }
                    if let Some(pt_name) = op.fields.get("probe_tool").and_then(EvalVal::as_str) {
                        if !pt_name.is_empty() {
                            match prog.tools.get(pt_name) {
                                None => {
                                    report.add_error(
                                        "CNC-L30",
                                        "lathe_locate_datum_probe_tool",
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
                                            "CNC-L30",
                                            "lathe_locate_datum_probe_tool",
                                            format!("locate_datum probe_tool '{pt_name}' has type '{ttype}', expected 'touch_probe'."),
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
                    if let Some(tv) = op.fields.get("tol") {
                        check_qty_unit_and_sign(tv, &[Dimension::Length], SignRule::Positive, "locate_datum.tol", Some(op.span), Some(s_title), Some(st_title), report);
                    }
                    match op.fields.get("z") {
                        None => {
                            report.add_error(
                                "CNC-L30",
                                "lathe_locate_datum_requires_z",
                                "Lathe 'locate_datum' requires a 'z' clause (e.g. `z: front_face(expected_z: 0mm, tol: 0.5mm)` or `z: shoulder(at_dia: 30mm, expected_z: -20mm, tol: 0.2mm)`).",
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Add a `z: front_face(...)` or `z: shoulder(...)` clause."),
                            );
                        }
                        Some(EvalVal::Call { name, kwargs, .. }) => {
                            let lname = name.to_ascii_lowercase();
                            if !matches!(lname.as_str(), "front_face" | "shoulder") {
                                report.add_error(
                                    "CNC-L30",
                                    "lathe_locate_datum_invalid_z",
                                    format!("Lathe locate_datum z clause '{name}(...)' is unsupported. Expected 'front_face(...)' or 'shoulder(...)'."),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Use `z: front_face(expected_z: ..., tol: ...)` or `z: shoulder(at_dia: ..., expected_z: ..., tol: ...)`."),
                                );
                            } else {
                                if let Some(ez) = kwargs.get("expected_z") {
                                    check_qty_unit_and_sign(ez, &[Dimension::Length], SignRule::Any, "locate_datum.z.expected_z", Some(op.span), Some(s_title), Some(st_title), report);
                                }
                                if let Some(tv) = kwargs.get("tol") {
                                    check_qty_unit_and_sign(tv, &[Dimension::Length], SignRule::Positive, "locate_datum.z.tol", Some(op.span), Some(s_title), Some(st_title), report);
                                }
                                if let Some(dv) = kwargs.get("at_dia") {
                                    check_qty_unit_and_sign(dv, &[Dimension::Length, Dimension::Diameter], SignRule::Positive, "locate_datum.z.at_dia", Some(op.span), Some(s_title), Some(st_title), report);
                                } else if lname == "shoulder" {
                                    report.add_error(
                                        "CNC-L30",
                                        "lathe_locate_datum_invalid_z",
                                        "Lathe locate_datum `z: shoulder(...)` requires `at_dia` specifying the diameter to touch the shoulder.",
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Provide `at_dia: <dia>mm` inside `shoulder(...)`."),
                                    );
                                }
                            }
                        }
                        Some(v) => {
                            let s = v.as_str().unwrap_or("").to_ascii_lowercase();
                            if !matches!(s.as_str(), "front_face" | "shoulder") {
                                report.add_error(
                                    "CNC-L30",
                                    "lathe_locate_datum_invalid_z",
                                    format!("Lathe locate_datum z value '{s}' is unsupported. Expected `front_face(...)` or `shoulder(...)`."),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    None,
                                );
                            }
                        }
                    }
                    continue;
                }
                if op.kind == "check_tool" {
                    validate_op_unknown_keys(op, s_title, st_title, report);
                    let tname = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("");
                    if !prog.tools.contains_key(tname) {
                        report.add_error(
                            "CNC-U10",
                            "unknown_tool",
                            format!("Tool '{tname}' referenced by 'check_tool' is not declared in 'tools'."),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            None,
                        );
                    }
                    let mode_raw = op.fields.get("mode").and_then(EvalVal::as_str);
                    if let Some(m) = mode_raw {
                        if !matches!(m, "breakage" | "length" | "radius" | "length_and_radius") {
                            report.add_error(
                                "CNC-L31",
                                "invalid_check_tool_mode",
                                format!("Unknown check_tool mode '{m}'. Expected 'breakage', 'length', 'radius', or 'length_and_radius'."),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Set mode to 'breakage', 'length', 'radius', or 'length_and_radius'."),
                            );
                        }
                    } else if op.fields.contains_key("mode") {
                        report.add_error(
                            "CNC-L31",
                            "invalid_check_tool_mode",
                            "check_tool.mode must be one of 'breakage', 'length', 'radius', or 'length_and_radius'.",
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            None,
                        );
                    }
                    if let Some(tv) = op.fields.get("tol") {
                        check_qty_unit_and_sign(tv, &[Dimension::Length], SignRule::Positive, "check_tool.tol", Some(op.span), Some(s_title), Some(st_title), report);
                    }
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

                validate_common_op(op, prog, tool_name, tool, "lathe", s_title, st_title, report);
                validate_turning_cutting_load(op, prog, tool_name, tool, stock_dia, machine, s_title, st_title, report);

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

                match op.kind.as_str() {
                    "face" => {
                        if tailstock_active {
                            report.add_error(
                                "CNC-L03",
                                "lathe_tailstock_collision",
                                "Cannot run 'face' across the front face while tailstock live center is active.",
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Face and center-drill the bar end before engaging the tailstock, or retract the tailstock first."),
                            );
                            report.attach_last_location(DiagnosticLocation {
                                setup_index: None,
                                x: 0.0,
                                y: 0.0,
                                z: tailstock_z.unwrap_or(0.0),
                                dia: Some(0.0),
                                overlay_kind: Some("zone_ring".into()),
                                short_label: Some("CNC-L03 · Live center clash".into()),
                                wedge_rz: None,
                                profile_rz: None,
                                angle_cue: None,
                                radius_mm: Some(6.0),
                                z_span: None,
                                ..Default::default()
                            });
                        }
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
                        } else {
                            // Issue #20: Validate turning insert geometry & approach clearance against profile
                            validate_turning_profile_accessibility(
                                op,
                                tool_name,
                                tool,
                                pname,
                                prof,
                                expected_side,
                                lathe_headstock,
                                lathe_turret,
                                lathe_default_mounting,
                                turned_od_profile,
                                current_front_z,
                                &prior_relief_zones,
                                stock_dia.map(|d| d * 0.5),
                                s_title,
                                st_title,
                                report,
                            );
                            if expected_side == "od" {
                                // Bug #11: OD profile must not cut into or below an existing internal bore
                                for pair in prof.segments.windows(2) {
                                    let (a, b) = (&pair[0], &pair[1]);
                                    if (a.z_mm - b.z_mm).abs() > 1e-6 {
                                        let z_lo = a.z_mm.min(b.z_mm);
                                        let z_hi = a.z_mm.max(b.z_mm);
                                        let min_seg_od = a.dia_mm.min(b.dia_mm);
                                        let max_bore = bore_profile.max_dia_on_range(z_lo, z_hi);
                                        if max_bore > 1e-3 && min_seg_od <= max_bore + 1e-6 {
                                            report.add_error(
                                                "CNC-L09",
                                                "lathe_od_breaks_through_bore",
                                                format!(
                                                    "OD profile '{pname}' turns down to Ø{min_seg_od:.2}mm across Z={z_lo:.1}..{z_hi:.1}mm, cutting into existing internal bore Ø{max_bore:.2}mm."
                                                ),
                                                Some(op.span),
                                                Some(s_title),
                                                Some(st_title),
                                                Some("Ensure OD diameters stay strictly larger than any pre-existing internal bore."),
                                            );
                                            report.attach_last_location(DiagnosticLocation {
                                                setup_index: None,
                                                x: (min_seg_od * 50.0).round() / 100.0,
                                                y: 0.0,
                                                z: ((0.5 * (z_lo + z_hi)) * 100.0).round() / 100.0,
                                                dia: Some((min_seg_od * 100.0).round() / 100.0),
                                                overlay_kind: Some("zone_ring".into()),
                                                short_label: Some("CNC-L09 · Cuts into bore".into()),
                                                wedge_rz: None,
                                                profile_rz: None,
                                                angle_cue: None,
                                                radius_mm: Some((max_bore * 50.0).round() / 100.0),
                                                z_span: Some([z_lo, z_hi]),
                                                ..Default::default()
                                            });
                                            break;
                                        }
                                    }
                                }
                                // CNC-L12: Euler-Bernoulli cantilever deflection & slenderness check
                                let doc_mm = q_val(op.fields.get("doc"), &[Dimension::Length])
                                    .or_else(|| q_val(op.fields.get("depth_of_cut"), &[Dimension::Length]))
                                    .unwrap_or(if op.kind == "turn_rough" { 2.0 } else { 0.35 });
                                let feed_mm_rev = q_val(op.fields.get("feed"), &[Dimension::FeedPerRev])
                                    .unwrap_or(if op.kind == "turn_rough" { 0.25 } else { 0.12 });
                                let mut cands: Vec<(f64, f64, f64)> = Vec::new();
                                for pair in prof.segments.windows(2) {
                                    let (a, b) = (&pair[0], &pair[1]);
                                    if (a.z_mm - b.z_mm).abs() > 1e-6 {
                                        for (pz, pd) in [
                                            (a.z_mm, a.dia_mm),
                                            (0.5 * (a.z_mm + b.z_mm), 0.5 * (a.dia_mm + b.dia_mm)),
                                            (b.z_mm, b.dia_mm),
                                        ] {
                                            if pd > 1.0 {
                                                let eff_pd = if stock_spec.is_hex_bar {
                                                    pd.min(stock_spec.stiffness_eq_dia_mm)
                                                } else {
                                                    pd
                                                };
                                                let bore_d = bore_profile.max_dia_on_range(eff_jaw_z, pz);
                                                cands.push((pz, eff_pd, bore_d));
                                            }
                                        }
                                    }
                                }
                                validate_lathe_cut_deflection(
                                    op,
                                    &cands,
                                    eff_jaw_z,
                                    doc_mm,
                                    feed_mm_rev,
                                    &mat_mech,
                                    tailstock_active,
                                    steady_rest,
                                    s_title,
                                    st_title,
                                    report,
                                );
                                turned_od_profile = Some(prof);
                            }
                        }
                        if matches!(op.kind.as_str(), "turn_finish" | "bore_finish") {
                            if let Some(cm_val) = op.fields.get("comp_mode") {
                                match parse_lathe_comp_mode(Some(cm_val)) {
                                    Ok(_) => {}
                                    Err(bad) if bad.trim().eq_ignore_ascii_case("wear") => {
                                        report.add_error(
                                            "CNC-L27",
                                            "lathe_comp_mode_wear_unsupported",
                                            format!(
                                                "Operation '{}' specifies comp_mode: 'wear', which is not used on 2-axis lathe turning. In lathe turning, 'cam' mode (G40) already uses the tool's dedicated X/Z wear offsets directly at the controller, while 'controller' mode emits nominal profile coordinates with G41/G42 TNRC.",
                                                op.kind
                                            ),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            Some("Use `comp_mode: cam` (default, G40 with X/Z wear offsets) or `comp_mode: controller` (G41/G42 TNRC)."),
                                        );
                                    }
                                    Err(bad) => {
                                        report.add_error(
                                            "CNC-L27",
                                            "invalid_comp_mode",
                                            format!(
                                                "Operation '{}' has unknown comp_mode '{bad}'. Expected 'cam' or 'controller'.",
                                                op.kind
                                            ),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            Some("Set comp_mode to 'cam' (default) or 'controller'."),
                                        );
                                    }
                                }
                            }
                            if resolve_lathe_comp_mode(op, tool) == LatheCompMode::Controller {
                                let nr = q_val(tool.get("nose_rad"), &[Dimension::Length]).unwrap_or(0.0);
                                if nr <= 1e-6 {
                                    report.add_warning(
                                        "CNC-L27",
                                        "controller_tnrc_zero_nose_rad",
                                        format!(
                                            "Operation '{}' uses comp_mode: 'controller' (G41/G42 TNRC), but tool '{tool_name}' has nose_rad <= 0mm.",
                                            op.kind
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Specify the physical insert nose_rad on the tool so lead-in clearance and setup-sheet R/T values are accurate."),
                                    );
                                } else if let Some(cr) = explicit_clr_rad {
                                    if cr <= 2.0 * nr + 1e-6 {
                                        report.add_warning(
                                            "CNC-L27",
                                            "controller_tnrc_small_clearance",
                                            format!(
                                                "Operation '{}' uses comp_mode: 'controller' with nose_rad={nr:.2}mm and clearance_rad={cr:.2}mm (<= 2*nose_rad); compiler will auto-expand TNRC lead-in/lead-out to >= {:.2}mm.",
                                                op.kind,
                                                (2.5 * nr).max(2.0)
                                            ),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            Some("Increase safety.clearance_rad above 2 * nose_rad for clean G41/G42 activation."),
                                        );
                                    }
                                }
                            }
                        }
                        if let Some(jfz) = eff_jaw_face_z_opt {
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
                                    let r_jaw = stock_dia.unwrap_or(40.0) * 0.5;
                                    report.attach_last_location(DiagnosticLocation {
                                        setup_index: None,
                                        x: r_jaw,
                                        y: 0.0,
                                        z: min_z,
                                        dia: Some(r_jaw * 2.0),
                                        overlay_kind: Some("zone_ring".into()),
                                        short_label: Some("CNC-L03 · Chuck jaw clash".into()),
                                        wedge_rz: None,
                                        profile_rz: None,
                                        angle_cue: None,
                                        radius_mm: Some(r_jaw),
                                        z_span: Some([jfz, jfz + jaw_margin]),
                                        ..Default::default()
                                    });
                                }
                            }
                        }
                        if op.kind.starts_with("bore_") {
                            if tailstock_active {
                                report.add_error(
                                    "CNC-L03",
                                    "lathe_tailstock_collision",
                                    format!("Cannot run internal '{}' while tailstock live center is active.", op.kind),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Retract the tailstock before internal boring operations."),
                                );
                                report.attach_last_location(DiagnosticLocation {
                                    setup_index: None,
                                    x: 0.0,
                                    y: 0.0,
                                    z: tailstock_z.unwrap_or(0.0),
                                    dia: Some(0.0),
                                    overlay_kind: Some("zone_ring".into()),
                                    short_label: Some("CNC-L03 · Live center clash".into()),
                                    wedge_rz: None,
                                    profile_rz: None,
                                    angle_cue: None,
                                    radius_mm: Some(6.0),
                                    z_span: None,
                                    ..Default::default()
                                });
                            }
                            let is_udrill_bore = crate::process_health::tool_is_udrill(tool);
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
                            if is_udrill_bore {
                                let bore_depth = (current_front_z - bore_z_lo).abs();
                                validate_udrill_eccentric_bore(
                                    op,
                                    tool_name,
                                    tool,
                                    pname,
                                    prof,
                                    bore_depth,
                                    s_title,
                                    st_title,
                                    report,
                                );
                            } else if let Some(mb) = min_bore {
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
                                let depth = (current_front_z - bore_z_lo).abs();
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
                            // Bug #11: ID bore must remain strictly smaller than OD
                            for pair in prof.segments.windows(2) {
                                let (a, b) = (&pair[0], &pair[1]);
                                if (a.z_mm - b.z_mm).abs() > 1e-6 {
                                    let z_lo = a.z_mm.min(b.z_mm);
                                    let z_hi = a.z_mm.max(b.z_mm);
                                    let max_seg_id = a.dia_mm.max(b.dia_mm);
                                    if let Some((min_od, _)) = od_dia_range_on_z(turned_od_profile, z_lo, z_hi, stock_dia) {
                                        // On hex bar the wall is thinnest at the flats, not the corners.
                                        let min_od = if stock_spec.is_hex_bar && stock_spec.has_explicit_size {
                                            min_od.min(stock_spec.across_flats_mm)
                                        } else {
                                            min_od
                                        };
                                        if max_seg_id >= min_od - 1e-6 {
                                            report.add_error(
                                                "CNC-L04",
                                                "lathe_bore_exceeds_od",
                                                format!(
                                                    "ID bore profile '{pname}' diameter Ø{max_seg_id:.2}mm reaches or exceeds workpiece OD Ø{min_od:.2}mm."
                                                ),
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
                        if op.kind == "drill" {
                            if let Err(bad) = parse_depth_ref(op.fields.get("depth_ref")) {
                                report.add_error(
                                    "CNC-L26",
                                    "invalid_depth_ref",
                                    format!("Operation 'drill' has unknown depth_ref '{bad}'. Expected 'full_dia' or 'tip'."),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Use 'depth_ref: full_dia' or 'depth_ref: tip'."),
                                );
                            }
                        }
                        let depth = q_val(op.fields.get("depth"), &[Dimension::Length]);
                        let base_depth = depth.unwrap_or(20.0).max(0.0);
                        let tool_type_dr = tool.get("type").and_then(EvalVal::as_str).unwrap_or("");
                        let drill_tip_h = if op.kind == "drill"
                            && tool_type_dr == "twist_drill"
                            && resolve_explicit_depth_ref(op, tool) == Some(LatheDepthRef::FullDia)
                        {
                            let d_mm = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(0.0);
                            let ang = q_val(tool.get("angle"), &[Dimension::Angle]).unwrap_or(118.0);
                            drill_point_cone_height_mm(d_mm, ang)
                        } else {
                            0.0
                        };
                        let eff_depth = base_depth + drill_tip_h;
                        let drill_z_bottom = if is_back_datum {
                            setup_front_z - eff_depth
                        } else {
                            -eff_depth
                        };
                        if is_back_datum {
                            if let Some(jfz) = eff_jaw_face_z_opt {
                                if drill_z_bottom <= jfz + jaw_margin {
                                    report.add_error(
                                        "CNC-L03",
                                        "lathe_chuck_collision",
                                        format!("Centerline '{}' reaches Z={drill_z_bottom:.2}mm, violating chuck jaw face at Z={jfz}mm (+{jaw_margin}mm margin).", op.kind),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        None,
                                    );
                                }
                            }
                        }
                        if matches!(op.kind.as_str(), "center_drill" | "spot_drill") {
                            center_drilled = true;
                            let ttype = tool.get("type").and_then(EvalVal::as_str).unwrap_or("center_drill");
                            let cd_angle = q_val(tool.get("angle"), &[Dimension::Angle])
                                .unwrap_or(if ttype == "spot_drill" { 90.0 } else { 60.0 });
                            let pilot_dia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter])
                                .unwrap_or(3.15);
                            let pilot_len = q_val(tool.get("pilot_len"), &[Dimension::Length])
                                .unwrap_or(pilot_dia);
                            center_drill_seat = Some((
                                tool_name.to_string(),
                                ttype.to_string(),
                                cd_angle,
                                eff_depth,
                                pilot_len,
                            ));
                        }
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
                        let tool_dia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]).or_else(|| {
                            tool.get("spec")
                                .and_then(EvalVal::as_str)
                                .and_then(parse_iso_metric)
                                .map(|(d, _)| d)
                        });
                        // Bug #11: centerline hole tool must be smaller than stock bar & turned OD
                        if let Some(td) = tool_dia {
                            let max_drill_bar = if stock_spec.has_explicit_size {
                                Some(stock_spec.across_flats_mm)
                            } else {
                                None
                            };
                            if let Some(sd) = max_drill_bar {
                                if td >= sd - 1e-6 {
                                    let bar_desc = if stock_spec.is_hex_bar {
                                        format!("hex bar across-flats ({sd:.2}mm)")
                                    } else {
                                        format!("bar stock diameter (Ø{sd:.2}mm)")
                                    };
                                    report.add_error(
                                        "CNC-L08",
                                        "lathe_drill_exceeds_stock",
                                        format!(
                                            "Centerline '{}' tool '{tool_name}' diameter (Ø{td:.2}mm) must be smaller than {bar_desc}.",
                                            op.kind
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Use a drill smaller than the workpiece diameter or larger bar stock."),
                                    );
                                }
                            }
                            if let Some((min_od, _)) = od_dia_range_on_z(turned_od_profile, drill_z_bottom, current_front_z - 1e-3, None) {
                                if td >= min_od - 1e-6 {
                                    report.add_error(
                                        "CNC-L08",
                                        "lathe_drill_exceeds_od",
                                        format!(
                                            "Centerline '{}' tool '{tool_name}' diameter (Ø{td:.2}mm) meets or exceeds turned OD (Ø{min_od:.2}mm).",
                                            op.kind
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        None,
                                    );
                                }
                            }
                        }
                        let is_udrill_lathe = crate::process_health::tool_is_udrill(tool);
                        if op.kind == "drill" && is_udrill_lathe {
                            let td_val = tool_dia.unwrap_or(0.0);
                            let prior_smaller_drill = last_centerline_drill
                                .is_some_and(|(prev_d, _, _)| td_val > 0.5 && prev_d < td_val - 0.05);
                            if center_drilled || prior_smaller_drill {
                                report.add_warning(
                                    "CNC-L14",
                                    "udrill_prior_spot_or_pilot",
                                    format!(
                                        "Indexable U-drill '{tool_name}' runs on lathe centerline after a prior center_drill/spot_drill or smaller pilot drill — pre-spotting or pilot drilling leaves an unsupported center that causes severe radial deflection and insert fracture."
                                    ),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Remove the prior center_drill/spot_drill/pilot drill and start the U-drill directly on a flat faced solid end."),
                                );
                            }
                            validate_udrill_common_safety(
                                op,
                                tool_name,
                                tool,
                                eff_depth,
                                "CNC-L14",
                                s_title,
                                st_title,
                                report,
                            );
                        }
                        // Bug #12: Lathe tap pilot hole & feed-vs-pitch validation
                        if op.kind == "tap" {
                            validate_tap_feed_vs_pitch(op, tool, "CNC-L08", s_title, st_title, report);
                            let spec = op
                                .fields
                                .get("spec")
                                .or_else(|| tool.get("spec"))
                                .and_then(EvalVal::as_str)
                                .unwrap_or("");
                            let avail_bore = bore_profile.min_dia_on_range(drill_z_bottom, current_front_z);
                            if avail_bore < 1e-3 {
                                report.add_error(
                                    "CNC-L08",
                                    "lathe_tap_requires_pilot",
                                    format!(
                                        "Lathe tap '{tool_name}' ({spec}) requires a prior drilled/bored pilot hole across Z=0..-{eff_depth:.1}mm."
                                    ),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Add a prior centerline `drill` at the ISO minor diameter deeper than tap depth + lead."),
                                );
                            } else if let Some((_, p_min, p_max)) = iso_metric_minor_band(spec) {
                                if avail_bore < p_min || avail_bore > p_max {
                                    report.add_error(
                                        "CNC-L08",
                                        "lathe_tap_pilot_band",
                                        format!(
                                            "Lathe tap '{spec}' has pilot bore Ø{avail_bore:.2}mm outside ISO minor-diameter band ({p_min:.2}..{p_max:.2}mm)."
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        None,
                                    );
                                }
                            }
                            if let Some((ddia, ddepth, dangle)) = last_centerline_drill {
                                let prev_len = report.diagnostics.len();
                                check_tap_blind_bottoming(
                                    op,
                                    tool,
                                    ddia,
                                    ddepth,
                                    dangle,
                                    eff_depth,
                                    "CNC-L14",
                                    "on lathe centerline",
                                    s_title,
                                    st_title,
                                    report,
                                );
                                if report.diagnostics.len() > prev_len {
                                    let cone_h = drill_point_cone_mm(ddia, dangle);
                                    report.attach_last_location(DiagnosticLocation {
                                        setup_index: None,
                                        x: 0.0,
                                        y: 0.0,
                                        z: -ddepth + cone_h * 0.5,
                                        dia: Some(ddia),
                                        overlay_kind: Some("tap_cone".into()),
                                        short_label: Some("CNC-L14 · Tap bottoms in cone".into()),
                                        wedge_rz: None,
                                        profile_rz: None,
                                        angle_cue: None,
                                        radius_mm: Some(ddia * 0.5),
                                        z_span: Some([-ddepth, -ddepth + cone_h]),
                                        ..Default::default()
                                    });
                                }
                            }
                        } else if let Some(td) = tool_dia {
                            bore_profile.add_axial_hole(current_front_z.max(setup_front_z), drill_z_bottom, td);
                            if op.kind == "drill" {
                                let tip_angle = if is_udrill_lathe {
                                    180.0
                                } else {
                                    q_val(tool.get("angle"), &[Dimension::Angle]).unwrap_or(118.0)
                                };
                                last_centerline_drill = Some((td, eff_depth, tip_angle));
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
                            .unwrap_or(if tool_type == "id_groove" {
                                "id"
                            } else if tool_type == "face_groove" {
                                "face"
                            } else {
                                "od"
                            });
                        let is_face = side == "face" || tool_type == "face_groove";
                        let is_id = !is_face && (side == "id" || tool_type == "id_groove");
                        if tailstock_active && (is_id || is_face) {
                            report.add_error(
                                "CNC-L03",
                                "lathe_tailstock_collision",
                                format!(
                                    "Cannot run '{}' groove while tailstock live center is active.",
                                    if is_face { "face" } else { "id" }
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Retract the tailstock before internal or face grooving."),
                            );
                        }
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
                                let depth = (current_front_z - groove_z_lo).abs();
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
                            if let (Some(td), Some(sd)) = (to_dia, stock_dia) {
                                let od_hi = od_dia_at_z(turned_od_profile, Some(groove_z_hi), sd);
                                let od_lo = od_dia_at_z(turned_od_profile, Some(groove_z_lo), sd);
                                let local_od = od_hi.min(od_lo);
                                if local_od > 1e-3 && td >= local_od - 1e-6 {
                                    report.add_error(
                                        "CNC-L09",
                                        "lathe_id_groove_breaks_through_od",
                                        format!(
                                            "ID groove to Ø{td:.2}mm across Z={groove_z_lo:.1}..{groove_z_hi:.1}mm breaks through external OD Ø{local_od:.2}mm."
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Keep ID groove `to_dia` strictly smaller than the external OD wall across the groove Z span."),
                                    );
                                }
                            }
                            if let Some(td) = to_dia {
                                bore_profile.add_axial_hole(groove_z_hi, groove_z_lo, td);
                            }
                        } else if !is_face {
                            if let Some(td) = to_dia {
                                let groove_z_hi = z_start.unwrap_or(0.0);
                                let groove_z_lo = groove_z_hi - gw.or(tw).unwrap_or(0.0).max(0.0);
                                if td <= 1e-6 {
                                    report.add_error(
                                        "CNC-L07",
                                        "lathe_groove_crosses_centerline",
                                        format!(
                                            "OD groove target diameter (Ø{td:.2}mm) must be strictly positive and cannot cross the spindle centerline."
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Use a positive `to_dia` for OD grooving, or use `part_off` to sever to centerline."),
                                    );
                                }
                                let max_bore = bore_profile.max_dia_on_range(groove_z_lo, groove_z_hi);
                                if max_bore > 1e-3 && td <= max_bore + 1e-6 {
                                    report.add_error(
                                        "CNC-L09",
                                        "lathe_od_groove_breaks_through_bore",
                                        format!(
                                            "OD groove down to Ø{td:.2}mm across Z={groove_z_lo:.1}..{groove_z_hi:.1}mm breaks through into existing internal bore Ø{max_bore:.2}mm."
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Keep OD groove `to_dia` strictly larger than any pre-existing internal bore across the groove Z span."),
                                    );
                                }
                                if let Some(sd) = stock_dia {
                                    let local_od = od_dia_at_z(turned_od_profile, z_start, sd);
                                    if td >= local_od - 1e-6 {
                                        report.add_error(
                                            "CNC-L07",
                                            "lathe_groove_invalid_diameter",
                                            format!(
                                                "OD groove target diameter (Ø{td:.2}mm) must be strictly smaller than local OD (Ø{local_od:.2}mm)."
                                            ),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            Some("Set `to_dia` below the local outer diameter for an OD groove (or use `side: id` for an internal groove)."),
                                        );
                                    } else if let Some(md) = tmd {
                                        let radial_depth = (local_od - td) / 2.0;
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
                                }
                            }
                        }
                        if !is_face {
                            if let (Some(zs), Some(td)) = (z_start, to_dia) {
                                let w = gw.or(tw).unwrap_or(3.0).max(0.1);
                                prior_relief_zones.push(turning_geom::ClearedReliefZone {
                                    z_lo: zs - w,
                                    z_hi: zs,
                                    rad_mm: td * 0.5,
                                    is_id,
                                });
                            }
                        }
                        if !is_id && !is_face {
                            if let Some(zs) = z_start {
                                let local_od = od_dia_at_z(
                                    turned_od_profile,
                                    Some(zs),
                                    stock_stiffness_dia.unwrap_or(0.0),
                                );
                                let live_d = to_dia.map_or(local_od, |td| td.min(local_od)).max(1.0);
                                let bore_d = bore_profile.max_dia_on_range(eff_jaw_z, zs);
                                let doc_mm = gw.or(tw).unwrap_or(3.0);
                                let feed_mm_rev = q_val(op.fields.get("feed"), &[Dimension::FeedPerRev]).unwrap_or(0.08);
                                validate_lathe_cut_deflection(
                                    op,
                                    &[(zs, live_d, bore_d)],
                                    eff_jaw_z,
                                    doc_mm,
                                    feed_mm_rev,
                                    &mat_mech,
                                    tailstock_active,
                                    steady_rest,
                                    s_title,
                                    st_title,
                                    report,
                                );
                            }
                        }
                        if let (Some(jfz), Some(zs), Some(g)) = (eff_jaw_face_z_opt, z_start, gw) {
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
                        let spec = op.fields.get("spec").and_then(EvalVal::as_str).unwrap_or("");
                        let thread_side = op.fields.get("side").and_then(EvalVal::as_str).unwrap_or(
                            if tool.get("type").and_then(EvalVal::as_str) == Some("id_thread") {
                                "id"
                            } else {
                                "od"
                            },
                        );
                        let resolved_thread = turning_geom::resolve_lathe_thread_spec(&op.fields);
                        if let Some(ref tspec) = resolved_thread {
                            let major_dia = tspec.major_dia_mm;
                            let pitch = tspec.pitch_mm;
                            let spec_lbl = if spec.is_empty() { tspec.label.as_str() } else { spec };
                            // Bug #12: Validate thread pitch against threading insert pitch_range
                            if let Some(EvalVal::Range(a, b)) = tool.get("pitch_range") {
                                if let (Some(pa), Some(pb)) = (
                                    q_val(Some(a), &[Dimension::Length]),
                                    q_val(Some(b), &[Dimension::Length]),
                                ) {
                                    let (p_lo, p_hi) = (pa.min(pb), pa.max(pb));
                                    if pitch < p_lo - 1e-6 || pitch > p_hi + 1e-6 {
                                        report.add_error(
                                            "CNC-L05",
                                            "lathe_thread_pitch_range",
                                            format!(
                                                "Thread '{spec_lbl}' pitch ({pitch:.3}mm) is outside tool '{tool_name}' pitch_range ({p_lo:.3}mm..{p_hi:.3}mm)."
                                            ),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            Some("Use a threading insert whose pitch_range covers this thread pitch."),
                                        );
                                    }
                                }
                            }
                            // Bug #10: Validate thread major diameter & Z span against part OD/shoulders or bore
                            if let (Some(zs), Some(ze)) = (z_start, z_end) {
                                let z_lo = zs.min(ze);
                                let z_hi = zs.max(ze);
                                let taper_dia_pad = if tspec.taper_ratio > 0.0 {
                                    (z_hi - z_lo) * tspec.taper_ratio * 2.0 + 0.5
                                } else {
                                    0.0
                                };
                                if thread_side == "od" {
                                    if let Some((min_od, max_od)) =
                                        od_dia_range_on_z(turned_od_profile, z_lo, z_hi, stock_dia)
                                    {
                                        if max_od > major_dia + 1.0 + taper_dia_pad {
                                            report.add_error(
                                                "CNC-L05",
                                                "lathe_thread_diameter_mismatch",
                                                format!(
                                                    "OD thread '{spec_lbl}' (major Ø{major_dia:.2}mm) does not match workpiece OD (up to Ø{max_od:.2}mm across Z={z_lo:.1}..{z_hi:.1}mm) — threading tool would crash into larger diameter/shoulder."
                                                ),
                                                Some(op.span),
                                                Some(s_title),
                                                Some(st_title),
                                                Some("Match thread `spec` to the turned diameter and keep `z_end` clear of larger shoulders."),
                                            );
                                        } else if max_od < major_dia - 0.5 * pitch - 0.5 - taper_dia_pad {
                                            report.add_error(
                                                "CNC-L05",
                                                "lathe_thread_diameter_mismatch",
                                                format!(
                                                    "OD thread '{spec_lbl}' (major Ø{major_dia:.2}mm) exceeds workpiece diameter (Ø{max_od:.2}mm across Z={z_lo:.1}..{z_hi:.1}mm)."
                                                ),
                                                Some(op.span),
                                                Some(s_title),
                                                Some(st_title),
                                                None,
                                            );
                                        }
                                        let first_pass = q_val(op.fields.get("first_pass"), &[Dimension::Length]).unwrap_or(0.25);
                                        let bore_d = bore_profile.max_dia_on_range(eff_jaw_z, z_hi);
                                        let defl_od = od_dia_range_on_z(turned_od_profile, z_lo, z_hi, stock_stiffness_dia)
                                            .map(|(lo, _)| lo)
                                            .unwrap_or(min_od);
                                        validate_lathe_cut_deflection(
                                            op,
                                            &[(z_hi, defl_od.max(1.0), bore_d)],
                                            eff_jaw_z,
                                            first_pass,
                                            pitch,
                                            &mat_mech,
                                            tailstock_active,
                                            steady_rest,
                                            s_title,
                                            st_title,
                                            report,
                                        );
                                    }
                                } else if thread_side == "id" {
                                    let avail_bore = bore_profile.min_dia_on_range(z_lo, z_hi);
                                    if avail_bore < 1e-3 {
                                        report.add_error(
                                            "CNC-L05",
                                            "lathe_id_thread_requires_bore",
                                            format!(
                                                "ID thread '{spec_lbl}' requires a pre-drilled/bored hole across Z={z_lo:.1}..{z_hi:.1}mm."
                                            ),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            None,
                                        );
                                    } else {
                                        let (_, d1_min, d1_max) = tspec.id_minor_band_mm();
                                        if avail_bore < d1_min - 0.5 || avail_bore > major_dia - 0.25 * pitch {
                                            report.add_error(
                                                "CNC-L05",
                                                "lathe_thread_diameter_mismatch",
                                                format!(
                                                    "ID thread '{spec_lbl}' has bore Ø{avail_bore:.2}mm incompatible with minor-diameter band ({d1_min:.2}..{d1_max:.2}mm)."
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
                        }
                        let parsed_pitch = resolved_thread.as_ref().map(|t| t.pitch_mm).unwrap_or(1.5);
                        let run_in = q_val(op.fields.get("run_in"), &[Dimension::Length])
                            .unwrap_or(2.0 * parsed_pitch)
                            .max(parsed_pitch);
                        let default_tip_offset = if thread_side == "id" {
                            (2.0 * parsed_pitch).max(2.0)
                        } else {
                            (1.5 * parsed_pitch).max(1.5)
                        };
                        let tip_offset = q_val(tool.get("tip_offset"), &[Dimension::Length])
                            .unwrap_or(default_tip_offset)
                            .max(0.0);
                        if let (Some(jfz), Some(zs), Some(ze)) = (eff_jaw_face_z_opt, z_start, z_end) {
                            let min_cut_z = if ze < zs { ze } else { zs - run_in };
                            let eff_end = min_cut_z - tip_offset;
                            if eff_end <= jfz + jaw_margin {
                                report.add_error(
                                    "CNC-L05",
                                    "lathe_thread_clearance",
                                    format!(
                                        "Thread end Z={min_cut_z}mm (effective leading edge Z={eff_end:.2}mm with {tip_offset:.2}mm tip_offset) leaves insufficient clearance before chuck jaws (Z={jfz}mm +{jaw_margin}mm margin)."
                                    ),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Increase jaw clearance, shorten thread length, or adjust tool tip_offset."),
                                );
                            }
                        }
                        if tailstock_active {
                            if thread_side == "id" {
                                report.add_error(
                                    "CNC-L03",
                                    "lathe_tailstock_collision",
                                    "Cannot run internal ('id') threading while tailstock live center is active.",
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Retract the tailstock before internal threading."),
                                );
                            } else if let (Some(tz), Some(zs), Some(ze)) = (tailstock_z, z_start, z_end) {
                                let lead_z = if ze < zs { zs + run_in } else { ze };
                                if lead_z >= tz {
                                    report.add_error(
                                        "CNC-L03",
                                        "lathe_tailstock_collision",
                                        format!(
                                            "Thread lead-in (z_start={zs}mm + run_in={run_in:.2}mm -> Z={lead_z:.2}mm) collides with tailstock at Z={tz}mm."
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Reduce run_in or retract tailstock before threading near the front face."),
                                    );
                                }
                            }
                        }
                    }
                    "knurl" => {
                        let z_start = q_val(op.fields.get("z_start"), &[Dimension::Length]);
                        let z_end = q_val(op.fields.get("z_end"), &[Dimension::Length]);
                        let wheel_w = q_val(tool.get("width"), &[Dimension::Length]).unwrap_or(8.0);
                        if let (Some(jfz), Some(zs), Some(ze)) = (eff_jaw_face_z_opt, z_start, z_end) {
                            let min_z = zs.min(ze) - wheel_w * 0.5;
                            if min_z <= jfz + jaw_margin {
                                report.add_error(
                                    "CNC-L05",
                                    "lathe_knurl_clearance",
                                    format!(
                                        "Knurl zone Z={:.2}..{:.2}mm (effective edge Z={:.2}mm) leaves insufficient clearance before chuck jaws (Z={:.2}mm +{:.1}mm margin).",
                                        zs, ze, min_z, jfz, jaw_margin
                                    ),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Move the knurl zone away from the chuck jaws or increase stick-out."),
                                );
                            }
                        }
                    }
                    "part_off" => {
                        part_off_seen = true;
                        if tailstock_active {
                            report.add_error(
                                "CNC-L03",
                                "lathe_tailstock_collision",
                                "Cannot run 'part_off' while tailstock live center is active (risk of part ejection and blade breakage).",
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Add 'tailstock { action: retract }' before parting off."),
                            );
                        }
                        let at_z = q_val(op.fields.get("at_z"), &[Dimension::Length]);
                        let bw = q_val(tool.get("width"), &[Dimension::Length]).unwrap_or(3.0);
                        if let (Some(jfz), Some(az)) = (eff_jaw_face_z_opt, at_z) {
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
        if tailstock_active {
            report.add_warning(
                "CNC-L11",
                "lathe_tailstock_unretracted",
                format!(
                    "Setup '{}' finishes while tailstock live center is still active.",
                    s_title
                ),
                Some(setup.span),
                Some(s_title),
                None,
                Some("Add 'tailstock { action: retract }' before setup completion."),
            );
        }
        if let Some(so) = stock_stick_out {
            setup_stick_outs.insert(setup.index, so);
        }
        finished_lathe_bores.insert(setup.index, (setup, bore_profile));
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
        stud: Option<([f64; 2], [f64; 2], f64)>,
    },
    Polygon {
        pts: Vec<(f64, f64)>,
        z_top: f64,
        stud: Option<([f64; 2], [f64; 2], f64)>,
    },
}

impl ClampZone {
    fn z_top(&self) -> f64 {
        match self {
            Self::Box { z_top, .. } | Self::Polygon { z_top, .. } => *z_top,
        }
    }

    fn stud_box(&self) -> Option<([f64; 2], [f64; 2], f64)> {
        match self {
            Self::Box { stud, .. } | Self::Polygon { stud, .. } => *stud,
        }
    }

    fn stud_z_top(&self) -> Option<f64> {
        self.stud_box().map(|(_, _, sz)| sz)
    }

    fn stud_contains_xy_with_margin(&self, x: f64, y: f64, margin: f64) -> bool {
        let Some(([sx0, sx1], [sy0, sy1], _)) = self.stud_box() else {
            return false;
        };
        let m = margin.max(0.0);
        x >= sx0 - m && x <= sx1 + m && y >= sy0 - m && y <= sy1 + m
    }

    fn contains_xy_with_margin(&self, x: f64, y: f64, margin: f64) -> bool {
        let m = margin.max(0.0);
        match self {
            Self::Box {
                x_min,
                x_max,
                y_min,
                y_max,
                ..
            } => x >= *x_min - m && x <= *x_max + m && y >= *y_min - m && y <= *y_max + m,
            Self::Polygon { pts, .. } => {
                if point_in_polygon(x, y, pts) {
                    return true;
                }
                if m > 1e-6 && pts.len() >= 3 {
                    for i in 0..pts.len() {
                        let a = pts[i];
                        let b = pts[(i + 1) % pts.len()];
                        if crate::geom2d::point_to_segment_dist(x, y, a, b) <= m {
                            return true;
                        }
                    }
                }
                false
            }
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
    left_depth_mm: f64,
    right_depth_mm: f64,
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

fn workholding_has_rotational_lock(wh_type: &str) -> bool {
    wh_type.is_empty()
        || matches!(
            wh_type,
            "vise"
                | "hard_vise"
                | "soft_jaws"
                | "stepped_soft_jaws"
                | "five_axis_vise"
                | "dovetail_vise"
                | "dowel_subplate"
                | "zero_point_chuck"
                | "pyramid"
        )
}

/// Determine whether a `locate_datum` operation leaves Z-rotation unlocked (`CNC-M14`).
/// Returns `Some(reason)` when unlocked:
/// - Explicit `rotation: none_axisymmetric`, OR
/// - Omitted `rotation` on a non-vise / non-self-locating fixture (e.g. `strap_clamps`,
///   `toe_clamps`, `fixture_plate`, `3_jaw_chuck`) when `xy` does not itself lock Z-rotation
///   (e.g. single `bore`, `boss`, `single_edge`, etc. — unlike `two_holes`/`two_bosses`/`two_slots`/`dowel_pins`).
fn locate_datum_unlocked_rotation_reason(
    xy_call: Option<(&str, Option<&HashMap<String, EvalVal>>)>,
    rot_call: Option<(&str, Option<&HashMap<String, EvalVal>>)>,
    wh_type: &str,
) -> Option<&'static str> {
    match rot_call {
        Some(("none_axisymmetric", _)) => Some("explicit_none_axisymmetric"),
        Some(_) => None,
        None => {
            let xy_locks_rot = xy_call.is_some_and(|(n, _)| {
                matches!(
                    n,
                    "two_holes"
                        | "two_bosses"
                        | "two_slots"
                        | "two_features"
                        | "dowel_pins"
                        | "soft_jaw_pocket"
                )
            });
            if xy_locks_rot || workholding_has_rotational_lock(wh_type) {
                None
            } else {
                Some("omitted_rotation_on_non_vise")
            }
        }
    }
}

/// Check whether a pre-`locate_datum` `face_mill` cut down to `min_faced_z` machined away
/// the entire Z-span of a published datum feature referenced by `locate_datum` or `reclamp`.
#[allow(clippy::too_many_arguments)]
fn check_datum_machined_away_by_face_mill(
    tag: &str,
    info: &DatumFeatureInfo,
    min_faced_z: Option<f64>,
    same_axis: bool,
    opp_axis: bool,
    part_thickness: Option<f64>,
    op: &ExpandedOp,
    s_title: &str,
    st_title: &str,
    report: &mut ValidationReport,
) {
    let Some(fz) = min_faced_z else {
        return;
    };
    if (info.z_top - info.z_bottom).abs() <= 1e-4 {
        return;
    }
    let feat_z_lo = if same_axis {
        Some(info.z_bottom.min(info.z_top))
    } else if opp_axis {
        part_thickness.map(|pt| -pt - info.z_top.max(info.z_bottom))
    } else {
        None
    };
    if let Some(z_lo) = feat_z_lo {
        if fz <= z_lo + 0.05 {
            report.add_error(
                "CNC-M10",
                "datum_feature_machined_away",
                format!(
                    "Datum feature '{tag}' was machined away by an earlier 'face_mill' (faced down to Z={fz:.2}mm, below feature floor Z={z_lo:.2}mm) and can no longer be probed or seated against."
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Reduce face_mill depth, machine the datum feature deeper in the earlier setup, or locate off a surviving datum feature."),
            );
        }
    }
}

fn collect_published_datum_entries(
    op: &ExpandedOp,
    prog: &ExpandedProgram,
    tool: &HashMap<String, EvalVal>,
    setup_index: usize,
    cut_depth: f64,
    z_top: Option<f64>,
    z_bot: Option<f64>,
) -> Vec<(String, DatumFeatureInfo)> {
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
    if pub_tags.is_empty() {
        return Vec::new();
    }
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
    pub_tags
        .into_iter()
        .map(|dtag| {
            (
                dtag,
                DatumFeatureInfo {
                    setup_index,
                    cx,
                    cy,
                    dia: dia_opt,
                    z_top: zt,
                    z_bottom: zb,
                },
            )
        })
        .collect()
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
        "spot_drill" | "drill" | "countersink" | "ream" | "bore" | "circle_mill" | "tap" | "thread_mill" => {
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

/// Rule M15: validate XY datum declarations (`corner`, `x_zero`, `y_zero`, `pickup`, `visual_margin`).
///
/// On `mill_3axis` block stock, ClearNC natively supports both stock-center datums and corner/edge
/// G54/G55 datums (`corner: front_left | bottom_left | rear_left | top_left | front_right |
/// bottom_right | rear_right | top_right`, `x_zero: stock_left | stock_right | stock_center |
/// part_left | part_right`, `y_zero: stock_front | stock_rear | stock_center | part_front |
/// part_rear`) as well as Rough Visual Setup Mode (`pickup: rough_visual, visual_margin: 3.0mm`).
///
/// Legacy ambiguous edge names (`left_edge`, `front_edge`, etc.) and non-center datums on
/// `mill_5axis` continue to emit `CNC-M15` errors rather than being silently ignored.
fn check_xy_datum(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    is_mill3: bool,
    report: &mut ValidationReport,
) {
    let Some((sx, sy, _)) = crate::motion::setup_stock_dims(prog, setup, None) else {
        return; // stock from another program keeps that program's coordinates
    };
    let located = setup.datum.contains_key("xy_from_datum")
        || setup
            .steps
            .iter()
            .flat_map(|st| &st.ops)
            .any(|op| matches!(op.kind.as_str(), "datum_pickup" | "locate_datum"));

    // Validate `datum.part_ref` if declared (single-setup finished-wall contour reference).
    let mut invalid_part_ref = false;
    if let Some(part_ref_val) = setup.datum.get("part_ref") {
        if !is_mill3 {
            invalid_part_ref = true;
            report.add_error(
                "CNC-M15",
                "xy_datum_not_supported",
                format!(
                    "Datum part_ref is only supported on mill_3axis block stock, not {}.",
                    prog.flavor
                ),
                Some(setup.span),
                Some(setup.title.as_str()),
                None,
                Some("Remove `part_ref` or use `x_zero: stock_center, y_zero: stock_center` on non-mill_3axis programs."),
            );
        } else {
            match part_ref_val {
                EvalVal::Ident(name) | EvalVal::Str(name) => {
                    if !prog.contours.contains_key(name.as_str()) {
                        invalid_part_ref = true;
                        report.add_error(
                            "CNC-M15",
                            "missing_datum_part_ref",
                            format!(
                                "Datum part_ref contour '{name}' does not exist in program contours."
                            ),
                            Some(setup.span),
                            Some(setup.title.as_str()),
                            None,
                            Some("Declare the referenced contour in the program (e.g. `contour outer_rect { rect center: (0mm, 0mm), size: (80mm, 50mm) }`) and match its name in `datum { part_ref: outer_rect }`."),
                        );
                    }
                }
                _ => {
                    invalid_part_ref = true;
                    report.add_error(
                        "CNC-M15",
                        "invalid_datum_part_ref",
                        "Datum part_ref must be a contour identifier or string name.".to_string(),
                        Some(setup.span),
                        Some(setup.title.as_str()),
                        None,
                        Some("Example: `datum { work_offset: \"G54\", corner: front_left, part_ref: outer_rect, z_zero: stock_top }`."),
                    );
                }
            }
        }
    }

    // Validate `datum.pre_machined` if declared
    if let Some(pm_val) = setup.datum.get("pre_machined") {
        if let Err(bad_tokens) = crate::datum_frame::parse_pre_machined_val(pm_val) {
            report.add_error(
                "CNC-M15",
                "invalid_pre_machined",
                format!(
                    "datum.pre_machined contains unrecognized face(s): {}. Expected true/false, all, xy/sides, or faces from: left (-x/x_min), right (+x/x_max), front (-y/y_min), rear/back (+y/y_max), top (+z/z_max), bottom (-z/z_min).",
                    bad_tokens.join(", ")
                ),
                Some(setup.span),
                Some(setup.title.as_str()),
                None,
                Some("Example: `datum { work_offset: \"G54\", x_zero: part_left, y_zero: part_front, pre_machined: [left, front] }` or declare `pre_machined` on `stock`."),
            );
        }
    }

    // Validate `datum.pickup` (and `visual_margin`) if declared
    let pickup_res = crate::datum_frame::parse_pickup_mode(setup);
    if let Err(bad_pickup) = &pickup_res {
        report.add_error(
            "CNC-M15",
            "invalid_datum_pickup",
            format!(
                "Datum pickup '{bad_pickup}' is not supported. Expected 'edge_finder', 'probe', or 'rough_visual'."
            ),
            Some(setup.span),
            Some(setup.title.as_str()),
            None,
            Some("Use `pickup: rough_visual` (with optional `visual_margin: 3.0mm`) for eyeballed Op 1 corner setups, or omit `pickup` for standard edge-finding/probing."),
        );
    }

    // Validate `datum.corner` shorthand if declared
    if let Some(corner_val) = setup.datum.get("corner") {
        let raw_corner = corner_val.as_str().unwrap_or("");
        if !is_mill3 {
            report.add_error(
                "CNC-M15",
                "xy_datum_not_supported",
                format!(
                    "Datum corner: '{raw_corner}' is only supported on mill_3axis block stock, not {}.",
                    prog.flavor
                ),
                Some(setup.span),
                Some(setup.title.as_str()),
                None,
                Some("Use `x_zero: stock_center, y_zero: stock_center` on 5-axis programs."),
            );
        } else if crate::datum_frame::parse_corner_shorthand(raw_corner).is_none() {
            report.add_error(
                "CNC-M15",
                "invalid_datum_corner",
                format!(
                    "Datum corner: '{raw_corner}' is not recognized. Expected one of: front_left, bottom_left, rear_left, top_left, front_right, bottom_right, rear_right, top_right."
                ),
                Some(setup.span),
                Some(setup.title.as_str()),
                None,
                Some("Example: `datum { work_offset: \"G54\", corner: front_left, z_zero: stock_top }`."),
            );
        }
    }

    // Validate `x_zero` / `y_zero` identifiers
    if !located {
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
            if is_mill3 {
                let valid_mill3 = if key == "x_zero" {
                    crate::datum_frame::parse_x_zero_mill3(&named).is_some()
                } else {
                    crate::datum_frame::parse_y_zero_mill3(&named).is_some()
                };
                if valid_mill3 {
                    continue;
                }
            }
            let off = if named.ends_with("_edge") {
                format!("{half:.1}mm off in {axis}")
            } else {
                "from the wrong origin".to_string()
            };
            let hint = if is_mill3 {
                "Use `x_zero: stock_left | stock_right | part_left | part_right | stock_center`, `y_zero: stock_front | stock_rear | part_front | part_rear | stock_center`, or `corner: front_left | rear_left | front_right | rear_right`."
            } else {
                "Write the coordinates from the stock's centre with x_zero: stock_center / y_zero: stock_center, or set X0 Y0 on a feature with datum_pickup or locate_datum."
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
                Some(hint),
            );
        }
    }

    if !is_mill3 {
        return;
    }

    let frame = crate::datum_frame::resolve_mill3_xy_datum(prog, setup);
    let side_allowances = crate::datum_frame::setup_stock_side_allowances(prog, setup);

    // Reject unresolved `part_left`/`part_right`/`part_front`/`part_rear` datum edges
    // instead of silently falling back to raw stock bounds (Issue #57).
    if !invalid_part_ref {
        for unres in crate::datum_frame::unresolved_part_datum_edges(prog, setup) {
            let raw_alt = match unres.edge {
                "part_left" => "stock_left",
                "part_right" => "stock_right",
                "part_front" => "stock_front",
                "part_rear" => "stock_rear",
                _ => "stock_center",
            };
            let hint = format!(
                "Machine the {} face in an earlier setup (full-face `face_mill` or `profile_outside`), \
                 declare `pre_machined: [...]` on `stock` (or `datum`) if that face was already machined in an earlier separate program, \
                 specify `part_ref: <contour>` for single-setup finished-wall datum referencing, \
                 or use `{}: {}` / `{}: stock_center` if touching off raw stock.",
                unres.canonical_face, unres.field, raw_alt, unres.field
            );
            report.add_error(
                "CNC-M15",
                "unresolved_part_datum_edge",
                format!(
                    "Datum {}: {} cannot be resolved because no prior setup machined the corresponding canonical {} face. \
                     ClearNC will not silently fall back to raw stock bounds.",
                    unres.field, unres.edge, unres.canonical_face
                ),
                Some(setup.span),
                Some(setup.title.as_str()),
                None,
                Some(hint.as_str()),
            );
        }
    }

    // Rough Visual Setup Mode: verify stock allowance on all 4 sides exceeds `visual_margin + 2.0mm`.
    if frame.is_rough_visual() {
        let required = frame.visual_margin_mm + crate::datum_frame::ROUGH_VISUAL_EXTRA_ALLOWANCE_MM;
        if let Some(alws) = side_allowances {
            let side_names = ["left (-X)", "right (+X)", "front (-Y)", "rear (+Y)"];
            let mut tight: Vec<String> = Vec::new();
            let mut min_alw = f64::INFINITY;
            for (name, alw) in side_names.iter().zip(alws.iter()) {
                if *alw < min_alw {
                    min_alw = *alw;
                }
                if *alw < required - 1e-6 {
                    tight.push(format!("{name}={alw:.2}mm"));
                }
            }
            if !tight.is_empty() {
                report.add_error(
                    "CNC-M15",
                    "rough_visual_insufficient_stock",
                    format!(
                        "Rough visual pickup (visual_margin={:.1}mm) requires >={:.1}mm raw stock allowance on all 4 sides \
                         (visual_margin + {:.1}mm), but stock is too tight ({}; min={:.2}mm).",
                        frame.visual_margin_mm,
                        required,
                        crate::datum_frame::ROUGH_VISUAL_EXTRA_ALLOWANCE_MM,
                        tight.join(", "),
                        min_alw
                    ),
                    Some(setup.span),
                    Some(setup.title.as_str()),
                    None,
                    Some("Increase raw stock XY size, reduce `visual_margin`, or switch to edge-finder/probe pickup."),
                );
                return;
            }
        }
    }

    // Advisory WARNING (not error) when raw-stock corner zero is chosen on tight stock (< 3.0mm allowance)
    // without finished-wall datum transfer (`xy_from_datum` / `locate_datum`).
    if frame.uses_raw_stock_edge() && !located && !frame.is_rough_visual() {
        if let Some(alws) = side_allowances {
            let side_names = ["left (-X)", "right (+X)", "front (-Y)", "rear (+Y)"];
            let mut tight: Vec<String> = Vec::new();
            for (name, alw) in side_names.iter().zip(alws.iter()) {
                if *alw < crate::datum_frame::RAW_CORNER_WARN_ALLOWANCE_MM - 1e-6 {
                    tight.push(format!("{name}={alw:.2}mm"));
                }
            }
            if !tight.is_empty() {
                report.add_warning(
                    "CNC-M15",
                    "raw_corner_tight_stock_allowance",
                    format!(
                        "Raw-stock corner datum ({}) has <{:.1}mm stock allowance ({}). \
                         Saw-cut variation on raw billet edges may prevent clean cleanup on the opposite wall.",
                        frame.corner_description(),
                        crate::datum_frame::RAW_CORNER_WARN_ALLOWANCE_MM,
                        tight.join(", ")
                    ),
                    Some(setup.span),
                    Some(setup.title.as_str()),
                    None,
                    Some("Consider `x_zero: stock_center, y_zero: stock_center` for tight billets, or increase raw stock allowance to >=3.0mm per side."),
                );
            }
        }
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
    // polygon, polyline, slot and start/line/arc contours
    let poly = crate::geom2d::contour_to_polygon(cont)?;
    let pts: Vec<(f64, f64)> = poly.iter().map(|&(x, y)| tr.apply_xy(x, y)).collect();
    if pts.is_empty() {
        return None;
    }
    let x_min = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let x_max = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
    let y_min = pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
    let y_max = pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
    Some((x_min, x_max, y_min, y_max))
}

fn flip_bbox(b: &SetupPocketBBox, flip: &str) -> (f64, f64, f64, f64) {
    let corners = [
        crate::motion::transform_xy_for_flip(b.x_min, b.y_min, flip),
        crate::motion::transform_xy_for_flip(b.x_max, b.y_min, flip),
        crate::motion::transform_xy_for_flip(b.x_min, b.y_max, flip),
        crate::motion::transform_xy_for_flip(b.x_max, b.y_max, flip),
    ];
    let x0 = corners.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let x1 = corners.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
    let y0 = corners.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
    let y1 = corners.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
    (x0, x1, y0, y1)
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
        "spot_drill" | "center_drill" | "drill" | "countersink" | "ream" | "bore" | "circle_mill" | "tap"
    );

    if op.kind == "face_mill" {
        let from_z = q_val(op.fields.get("from_z"), &[Dimension::Length]).unwrap_or(0.0) + op.transform.dz;
        let to_z = q_val(op.fields.get("to_z"), &[Dimension::Length]).unwrap_or(0.0) + op.transform.dz;
        let cut_depth = (from_z - to_z).max(0.0);
        let immersion = (0.0 - to_z).max(cut_depth);
        return (cut_depth, from_z, to_z, immersion);
    }
    if op.kind == "engrave" {
        let z_face = q_val(op.fields.get("z_face"), &[Dimension::Length])
            .or(z_top)
            .unwrap_or(0.0)
            + op.transform.dz;
        let d = depth_f.unwrap_or(0.25).max(0.0);
        let z_b = z_face - d;
        return (d, z_face, z_b, (0.0 - z_b).max(d));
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

// ============================================================================
// Stepped-cavity cleared-stock surface model for CNC-M05 / CNC-M12 (Issue #56)
// ============================================================================

#[derive(Clone)]
enum StockFootprint2D {
    Rect { x_min: f64, x_max: f64, y_min: f64, y_max: f64 },
    Circle { radius: f64 },
    Polygon { poly: Vec<(f64, f64)>, bbox: (f64, f64, f64, f64) },
    Unbounded,
}

impl StockFootprint2D {
    fn from_program(prog: &ExpandedProgram, stock_dims: Option<(f64, f64, f64)>) -> Self {
        let stock = &prog.stock;
        if let Some((sx, sy, _)) = stock_dims {
            if sx > 1e-4 && sy > 1e-4 {
                return Self::Rect {
                    x_min: -sx * 0.5,
                    x_max: sx * 0.5,
                    y_min: -sy * 0.5,
                    y_max: sy * 0.5,
                };
            }
        }
        let form = stock.get("form").and_then(EvalVal::as_str).unwrap_or("");
        match form {
            "round_bar" | "round_blank" | "plate_blank" | "disc" | "flange_blank" | "cylinder" | "tube" => {
                if let Some(d) = q_val(stock.get("dia"), &[Dimension::Length, Dimension::Diameter])
                    .or_else(|| q_val(stock.get("od"), &[Dimension::Length, Dimension::Diameter]))
                {
                    if d > 1e-4 {
                        return Self::Circle { radius: d * 0.5 };
                    }
                }
            }
            "polygon" => {
                let raw_pts = stock.get("points").or_else(|| stock.get("vertices"));
                let verts = parse_eval_vertices(raw_pts, stock.get("bulges"));
                let mut pts = if verts.len() >= 3 {
                    tessellate_loop(&verts, DEFAULT_ARC_SEGS)
                } else if let Some(cname) = stock.get("contour").and_then(EvalVal::as_str) {
                    prog.contours
                        .get(cname)
                        .and_then(crate::geom2d::contour_to_polygon)
                        .unwrap_or_default()
                } else {
                    Vec::new()
                };
                if pts.len() >= 3 {
                    if polygon_signed_area(&pts) < 0.0 {
                        pts.reverse();
                    }
                    if let Some(bbox) = polygon_bounds(&pts) {
                        return Self::Polygon { poly: pts, bbox };
                    }
                }
            }
            _ => {}
        }
        Self::Unbounded
    }

    fn contains(&self, x: f64, y: f64) -> bool {
        match self {
            Self::Rect { x_min, x_max, y_min, y_max } => {
                x >= x_min - 1e-6 && x <= x_max + 1e-6 && y >= y_min - 1e-6 && y <= y_max + 1e-6
            }
            Self::Circle { radius } => x * x + y * y <= (radius + 1e-6) * (radius + 1e-6),
            Self::Polygon { poly, bbox } => {
                x >= bbox.0 - 1e-6
                    && x <= bbox.1 + 1e-6
                    && y >= bbox.2 - 1e-6
                    && y <= bbox.3 + 1e-6
                    && (point_in_polygon(x, y, poly)
                        || point_to_polygon_signed_dist(x, y, poly) <= 1e-5)
            }
            Self::Unbounded => true,
        }
    }

    fn disk_intersects(&self, cx: f64, cy: f64, radius: f64) -> bool {
        match self {
            Self::Rect { x_min, x_max, y_min, y_max } => {
                let qx = cx.clamp(*x_min, *x_max);
                let qy = cy.clamp(*y_min, *y_max);
                (cx - qx).hypot(cy - qy) <= radius + 1e-4
            }
            Self::Circle { radius: sr } => cx.hypot(cy) <= sr + radius + 1e-4,
            Self::Polygon { poly, bbox } => {
                if cx + radius < bbox.0 - 1e-4
                    || cx - radius > bbox.1 + 1e-4
                    || cy + radius < bbox.2 - 1e-4
                    || cy - radius > bbox.3 + 1e-4
                {
                    return false;
                }
                point_to_polygon_signed_dist(cx, cy, poly) <= radius + 1e-4
            }
            Self::Unbounded => true,
        }
    }

    fn stock_box_2d(&self) -> Option<crate::adaptive_mill::StockBox2D> {
        match self {
            Self::Rect { x_min, x_max, y_min, y_max } => Some(crate::adaptive_mill::StockBox2D {
                x_min: *x_min,
                x_max: *x_max,
                y_min: *y_min,
                y_max: *y_max,
            }),
            _ => None,
        }
    }
}

#[derive(Clone)]
enum ClearedShape2D {
    Global,
    Polygon {
        poly: Vec<(f64, f64)>,
        bbox: (f64, f64, f64, f64),
        leave_wall: f64,
        islands: Vec<(Vec<(f64, f64)>, (f64, f64, f64, f64))>,
    },
    Circle {
        cx: f64,
        cy: f64,
        r: f64,
    },
    OutsidePolygon {
        poly: Vec<(f64, f64)>,
        bbox: (f64, f64, f64, f64),
        leave_wall: f64,
        radial_width: f64,
        sides_mask: [bool; 4],
    },
    InsideBand {
        poly: Vec<(f64, f64)>,
        bbox: (f64, f64, f64, f64),
        leave_wall: f64,
        band_width: f64,
    },
}

impl ClearedShape2D {
    fn contains_xy(&self, x: f64, y: f64) -> bool {
        match self {
            Self::Global => true,
            Self::Circle { cx, cy, r } => (x - cx).hypot(y - cy) <= r + 1e-4,
            Self::Polygon { poly, bbox, leave_wall, islands } => {
                if x < bbox.0 - 1e-4
                    || x > bbox.1 + 1e-4
                    || y < bbox.2 - 1e-4
                    || y > bbox.3 + 1e-4
                {
                    return false;
                }
                if *leave_wall > 1e-5 {
                    if point_to_polygon_signed_dist(x, y, poly) > -(*leave_wall) + 1e-4 {
                        return false;
                    }
                } else if !point_in_polygon(x, y, poly)
                    && point_to_polygon_signed_dist(x, y, poly) > 1e-4
                {
                    return false;
                }
                for (ipoly, ibbox) in islands {
                    if x >= ibbox.0 - leave_wall - 1e-4
                        && x <= ibbox.1 + leave_wall + 1e-4
                        && y >= ibbox.2 - leave_wall - 1e-4
                        && y <= ibbox.3 + leave_wall + 1e-4
                        && point_to_polygon_signed_dist(x, y, ipoly) < *leave_wall - 1e-4
                    {
                        return false;
                    }
                }
                true
            }
            Self::OutsidePolygon { poly, bbox, leave_wall, radial_width, sides_mask } => {
                let sd = point_to_polygon_signed_dist(x, y, poly);
                if sd < *leave_wall - 1e-4 || sd > *leave_wall + *radial_width + 1e-4 {
                    return false;
                }
                if sides_mask.iter().all(|&b| b) {
                    return true;
                }
                let on_front = y < bbox.2 - 1e-4;
                let on_left = x < bbox.0 - 1e-4;
                let on_rear = y > bbox.3 + 1e-4;
                let on_right = x > bbox.1 + 1e-4;
                (on_front && sides_mask[0])
                    || (on_left && sides_mask[1])
                    || (on_rear && sides_mask[2])
                    || (on_right && sides_mask[3])
            }
            Self::InsideBand { poly, bbox, leave_wall, band_width } => {
                if x < bbox.0 - 1e-4
                    || x > bbox.1 + 1e-4
                    || y < bbox.2 - 1e-4
                    || y > bbox.3 + 1e-4
                {
                    return false;
                }
                let sd = point_to_polygon_signed_dist(x, y, poly);
                sd <= -(*leave_wall) + 1e-4 && sd >= -(*leave_wall + *band_width) - 1e-4
            }
        }
    }
}

#[derive(Clone)]
struct ClearedUpperRegion {
    z_top: f64,
    z_floor: f64,
    shape: ClearedShape2D,
}

fn closest_point_on_segment(px: f64, py: f64, a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    let vx = b.0 - a.0;
    let vy = b.1 - a.1;
    let len2 = vx * vx + vy * vy;
    if len2 < 1e-12 {
        return a;
    }
    let t = (((px - a.0) * vx + (py - a.1) * vy) / len2).clamp(0.0, 1.0);
    (a.0 + t * vx, a.1 + t * vy)
}

fn contour_world_polygon_ccw(
    cont: &EvaluatedContour,
    tr: &crate::expander::Transform2D,
) -> Option<Vec<(f64, f64)>> {
    let raw = contour_to_polygon(cont)?;
    let mut pts: Vec<(f64, f64)> = raw.into_iter().map(|(x, y)| tr.apply_xy(x, y)).collect();
    if pts.len() > 2 {
        if let (Some(&first), Some(&last)) = (pts.first(), pts.last()) {
            if (first.0 - last.0).hypot(first.1 - last.1) < 1e-6 {
                pts.pop();
            }
        }
    }
    if pts.len() < 3 {
        return None;
    }
    if polygon_signed_area(&pts) < 0.0 {
        pts.reverse();
    }
    Some(pts)
}

fn extrude_open_edges_polygon(
    world_poly: &[(f64, f64)],
    stock: crate::adaptive_mill::StockBox2D,
    open: crate::adaptive_mill::OpenEdges,
    ext: f64,
) -> Vec<(f64, f64)> {
    let n = world_poly.len();
    if n < 3 || !open.any() {
        return world_poly.to_vec();
    }
    #[derive(Clone, Copy, PartialEq, Eq)]
    enum OpenFace {
        None,
        NegX,
        PosX,
        NegY,
        PosY,
    }
    const OPEN_TOL: f64 = 0.55;
    let (pbx0, pbx1, pby0, pby1) = polygon_bounds(world_poly)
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
        let face = if open.neg_x && a.0 <= ref_x_min + OPEN_TOL && b.0 <= ref_x_min + OPEN_TOL {
            OpenFace::NegX
        } else if open.pos_x && a.0 >= ref_x_max - OPEN_TOL && b.0 >= ref_x_max - OPEN_TOL {
            OpenFace::PosX
        } else if open.neg_y && a.1 <= ref_y_min + OPEN_TOL && b.1 <= ref_y_min + OPEN_TOL {
            OpenFace::NegY
        } else if open.pos_y && a.1 >= ref_y_max - OPEN_TOL && b.1 >= ref_y_max - OPEN_TOL {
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
        return world_poly.to_vec();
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
            (OpenFace::None, OpenFace::None) => push_dedup(v),
            (OpenFace::None, f) => {
                push_dedup(v);
                push_dedup(project_face(v, f));
            }
            (f, OpenFace::None) => {
                push_dedup(project_face(v, f));
                push_dedup(v);
            }
            (f1, f2) if f1 == f2 => push_dedup(project_face(v, f1)),
            (f1, f2) => {
                let is_opposite = matches!(
                    (f1, f2),
                    (OpenFace::NegX, OpenFace::PosX)
                        | (OpenFace::PosX, OpenFace::NegX)
                        | (OpenFace::NegY, OpenFace::PosY)
                        | (OpenFace::PosY, OpenFace::NegY)
                );
                if is_opposite {
                    push_dedup(project_face(v, f1));
                    push_dedup(project_face(v, f2));
                } else {
                    let p1 = project_face(v, f1);
                    push_dedup(project_face(p1, f2));
                }
            }
        }
    }
    if ext_poly.len() > 2 {
        if let (Some(&first), Some(&last)) = (ext_poly.first(), ext_poly.last()) {
            if (first.0 - last.0).hypot(first.1 - last.1) < 1e-6 {
                ext_poly.pop();
            }
        }
    }
    if ext_poly.len() >= 3 {
        if polygon_signed_area(&ext_poly) < 0.0 {
            ext_poly.reverse();
        }
        ext_poly
    } else {
        world_poly.to_vec()
    }
}

fn parse_profile_sides_mask(op: &ExpandedOp) -> (bool, [bool; 4]) {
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
            let mut ok = !items.is_empty();
            for it in items {
                match it.as_str() {
                    Some("all") => mask = [true; 4],
                    Some("x_ends") => {
                        mask[1] = true;
                        mask[3] = true;
                    }
                    Some("y_ends") => {
                        mask[0] = true;
                        mask[2] = true;
                    }
                    Some("front") => mask[0] = true,
                    Some("left") => mask[1] = true,
                    Some("rear") => mask[2] = true,
                    Some("right") => mask[3] = true,
                    _ => ok = false,
                }
            }
            if ok {
                (mask.iter().all(|&b| b), mask)
            } else {
                (true, [true; 4])
            }
        }
        _ => (true, [true; 4]),
    }
}

struct ClearedStockSurface {
    footprint: StockFootprint2D,
    regions: Vec<ClearedUpperRegion>,
    min_cleared_z: f64,
}

impl ClearedStockSurface {
    fn new(prog: &ExpandedProgram, stock_dims: Option<(f64, f64, f64)>) -> Self {
        Self {
            footprint: StockFootprint2D::from_program(prog, stock_dims),
            regions: Vec::new(),
            min_cleared_z: 0.0,
        }
    }

    fn has_cleared_below_zero(&self) -> bool {
        self.min_cleared_z < -1e-4 && !self.regions.is_empty()
    }

    fn push_region(&mut self, z_top: f64, z_floor: f64, shape: ClearedShape2D) {
        if z_floor < -1e-4 && z_floor < z_top - 1e-6 {
            self.min_cleared_z = self.min_cleared_z.min(z_floor);
            self.regions.push(ClearedUpperRegion { z_top, z_floor, shape });
        }
    }

    fn stock_z_at(&self, x: f64, y: f64) -> Option<f64> {
        if !self.footprint.contains(x, y) {
            return None;
        }
        let mut z = 0.0_f64;
        for reg in &self.regions {
            if reg.z_floor < z - 1e-6 && reg.z_top >= z - 0.05 && reg.shape.contains_xy(x, y) {
                z = z.min(reg.z_floor);
            }
        }
        Some(z)
    }

    /// Maximum remaining top-of-stock Z anywhere inside disk `D(cx, cy, radius)`.
    /// Returns `None` if the entire disk lies outside the stock footprint (open air).
    /// `clear_z_hint` enables an exact O(1) short-circuit when a single cleared region
    /// strictly contains the entire disk and already sits at or below `clear_z_hint`.
    fn max_stock_z_in_disk(
        &self,
        cx: f64,
        cy: f64,
        radius: f64,
        clear_z_hint: f64,
    ) -> Option<f64> {
        if !self.footprint.disk_intersects(cx, cy, radius) {
            return None;
        }
        if !self.has_cleared_below_zero() {
            return Some(0.0);
        }

        // Fast exact proof: a single top-down region strictly contains the entire disk
        // and already clears down to <= clear_z_hint.
        for reg in &self.regions {
            if reg.z_top >= -0.05 && reg.z_floor <= clear_z_hint + 1e-6 {
                match &reg.shape {
                    ClearedShape2D::Global => return Some(reg.z_floor),
                    ClearedShape2D::Circle { cx: rcx, cy: rcy, r } => {
                        if (cx - rcx).hypot(cy - rcy) + radius <= r - 1e-4 {
                            return Some(reg.z_floor);
                        }
                    }
                    ClearedShape2D::Polygon { poly, bbox, leave_wall, islands } => {
                        if islands.is_empty()
                            && cx - radius >= bbox.0
                            && cx + radius <= bbox.1
                            && cy - radius >= bbox.2
                            && cy + radius <= bbox.3
                            && point_to_polygon_signed_dist(cx, cy, poly)
                                <= -(radius + leave_wall + 1e-4)
                        {
                            return Some(reg.z_floor);
                        }
                    }
                    _ => {}
                }
            }
        }

        let mut max_z: Option<f64> = None;
        let probe = |max_z: &mut Option<f64>, px: f64, py: f64| {
            if (px - cx).hypot(py - cy) <= radius + 1e-4 {
                if let Some(z) = self.stock_z_at(px, py) {
                    *max_z = Some(max_z.map_or(z, |m| m.max(z)));
                }
            }
        };

        probe(&mut max_z, cx, cy);
        if max_z.is_some_and(|m| m >= -1e-6) {
            return max_z;
        }

        // Exact boundary-critical probes for every cleared region & island polygon/circle
        // so thin walls, sharp corners, or narrow islands inside the disk can never be missed.
        let probe_poly = |max_z: &mut Option<f64>, poly: &[(f64, f64)], margin: f64| {
            let n = poly.len();
            if n < 3 {
                return;
            }
            for i in 0..n {
                let a = poly[i];
                let b = poly[(i + 1) % n];
                let q = closest_point_on_segment(cx, cy, a, b);
                let d = (q.0 - cx).hypot(q.1 - cy);
                if d <= radius + margin + 1e-3 {
                    let ex = b.0 - a.0;
                    let ey = b.1 - a.1;
                    let elen = ex.hypot(ey);
                    let (nx, ny) = if elen > 1e-9 {
                        (ey / elen, -ex / elen)
                    } else {
                        (1.0, 0.0)
                    };
                    let (ux, uy) = if d > 1e-6 {
                        ((q.0 - cx) / d, (q.1 - cy) / d)
                    } else {
                        (nx, ny)
                    };
                    if d <= radius + 1e-4 {
                        probe(max_z, q.0, q.1);
                        probe(max_z, q.0 + nx * 0.05, q.1 + ny * 0.05);
                        probe(max_z, q.0 - nx * 0.05, q.1 - ny * 0.05);
                        if d < radius - 0.05 {
                            probe(max_z, q.0 + ux * 0.05, q.1 + uy * 0.05);
                        }
                    }
                    if margin > 1e-4 {
                        for &sign in &[-1.0_f64, 1.0_f64] {
                            let sx = q.0 + sign * nx * (margin - 0.05).max(0.0);
                            let sy = q.1 + sign * ny * (margin - 0.05).max(0.0);
                            probe(max_z, sx, sy);
                            let sx2 = q.0 + sign * nx * (margin + 0.05);
                            let sy2 = q.1 + sign * ny * (margin + 0.05);
                            probe(max_z, sx2, sy2);
                        }
                    }
                }
                let dv = (a.0 - cx).hypot(a.1 - cy);
                if dv <= radius + 1e-3 {
                    probe(max_z, a.0, a.1);
                    probe(max_z, a.0 + 0.05, a.1);
                    probe(max_z, a.0 - 0.05, a.1);
                    probe(max_z, a.0, a.1 + 0.05);
                    probe(max_z, a.0, a.1 - 0.05);
                }
            }
        };

        for reg in &self.regions {
            match &reg.shape {
                ClearedShape2D::Polygon { poly, leave_wall, islands, .. } => {
                    probe_poly(&mut max_z, poly, *leave_wall);
                    for (ipoly, ibbox) in islands {
                        probe_poly(&mut max_z, ipoly, *leave_wall);
                        let icx = 0.5 * (ibbox.0 + ibbox.1);
                        let icy = 0.5 * (ibbox.2 + ibbox.3);
                        probe(&mut max_z, icx, icy);
                    }
                }
                ClearedShape2D::OutsidePolygon { poly, leave_wall, .. }
                | ClearedShape2D::InsideBand { poly, leave_wall, .. } => {
                    probe_poly(&mut max_z, poly, *leave_wall);
                }
                ClearedShape2D::Circle { cx: rcx, cy: rcy, r } => {
                    let dx = cx - rcx;
                    let dy = cy - rcy;
                    let dist = dx.hypot(dy);
                    let (ux, uy) = if dist > 1e-6 {
                        (dx / dist, dy / dist)
                    } else {
                        (1.0, 0.0)
                    };
                    probe(&mut max_z, rcx + ux * (r + 0.05), rcy + uy * (r + 0.05));
                    probe(&mut max_z, cx + ux * radius, cy + uy * radius);
                }
                ClearedShape2D::Global => {}
            }
            if max_z.is_some_and(|m| m >= -1e-6) {
                return max_z;
            }
        }

        // Concentric disk rings (outer rim first so wall clashes short-circuit immediately).
        for &(frac, n_ang) in &[(0.999_f64, 48usize), (0.75, 32), (0.50, 24), (0.25, 16)] {
            let rr = radius * frac;
            for k in 0..n_ang {
                let ang = std::f64::consts::TAU * (k as f64) / (n_ang as f64);
                probe(&mut max_z, cx + rr * ang.cos(), cy + rr * ang.sin());
                if max_z.is_some_and(|m| m >= -1e-6) {
                    return max_z;
                }
            }
        }

        max_z
    }

    /// Radial penetration (mm) of a holder cylinder of radius `stage_r` centered at `(cx, cy)`
    /// into stock standing above `z_stage`.
    fn radial_penetration_above_z(
        &self,
        cx: f64,
        cy: f64,
        stage_r: f64,
        z_stage: f64,
    ) -> f64 {
        if self.stock_z_at(cx, cy).is_some_and(|z| z > z_stage + 1e-4) {
            return stage_r;
        }
        let mut lo = 0.0_f64;
        let mut hi = stage_r;
        for _ in 0..10 {
            let mid = 0.5 * (lo + hi);
            if self
                .max_stock_z_in_disk(cx, cy, mid, z_stage)
                .is_some_and(|z| z > z_stage + 1e-4)
            {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        (stage_r - lo).max(0.01)
    }

    /// Record material removed by `op` AFTER `op` itself has been validated.
    fn record_op(
        &mut self,
        op: &ExpandedOp,
        prog: &ExpandedProgram,
        tool: &HashMap<String, EvalVal>,
        eff_z_top: f64,
        eff_z_bot: f64,
    ) {
        if eff_z_bot >= -1e-4 || eff_z_bot >= eff_z_top - 1e-6 {
            return;
        }
        let tool_dia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter])
            .unwrap_or(0.0)
            .max(0.0);
        let leave_wall = q_val(op.fields.get("leave_wall"), &[Dimension::Length])
            .or_else(|| q_val(op.fields.get("leave_stock"), &[Dimension::Length]))
            .unwrap_or(0.0)
            .max(0.0);
        let leave_floor = q_val(op.fields.get("leave_floor"), &[Dimension::Length])
            .or_else(|| q_val(op.fields.get("leave_stock"), &[Dimension::Length]))
            .unwrap_or(0.0)
            .max(0.0);
        let z_floor = eff_z_bot + leave_floor;
        if z_floor >= -1e-4 || z_floor >= eff_z_top - 1e-6 {
            return;
        }
        let stock_box_opt = self.footprint.stock_box_2d();

        match op.kind.as_str() {
            "face_mill" => {
                let cname_opt = op
                    .fields
                    .get("boundary")
                    .or_else(|| op.fields.get("contour"))
                    .and_then(EvalVal::as_str);
                if let Some(cont) = cname_opt.and_then(|cn| prog.contours.get(cn)) {
                    if let Some(mut poly) = contour_world_polygon_ccw(cont, &op.transform) {
                        if let Some(sb) = stock_box_opt {
                            let open = crate::adaptive_mill::resolve_open_pocket_edges(
                                op, cont, &op.transform, sb, tool_dia, 0.0,
                            );
                            if open.any() {
                                poly = extrude_open_edges_polygon(&poly, sb, open, 10.0);
                            }
                        }
                        if let Some(bbox) = polygon_bounds(&poly) {
                            self.push_region(
                                eff_z_top,
                                z_floor,
                                ClearedShape2D::Polygon {
                                    poly,
                                    bbox,
                                    leave_wall: 0.0,
                                    islands: Vec::new(),
                                },
                            );
                        }
                    }
                } else {
                    self.push_region(eff_z_top, z_floor, ClearedShape2D::Global);
                }
            }
            "pocket" | "rest_pocket" | "level_rough" => {
                let cname = op
                    .fields
                    .get("boundary")
                    .or_else(|| op.fields.get("contour"))
                    .and_then(EvalVal::as_str)
                    .unwrap_or("");
                let Some(cont) = prog.contours.get(cname) else {
                    return;
                };
                let mut islands: Vec<(Vec<(f64, f64)>, (f64, f64, f64, f64))> = Vec::new();
                if let Some(EvalVal::List(isls)) = op.fields.get("islands") {
                    for iv in isls {
                        if let Some(iname) = iv.as_str() {
                            if let Some(icont) = prog.contours.get(iname) {
                                if let Some(ipoly) = contour_world_polygon_ccw(icont, &op.transform)
                                {
                                    if let Some(ibbox) = polygon_bounds(&ipoly) {
                                        islands.push((ipoly, ibbox));
                                    }
                                }
                            }
                        }
                    }
                }
                if islands.is_empty()
                    && cont.items.len() == 1
                    && cont.items[0].kind == "circle"
                {
                    let it = &cont.items[0];
                    let (cx, cy) = match it.fields.get("center") {
                        Some(EvalVal::Tuple(t)) if t.len() == 2 => (
                            t[0].as_qty().map(|q| q.value).unwrap_or(0.0),
                            t[1].as_qty().map(|q| q.value).unwrap_or(0.0),
                        ),
                        _ => (0.0, 0.0),
                    };
                    if let Some(dia) = it.fields.get("dia").and_then(EvalVal::as_qty).map(|q| q.value)
                    {
                        let (wcx, wcy) = op.transform.apply_xy(cx, cy);
                        let r = (dia * 0.5 - leave_wall).max(0.0);
                        if r > 1e-4 {
                            self.push_region(
                                eff_z_top,
                                z_floor,
                                ClearedShape2D::Circle { cx: wcx, cy: wcy, r },
                            );
                        }
                        return;
                    }
                }
                if let Some(mut poly) = contour_world_polygon_ccw(cont, &op.transform) {
                    if op.kind == "pocket" {
                        if let Some(sb) = stock_box_opt {
                            let open = crate::adaptive_mill::resolve_open_pocket_edges(
                                op, cont, &op.transform, sb, tool_dia, leave_wall,
                            );
                            if open.any() {
                                poly = extrude_open_edges_polygon(
                                    &poly,
                                    sb,
                                    open,
                                    (leave_wall + 10.0).max(12.0),
                                );
                            }
                        }
                    }
                    if let Some(bbox) = polygon_bounds(&poly) {
                        self.push_region(
                            eff_z_top,
                            z_floor,
                            ClearedShape2D::Polygon {
                                poly,
                                bbox,
                                leave_wall,
                                islands,
                            },
                        );
                    }
                }
            }
            "profile_outside" => {
                let cname = op
                    .fields
                    .get("contour")
                    .or_else(|| op.fields.get("path"))
                    .and_then(EvalVal::as_str)
                    .unwrap_or("");
                if let Some(cont) = prog.contours.get(cname) {
                    if let Some(poly) = contour_world_polygon_ccw(cont, &op.transform) {
                        if let Some(bbox) = polygon_bounds(&poly) {
                            let radial_stock =
                                q_val(op.fields.get("radial_stock"), &[Dimension::Length])
                                    .unwrap_or(0.0)
                                    .max(0.0);
                            let radial_width = (radial_stock - leave_wall).max(tool_dia);
                            let (_, sides_mask) = parse_profile_sides_mask(op);
                            if radial_width > 1e-4 {
                                self.push_region(
                                    eff_z_top,
                                    z_floor,
                                    ClearedShape2D::OutsidePolygon {
                                        poly,
                                        bbox,
                                        leave_wall,
                                        radial_width,
                                        sides_mask,
                                    },
                                );
                            }
                        }
                    }
                }
            }
            "profile_inside" => {
                let cname = op
                    .fields
                    .get("contour")
                    .or_else(|| op.fields.get("path"))
                    .and_then(EvalVal::as_str)
                    .unwrap_or("");
                if let Some(cont) = prog.contours.get(cname) {
                    if let Some(poly) = contour_world_polygon_ccw(cont, &op.transform) {
                        if let Some(bbox) = polygon_bounds(&poly) {
                            let band_width = tool_dia.max(0.5);
                            self.push_region(
                                eff_z_top,
                                z_floor,
                                ClearedShape2D::InsideBand {
                                    poly,
                                    bbox,
                                    leave_wall,
                                    band_width,
                                },
                            );
                        }
                    }
                }
            }
            "slot" => {
                let cname_opt = op
                    .fields
                    .get("path")
                    .or_else(|| op.fields.get("contour"))
                    .or_else(|| op.fields.get("boundary"))
                    .and_then(EvalVal::as_str);
                if let Some(cont) = cname_opt.and_then(|cn| prog.contours.get(cn)) {
                    if let Some(poly) = contour_world_polygon_ccw(cont, &op.transform) {
                        if let Some(bbox) = polygon_bounds(&poly) {
                            self.push_region(
                                eff_z_top,
                                z_floor,
                                ClearedShape2D::Polygon {
                                    poly,
                                    bbox,
                                    leave_wall,
                                    islands: Vec::new(),
                                },
                            );
                        }
                    }
                }
            }
            "circle_mill" | "bore" => {
                let dia = q_val(
                    op.fields.get("dia").or_else(|| op.fields.get("hole_dia")),
                    &[Dimension::Length, Dimension::Diameter],
                )
                .unwrap_or(tool_dia);
                let r = (dia * 0.5 - leave_wall).max(0.0);
                if r > 1e-4 {
                    for (cx, cy) in resolve_op_points(op, prog) {
                        self.push_region(
                            eff_z_top,
                            z_floor,
                            ClearedShape2D::Circle { cx, cy, r },
                        );
                    }
                }
            }
            _ => {}
        }
    }
}

fn reach_holder_radius_mm(
    tool: &HashMap<String, EvalVal>,
    tool_dia_opt: Option<f64>,
    reach: f64,
    holder_stages: &[turning_geom::SteppedHolderStage],
) -> f64 {
    let tool_r = tool_dia_opt.unwrap_or(0.0) * 0.5;
    let shank_r = q_val(tool.get("shank_dia"), &[Dimension::Length, Dimension::Diameter])
        .unwrap_or(0.0)
        * 0.5;
    let explicit_holder_r = q_val(tool.get("holder_dia"), &[Dimension::Length, Dimension::Diameter])
        .map(|d| d * 0.5);
    let max_stage_r = holder_stages
        .iter()
        .filter(|st| st.z_from_tip_mm <= reach + 1e-4)
        .map(|st| st.dia_mm * 0.5)
        .fold(0.0_f64, f64::max);

    if let Some(hr) = explicit_holder_r {
        hr.max(max_stage_r).max(shank_r).max(tool_r)
    } else if max_stage_r > 0.0 {
        max_stage_r.max(shank_r).max(tool_r)
    } else {
        // Conservative default collet/holder diameter when neither `holder_dia` nor `holder_stages`
        // is declared (matches 5-axis / simulation default `(dia * 2.8).clamp(32, 56)`).
        let td = tool_dia_opt.unwrap_or(12.0);
        let default_r = (td * 2.8).clamp(32.0, 56.0) * 0.5;
        default_r.max(shank_r).max(tool_r)
    }
}

fn push_dedup_xy(pts: &mut Vec<(f64, f64)>, p: (f64, f64), min_dist: f64) {
    if !pts
        .iter()
        .any(|&(qx, qy)| (p.0 - qx).hypot(p.1 - qy) < min_dist)
    {
        pts.push(p);
    }
}

fn collect_op_tool_centerline_points(
    op: &ExpandedOp,
    prog: &ExpandedProgram,
    tool_dia: f64,
    stock_box_opt: Option<crate::adaptive_mill::StockBox2D>,
) -> Option<Vec<(f64, f64)>> {
    let tool_r = tool_dia * 0.5;
    let leave_wall = q_val(op.fields.get("leave_wall"), &[Dimension::Length])
        .or_else(|| q_val(op.fields.get("leave_stock"), &[Dimension::Length]))
        .unwrap_or(0.0)
        .max(0.0);

    match op.kind.as_str() {
        "pocket" | "rest_pocket" | "profile_inside" | "level_rough" | "surface_finish" | "slot" => {
            let cname = match op.kind.as_str() {
                "slot" => op
                    .fields
                    .get("path")
                    .or_else(|| op.fields.get("contour"))
                    .or_else(|| op.fields.get("boundary"))
                    .and_then(EvalVal::as_str)
                    .unwrap_or(""),
                _ => op
                    .fields
                    .get("boundary")
                    .or_else(|| op.fields.get("contour"))
                    .and_then(EvalVal::as_str)
                    .unwrap_or(""),
            };
            let cont = prog.contours.get(cname)?;
            if cont.items.len() == 1 && cont.items[0].kind == "circle" {
                let it = &cont.items[0];
                let (cx, cy) = match it.fields.get("center") {
                    Some(EvalVal::Tuple(t)) if t.len() == 2 => (
                        t[0].as_qty().map(|q| q.value).unwrap_or(0.0),
                        t[1].as_qty().map(|q| q.value).unwrap_or(0.0),
                    ),
                    _ => (0.0, 0.0),
                };
                let dia = it.fields.get("dia").and_then(EvalVal::as_qty)?.value;
                let (wcx, wcy) = op.transform.apply_xy(cx, cy);
                let orbit_r = (dia * 0.5 - tool_r - leave_wall).max(0.0);
                let mut pts = vec![(wcx, wcy)];
                if orbit_r > 1e-3 {
                    for k in 0..16 {
                        let a = std::f64::consts::TAU * (k as f64) / 16.0;
                        pts.push((wcx + orbit_r * a.cos(), wcy + orbit_r * a.sin()));
                    }
                }
                return Some(pts);
            }

            let world_poly = contour_world_polygon_ccw(cont, &op.transform)?;
            let inset = (tool_r + leave_wall).max(0.0);
            let open_edges = if op.kind == "pocket" {
                stock_box_opt
                    .map(|sb| {
                        crate::adaptive_mill::resolve_open_pocket_edges(
                            op, cont, &op.transform, sb, tool_dia, leave_wall,
                        )
                    })
                    .unwrap_or_default()
            } else {
                crate::adaptive_mill::OpenEdges::default()
            };
            let check_poly = if let (true, Some(sb)) = (open_edges.any(), stock_box_opt) {
                extrude_open_edges_polygon(&world_poly, sb, open_edges, (inset + 6.0).max(10.0))
            } else {
                world_poly.clone()
            };

            let mut pts: Vec<(f64, f64)> = Vec::new();
            if !open_edges.any() && inset > 1e-4 {
                let inset_poly = crate::geom2d::offset_polygon(&world_poly, -inset);
                if inset_poly.len() >= 3 {
                    let m = inset_poly.len();
                    for i in 0..m {
                        let a = inset_poly[i];
                        let b = inset_poly[(i + 1) % m];
                        for p in [a, (0.5 * (a.0 + b.0), 0.5 * (a.1 + b.1))] {
                            if point_to_polygon_signed_dist(p.0, p.1, &check_poly) <= -(inset - 1e-3)
                            {
                                push_dedup_xy(&mut pts, p, 0.5);
                            }
                        }
                    }
                }
            }

            let n = world_poly.len();
            for i in 0..n {
                let a = world_poly[i];
                let b = world_poly[(i + 1) % n];
                let dx = b.0 - a.0;
                let dy = b.1 - a.1;
                let len = dx.hypot(dy);
                if len < 1e-6 {
                    continue;
                }
                // CCW polygon inward normal is (-dy/len, dx/len)
                let in_nx = -dy / len;
                let in_ny = dx / len;
                let samples = ((len / 6.0).ceil() as usize).clamp(2, 24);
                for s in 0..=samples {
                    let t = (s as f64) / (samples as f64);
                    let ex = a.0 + dx * t;
                    let ey = a.1 + dy * t;
                    let p = (ex + in_nx * inset, ey + in_ny * inset);
                    if point_to_polygon_signed_dist(p.0, p.1, &check_poly) <= -(inset - 1e-3) {
                        push_dedup_xy(&mut pts, p, 0.5);
                    }
                }
            }

            if pts.is_empty() {
                // Narrow slot or tight contour where inset >= half-span: sample medial/interior points
                let min_span = polygon_min_span(&world_poly).unwrap_or(0.0);
                let fallback_inset = (min_span * 0.45).min(inset);
                for i in 0..n {
                    let a = world_poly[i];
                    let b = world_poly[(i + 1) % n];
                    let dx = b.0 - a.0;
                    let dy = b.1 - a.1;
                    let len = dx.hypot(dy);
                    if len < 1e-6 {
                        continue;
                    }
                    let in_nx = -dy / len;
                    let in_ny = dx / len;
                    let mx = 0.5 * (a.0 + b.0) + in_nx * fallback_inset;
                    let my = 0.5 * (a.1 + b.1) + in_ny * fallback_inset;
                    if point_in_polygon(mx, my, &world_poly) {
                        push_dedup_xy(&mut pts, (mx, my), 0.5);
                    }
                }
                if let Some((x0, x1, y0, y1)) = polygon_bounds(&world_poly) {
                    let c = (0.5 * (x0 + x1), 0.5 * (y0 + y1));
                    if point_in_polygon(c.0, c.1, &world_poly) {
                        push_dedup_xy(&mut pts, c, 0.5);
                    }
                }
                if pts.is_empty() {
                    pts = world_poly;
                }
            }
            Some(pts)
        }
        "profile_outside" => {
            let cname = op
                .fields
                .get("contour")
                .or_else(|| op.fields.get("path"))
                .and_then(EvalVal::as_str)
                .unwrap_or("");
            let cont = prog.contours.get(cname)?;
            let world_poly = contour_world_polygon_ccw(cont, &op.transform)?;
            let outset = (tool_r + leave_wall).max(0.0);
            let radial_stock = q_val(op.fields.get("radial_stock"), &[Dimension::Length])
                .unwrap_or(0.0)
                .max(0.0);
            let (sides_is_all, sides_mask) = parse_profile_sides_mask(op);

            let mut pts: Vec<(f64, f64)> = Vec::new();
            let n = world_poly.len();
            for i in 0..n {
                let a = world_poly[i];
                let b = world_poly[(i + 1) % n];
                let dx = b.0 - a.0;
                let dy = b.1 - a.1;
                let len = dx.hypot(dy);
                if len < 1e-6 {
                    continue;
                }
                // CCW polygon outward normal is (dy/len, -dx/len)
                let out_nx = dy / len;
                let out_ny = -dx / len;
                if !sides_is_all {
                    let active = (out_ny < -0.3 && sides_mask[0])
                        || (out_nx < -0.3 && sides_mask[1])
                        || (out_ny > 0.3 && sides_mask[2])
                        || (out_nx > 0.3 && sides_mask[3]);
                    if !active {
                        continue;
                    }
                }
                let samples = ((len / 6.0).ceil() as usize).clamp(2, 24);
                for s in 0..=samples {
                    let t = (s as f64) / (samples as f64);
                    let ex = a.0 + dx * t;
                    let ey = a.1 + dy * t;
                    push_dedup_xy(&mut pts, (ex + out_nx * outset, ey + out_ny * outset), 0.5);
                    if radial_stock > 0.1 {
                        let outer_off = outset + radial_stock;
                        push_dedup_xy(
                            &mut pts,
                            (ex + out_nx * outer_off, ey + out_ny * outer_off),
                            0.5,
                        );
                    }
                }
            }
            if pts.is_empty() {
                None
            } else {
                Some(pts)
            }
        }
        "spot_drill" | "center_drill" | "drill" | "countersink" | "ream" | "bore"
        | "circle_mill" | "tap" | "thread_mill" => {
            let hole_pts = resolve_op_points(op, prog);
            if hole_pts.is_empty() {
                return None;
            }
            let orbit_r = if matches!(op.kind.as_str(), "circle_mill" | "bore" | "thread_mill") {
                q_val(
                    op.fields.get("dia").or_else(|| op.fields.get("hole_dia")),
                    &[Dimension::Length, Dimension::Diameter],
                )
                .map(|hd| (hd * 0.5 - tool_r - leave_wall).max(0.0))
                .unwrap_or(0.0)
            } else {
                0.0
            };
            if orbit_r > 1e-3 {
                let mut pts = Vec::with_capacity(hole_pts.len() * 13);
                for (hx, hy) in hole_pts {
                    pts.push((hx, hy));
                    for k in 0..12 {
                        let a = std::f64::consts::TAU * (k as f64) / 12.0;
                        pts.push((hx + orbit_r * a.cos(), hy + orbit_r * a.sin()));
                    }
                }
                Some(pts)
            } else {
                Some(hole_pts)
            }
        }
        "sampled_surface" | "raw_toolpath" => {
            let (min_z, _, raw_pts) = inspect_raw_moves(op)?;
            let mut pts: Vec<(f64, f64)> = Vec::new();
            for (mx, my, mz) in raw_pts {
                if mz <= min_z + 1.0 {
                    push_dedup_xy(&mut pts, (mx, my), 1.0);
                    if pts.len() >= 128 {
                        break;
                    }
                }
            }
            if pts.is_empty() {
                None
            } else {
                Some(pts)
            }
        }
        _ => None,
    }
}

fn validate_mill3(
    prog: &ExpandedProgram,
    machine: Option<&crate::machines::MachineProfile>,
    report: &mut ValidationReport,
) {
    let mut published_datums: HashMap<String, DatumFeatureInfo> = HashMap::new();
    let mut setup_pockets: HashMap<usize, Vec<SetupPocketBBox>> = HashMap::new();
    let mut setup_outers: HashMap<usize, SetupOuterSummary> = HashMap::new();
    let stock_dims = stock_xyz_opt(&prog.stock);
    let setup_orientations = crate::motion::resolve_setup_orientations(&prog.setups);
    let setup_axes: HashMap<usize, &'static str> = setup_orientations
        .iter()
        .map(|o| (o.setup_index, o.declared_axis))
        .collect();

    for (setup_pos, setup) in prog.setups.iter().enumerate() {
        let s_title = setup.title.as_str();
        let resolved_ori = setup_orientations.get(setup_pos);
        // Billet size as this setup sees it: a side setup's Z height is a side of the Op 1 block.
        let stock_dims = stock_dims.map(|d| {
            crate::motion::setup_local_extents(
                resolved_ori.map_or(crate::motion::MAT3I_IDENTITY, |o| o.rot),
                d,
            )
        });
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
        check_xy_datum(prog, setup, true, report);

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

        let from_setup_idx = resolved_ori.and_then(|o| o.from_setup);
        if let Some(bad_from) = resolved_ori.and_then(|o| o.invalid_from_setup) {
            report.add_error(
                "CNC-M11",
                "invalid_from_setup",
                format!(
                    "workholding.from_setup: {bad_from} is invalid for Setup {} (must reference an earlier setup 1..={}).",
                    setup.index,
                    setup.index.saturating_sub(1)
                ),
                Some(setup.span),
                Some(s_title),
                None,
                Some("Set from_setup to an earlier 1-based setup index (or omit it to default to Op 1)."),
            );
        }
        let raw_orient_opt = setup.workholding.get("orient").and_then(EvalVal::as_str);
        if let Some(raw_orient) = raw_orient_opt {
            if crate::motion::normalize_orient_mode(raw_orient).is_none() {
                report.add_error(
                    "CNC-M11",
                    "invalid_workholding_orient",
                    format!(
                        "Unknown workholding orient value '{raw_orient}'. Valid values: {}.",
                        crate::motion::CANONICAL_ORIENT_MODES.join(", ")
                    ),
                    Some(setup.span),
                    Some(s_title),
                    None,
                    Some("Use `orient: \"+x_up\" | \"-x_up\" | \"+y_up\" | \"-y_up\" | \"+z_up\" | \"-z_up\"`, or omit `orient` to infer automatically from the setup `axis`."),
                );
            }
        }
        let raw_flip_opt = setup.workholding.get("flip").and_then(EvalVal::as_str);
        if let Some(raw_flip) = raw_flip_opt {
            if crate::motion::normalize_flip_mode(raw_flip).is_none() {
                report.add_error(
                    "CNC-M11",
                    "invalid_workholding_flip",
                    format!(
                        "Unknown workholding flip orientation '{raw_flip}'. Valid plain-English values: {}.",
                        crate::motion::CANONICAL_FLIP_MODES.join(", ")
                    ),
                    Some(setup.span),
                    Some(s_title),
                    None,
                    Some("Use a plain-English flip such as \"flip_front_to_back\", \"flip_left_to_right\", \"stand_right_up\", \"stand_left_up\", \"stand_front_up\", \"stand_back_up\", \"turn_90_cw\", \"turn_90_ccw\", \"turn_180\", or \"none\"."),
                );
            }
        }
        if let Some(mm) = resolved_ori.and_then(|o| o.flip_axis_mismatch.as_ref()) {
            let suggestion = if let Some((alt_idx, alt_axis)) = mm.suggested_from_setup {
                format!(
                    "Did you mean `from_setup: {alt_idx}` (flipping from Op {alt_idx} {alt_axis}) or `flip: \"{}\"` from Op {}?",
                    mm.suggested_flip_from_base, mm.from_setup
                )
            } else {
                format!(
                    "Use `flip: \"{}\"` relative to Op {} ({}), or update `axis: {}` on the setup header.",
                    mm.suggested_flip_from_base, mm.from_setup, mm.from_axis, mm.computed_axis
                )
            };
            report.add_warning(
                "CNC-M14",
                "setup_flip_axis_mismatch",
                format!(
                    "Setup '{s_title}' declares `axis: {}`, but `flip: \"{}\"` relative to Op {} ({}) yields `{}`. {suggestion}",
                    mm.declared_axis, mm.flip, mm.from_setup, mm.from_axis, mm.computed_axis
                ),
                Some(setup.span),
                Some(s_title),
                None,
                Some(&suggestion),
            );
        }
        let flip_mode = resolved_ori
            .map(|o| o.flip_mode)
            .unwrap_or_else(|| crate::motion::normalize_flip_mode_or_default(raw_flip_opt));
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

        let is_opp_from_setup = from_setup_idx.is_some_and(|src_idx| {
            setup_axes.get(&src_idx).is_some_and(|&src_ax| {
                crate::motion::is_opposite_axis(src_ax, &setup.orientation)
            })
        });
        let prev_outer = if is_opp_from_setup {
            from_setup_idx.and_then(|i| setup_outers.get(&i))
        } else {
            None
        };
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

        let datum_frame = crate::datum_frame::resolve_mill3_xy_datum(prog, setup);
        let visual_margin_mm = crate::datum_frame::rough_visual_margin_mm(setup);
        let multistage_cfg = crate::workholding_stages::extract_stage_config_for_setup(setup);
        if let Some(ref cfg) = multistage_cfg {
            crate::workholding_stages::validate_multistage_setup(prog, setup, cfg, report);
        } else {
            crate::workholding_stages::validate_single_stage_strap_clamps(prog, setup, report);
        }
        crate::workholding_stages::validate_setup_under_support_physics(
            prog,
            setup,
            multistage_cfg.as_ref(),
            report,
        );
        let mut active_clamps = if multistage_cfg.is_some() {
            HashMap::new()
        } else {
            extract_clamps(&setup.workholding)
        };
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
                } else if let Some(sz) = czone.stud_z_top() {
                    if rz <= sz {
                        report.add_error(
                            "CNC-M07",
                            "mill_retract_below_clamp_stud",
                            format!("retract_z ({rz}mm) is at or below clamp '{cname}' protruding stud top (stud_z_top={sz}mm)."),
                            Some(setup.span),
                            Some(s_title),
                            None,
                            Some("Increase safety.retract_z strictly above clamp stud_z_top or shorten the protruding threaded stud."),
                        );
                    }
                }
            }
        }

        let jaw_top_z = q_val(setup.workholding.get("jaw_top_z"), &[Dimension::Length]);
        let grip_z = q_val(setup.workholding.get("grip_z"), &[Dimension::Length]);
        let parallels_top_z = q_val(setup.workholding.get("parallels_top_z"), &[Dimension::Length]);
        let under_supports = crate::workholding_stages::extract_under_supports(prog, setup);
        let z_zero_str = setup
            .datum
            .get("z_zero")
            .and_then(EvalVal::as_str)
            .unwrap_or("finished_top_face");
        let setup_has_face_mill = setup
            .steps
            .iter()
            .any(|st| st.ops.iter().any(|o| o.kind == "face_mill"));
        if is_opp_from_setup && wh_type == "vise" && z_zero_str == "stock_top" {
            let has_raw_carrier_tab = setup_has_face_mill
                || part_thickness
                    .zip(remaining_billet_h)
                    .is_some_and(|(pt, rh)| rh > pt + 0.1);
            if has_raw_carrier_tab {
                report.add_warning(
                    "CNC-M15",
                    "op2_z_zero_on_raw_carrier_tab",
                    "Flipped Op 2 vise setup sets `z_zero: stock_top` on a raw carrier tab; raw stock thickness variation will directly transfer into finished part thickness.",
                    Some(setup.span),
                    Some(s_title),
                    None,
                    Some("Set `parallels_top_z: -<part_thickness>` in workholding, use `z_zero: finished_top_face` in datum, and calibrate Z0 from the vise parallels (`z: parallels(...)` in locate_datum)."),
                );
            }
        }
        // (round(x*100), round(y*100)) -> (dia_mm, depth_mm, tip_angle_deg)
        let mut drilled_holes: HashMap<(i64, i64), (f64, f64, f64)> = HashMap::new();
        // (round(x*100), round(y*100)) -> (dia_mm, depth_mm) for circularly pocketed pilot bores
        let mut circular_pockets: HashMap<(i64, i64), (f64, f64)> = HashMap::new();
        // (round(x*100), round(y*100)) -> (spot_dia_at_top_mm, spot_angle_deg, spot_depth_mm, tool_name)
        let mut spotted_holes: HashMap<(i64, i64), (f64, f64, f64, String)> = HashMap::new();
        // boundary contour name -> list of prior roughing tool diameters in this setup
        let mut roughed_boundaries: HashMap<String, Vec<f64>> = HashMap::new();
        // Pre-scan tapped / internal thread-milled holes in this setup so intentional thread lead-in chamfers aren't falsely flagged
        let mut tapped_hole_major: HashMap<(i64, i64), f64> = HashMap::new();
        for st in &setup.steps {
            for o in &st.ops {
                if o.kind == "tap" || o.kind == "thread_mill" {
                    let is_outside_tm = o.kind == "thread_mill"
                        && matches!(
                            o.fields.get("side").and_then(EvalVal::as_str),
                            Some("outside" | "od" | "external")
                        );
                    if is_outside_tm {
                        continue;
                    }
                    let t_nm = o.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("");
                    let major = o
                        .fields
                        .get("spec")
                        .and_then(EvalVal::as_str)
                        .or_else(|| {
                            prog.tools
                                .get(t_nm)
                                .and_then(|tf| tf.get("spec").and_then(EvalVal::as_str))
                        })
                        .and_then(crate::thread_mill::parse_thread_mill_spec)
                        .map(|s| s.major_dia_mm)
                        .or_else(|| {
                            prog.tools
                                .get(t_nm)
                                .and_then(|tf| q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter]))
                        })
                        .unwrap_or(0.0);
                    if major > 0.0 {
                        for (px, py) in resolve_op_points(o, prog) {
                            let key = ((px * 100.0).round() as i64, (py * 100.0).round() as i64);
                            tapped_hole_major.insert(key, major);
                        }
                    }
                }
            }
        }
        let setup_mat_env = turning_geom::material_cutting_envelope(&prog.material);
        let mut warned_vise_overhang = false;
        let mut seen_cutting_op = false;
        let mut seen_precision_op = false;
        let mut needs_datum_relocate = false;
        let mut decked_to_zero = false;
        let mut min_faced_z: Option<f64> = None;
        let mut unlocked_rotation_reason: Option<&'static str> = None;
        let mut cur_setup_datums: HashMap<String, DatumFeatureInfo> = HashMap::new();
        let mut cur_setup_pockets: Vec<SetupPocketBBox> = Vec::new();
        let mut cur_outer_info: Option<(f64, f64, f64)> = None;
        let mut cur_left_depth = 0.0f64;
        let mut cur_right_depth = 0.0f64;
        let mut cur_removed_top_alw = 0.0f64;
        let mut cleared_stock = ClearedStockSurface::new(prog, stock_dims);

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
                    validate_op_unknown_keys(op, s_title, st_title, report);
                    if let Some(EvalVal::List(names)) = op.fields.get("release_clamps") {
                        for n in names {
                            if let Some(s) = n.as_str() {
                                active_clamps.remove(s);
                            }
                        }
                    } else {
                        active_clamps.clear();
                    }
                    if let Some(EvalVal::List(new_items)) = op.fields.get("install_clamps") {
                        for (idx, it) in new_items.iter().enumerate() {
                            if let EvalVal::Call { name, kwargs, .. } = it {
                                if name == "clamp" || name == "polygon_clamp" {
                                    let cname = kwargs
                                        .get("name")
                                        .and_then(EvalVal::as_str)
                                        .map(str::to_owned)
                                        .unwrap_or_else(|| format!("clamp_{}", idx + 1));
                                    validate_clamp_stud_kwargs(kwargs, &format!("Clamp '{cname}'"), Some(op.span), Some(s_title), Some(st_title), report);
                                }
                            }
                        }
                        let mut tmp = HashMap::new();
                        tmp.insert("keep_out".into(), EvalVal::List(new_items.clone()));
                        for (k, v) in extract_clamps(&tmp) {
                            active_clamps.insert(k, v);
                        }
                    }
                    continue;
                }

                if matches!(op.kind.as_str(), "dwell" | "optional_stop") {
                    validate_op_unknown_keys(op, s_title, st_title, report);
                    continue;
                }

                if op.kind == "check_tool" {
                    validate_mill_check_tool_op(op, prog, s_title, st_title, report);
                    continue;
                }

                if op.kind == "probe_adjust" {
                    validate_op_unknown_keys(op, s_title, st_title, report);
                    crate::inprocess_probe::validate_probe_adjust_op(
                        op,
                        prog,
                        setup,
                        jaw_top_z,
                        parallels_top_z,
                        s_title,
                        st_title,
                        report,
                    );
                    continue;
                }

                if op.kind == "reclamp" {
                    validate_op_unknown_keys(op, s_title, st_title, report);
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
                                if let Some(info) = published_datums.get(&tag) {
                                    let same_ax = setup_axes
                                        .get(&info.setup_index)
                                        .is_some_and(|&ax| crate::motion::is_same_axis(ax, &setup.orientation));
                                    let opp_ax = setup_axes
                                        .get(&info.setup_index)
                                        .is_some_and(|&ax| crate::motion::is_opposite_axis(ax, &setup.orientation));
                                    check_datum_machined_away_by_face_mill(
                                        &tag,
                                        info,
                                        min_faced_z,
                                        same_ax,
                                        opp_ax,
                                        part_thickness,
                                        op,
                                        s_title,
                                        st_title,
                                        report,
                                    );
                                } else {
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
                    // Moving/reseating the workpiece invalidates prior datum locks until a subsequent
                    // `locate_datum` re-establishes X, Y, Z, and Z-rotation. In-place `action: clamp_swap`
                    // releases/relocates strap clamps without moving the part and keeps the active datum.
                    if action != "clamp_swap" {
                        needs_datum_relocate = true;
                        seen_precision_op = false;
                        unlocked_rotation_reason = None;
                    }
                    continue;
                }

                if op.kind == "locate_datum" {
                    validate_op_unknown_keys(op, s_title, st_title, report);
                    validate_datum_pickup_method(prog, op, s_title, st_title, report);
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
                        if let Some(info) = published_datums.get(tag) {
                            let same_ax = setup_axes
                                .get(&info.setup_index)
                                .is_some_and(|&ax| crate::motion::is_same_axis(ax, &setup.orientation));
                            let opp_ax = setup_axes
                                .get(&info.setup_index)
                                .is_some_and(|&ax| crate::motion::is_opposite_axis(ax, &setup.orientation));
                            check_datum_machined_away_by_face_mill(
                                tag,
                                info,
                                min_faced_z,
                                same_ax,
                                opp_ax,
                                part_thickness,
                                op,
                                s_title,
                                st_title,
                                report,
                            );
                        } else {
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
                            if matches!(xname, "bore" | "slot_center") {
                                if let Some(t) = kw.get("datum").and_then(EvalVal::as_str) {
                                    bore_tags_to_check.push(t.to_string());
                                }
                            } else if matches!(xname, "two_holes" | "two_slots") {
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
                                            "Datum feature '{tag}' (Op 1 depth {bore_depth:.1}mm) is buried beneath the un-faced Op 2 carrier tab ({rem_h:.1}mm billet height) and cannot be probed or indicated yet."
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Either machine the datum feature all the way through the billet in Op 1, or deck off the carrier tab before calling locate_datum."),
                                    );
                                }
                            }
                        }
                    }

                    // Guardrail A & B (CNC-M13): verify Op 1 outer walls are actually machined full-depth
                    // before probing rect_web / x_web / end_wall in flipped Op 2.
                    if let (true, Some(po)) = (is_opp_from_setup, prev_outer) {
                        let req_wall_h = part_thickness.or_else(|| {
                            remaining_billet_h.map(|rh| (rh - cur_removed_top_alw).max(0.0))
                        });
                        if let (Some(req_h), Some((xname, kw_opt))) = (req_wall_h, xy_call) {
                            if xname == "rect_web" && po.depth_mm < req_h - 0.1 {
                                report.add_error(
                                    "CNC-M13",
                                    "rect_web_on_unmachined_op2_wall",
                                    format!(
                                        "locate_datum uses 'rect_web' on flipped Op 2, but Op 1 only machined the outer walls {:.1}mm deep (part thickness {:.1}mm) — the upper Op 2 perimeter is still raw stock.",
                                        po.depth_mm, req_h
                                    ),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Reference Op 2 from through-features (`two_slots`, `slot_center`, `bore`), or add a full-depth `profile_outside { sides: x_ends }` pass in Op 1 and locate with `x_web` or `end_wall` + `fixed_jaw`."),
                                );
                            } else if xname == "x_web" {
                                let x_ends_d = po.left_depth_mm.min(po.right_depth_mm);
                                if x_ends_d < req_h - 0.1 {
                                    report.add_error(
                                        "CNC-M13",
                                        "end_wall_not_full_depth",
                                        format!(
                                            "locate_datum uses 'x_web' on flipped Op 2, but Op 1 only machined both ±X end walls {:.1}mm deep (part thickness {:.1}mm).",
                                            x_ends_d, req_h
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Add a full-depth `profile_outside { sides: x_ends, z_bottom: -<part_thickness + 0.2> }` pass in Op 1 so both non-jaw X ends are machined clean for Op 2 pickup."),
                                    );
                                }
                            } else if matches!(
                                xname,
                                "end_wall" | "fixed_jaw_and_end_wall" | "left_wall" | "right_wall"
                            ) {
                                let req_side = match xname {
                                    "right_wall" => "right",
                                    "left_wall" => "left",
                                    _ => kw_opt
                                        .and_then(|kw| kw.get("side").and_then(EvalVal::as_str))
                                        .unwrap_or("left"),
                                };
                                let swap_x = flip_mode == "180deg_about_y";
                                let op1_side_d = match (req_side, swap_x) {
                                    ("right", false) | ("left", true) => po.right_depth_mm,
                                    _ => po.left_depth_mm,
                                };
                                if op1_side_d < req_h - 0.1 {
                                    report.add_error(
                                        "CNC-M13",
                                        "end_wall_not_full_depth",
                                        format!(
                                            "locate_datum uses '{xname}' (side: {req_side}) on flipped Op 2, but Op 1 only machined that end wall {:.1}mm deep (part thickness {:.1}mm).",
                                            op1_side_d, req_h
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Add a full-depth `profile_outside { sides: x_ends }` (or `sides: left` / `right`) pass in Op 1 before locating off that end wall in Op 2."),
                                    );
                                }
                            }
                        }
                    }

                    needs_datum_relocate = false;
                    unlocked_rotation_reason =
                        locate_datum_unlocked_rotation_reason(xy_call, rot_call, wh_type);
                    continue;
                }

                if op.kind == "datum_pickup" {
                    validate_op_unknown_keys(op, s_title, st_title, report);
                    if seen_cutting_op && !needs_datum_relocate {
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
                    needs_datum_relocate = false;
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
                    validate_datum_pickup_method(prog, op, s_title, st_title, report);
                    continue;
                }

                seen_cutting_op = true;
                if op.kind == "face_mill" {
                    let from_z = q_val(op.fields.get("from_z"), &[Dimension::Length]).unwrap_or(0.0);
                    let to_z = q_val(op.fields.get("to_z"), &[Dimension::Length]).unwrap_or(0.0);
                    if to_z <= 0.05 {
                        decked_to_zero = true;
                    }
                    min_faced_z = Some(min_faced_z.map_or(to_z, |prev| prev.min(to_z)));
                    cur_removed_top_alw = cur_removed_top_alw.max((from_z - to_z).max(0.0));
                } else {
                    if needs_datum_relocate {
                        report.add_error(
                            "CNC-M12",
                            "reclamp_requires_locate_datum",
                            format!(
                                "Operation '{}' cannot execute after 'reclamp' until a 'locate_datum' step re-establishes X, Y, Z, and Z-rotation.",
                                op.kind
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Insert a 'locate_datum' step after 'reclamp' before precision cutting operations (use 'clamp_swap' or 'reclamp { action: clamp_swap }' when swapping clamps in place)."),
                        );
                    }
                    seen_precision_op = true;
                    if let Some(reason) = unlocked_rotation_reason {
                        if !op_is_axisymmetric_about_origin(op, prog) {
                            let msg = if reason == "omitted_rotation_on_non_vise" {
                                format!(
                                    "Operation '{}' cuts a non-axisymmetric or off-center feature, but 'locate_datum' omitted 'rotation' on non-vise workholding ('{wh_type}') — Z-rotation is unlocked!",
                                    op.kind
                                )
                            } else {
                                format!(
                                    "Operation '{}' cuts a non-axisymmetric or off-center feature while locate_datum declared 'rotation: none_axisymmetric' (Z-rotation is unlocked!).",
                                    op.kind
                                )
                            };
                            report.add_error(
                                "CNC-M14",
                                "rotation_not_locked",
                                msg,
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Lock Z-rotation via fixed_jaw(...), edge_two_point(...), two_bores(...), dowel_pins(...), or soft_jaw_pocket(...)."),
                            );
                        }
                    }
                }

                if op.fields.get("_mt_invalid").and_then(EvalVal::as_bool) == Some(true)
                    || crate::multi_tool_planner::is_multi_tool_op(op)
                {
                    validate_op_unknown_keys(op, s_title, st_title, report);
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
                validate_common_op(op, prog, tool_name, tool, "mill_3axis", s_title, st_title, report);
                validate_milling_cutting_load(op, setup, prog, tool_name, tool, machine, s_title, st_title, report);
                if matches!(
                    op.kind.as_str(),
                    "profile_outside" | "profile_inside" | "pocket" | "thread_mill"
                ) {
                    validate_mill_comp_mode_op(op, tool, s_title, st_title, report);
                }
                if matches!(op.kind.as_str(), "profile_outside" | "profile_inside") {
                    if let Some(hr_val) = op.fields.get("helix_ramp") {
                        if hr_val.as_bool().is_none() {
                            report.add_error(
                                "CNC-VAL",
                                "invalid_helix_ramp",
                                format!("{} field 'helix_ramp' must be a boolean (true or false).", op.kind),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Use `helix_ramp: true` or `helix_ramp: false`."),
                            );
                        }
                    }
                }
                if op.kind == "edge_break" {
                    validate_chamfer_clearance(op, prog, tool_name, tool, jaw_top_z, parallels_top_z, s_title, st_title, report);
                }

                let z_top = q_val(op.fields.get("z_top"), &[Dimension::Length]);
                let z_bot = q_val(op.fields.get("z_bottom"), &[Dimension::Length]);
                let depth_f = q_val(op.fields.get("depth"), &[Dimension::Length]);
                let (mut cut_depth, eff_z_top, mut eff_z_bot, mut total_immersion) =
                    compute_op_depth_and_immersion(op, 10.0);
                if let Some(csk_g) = resolve_orbital_countersink_geom(op, tool, None, &prog.material) {
                    cut_depth = csk_g.z_imm_final;
                    eff_z_bot = csk_g.z_bottom;
                    total_immersion = (0.0 - eff_z_bot).max(cut_depth);
                }
                if matches!(op.kind.as_str(), "profile_outside" | "profile_inside" | "pocket") {
                    crate::inprocess_probe::validate_inline_probe_on_op(
                        op,
                        prog,
                        tool_name,
                        tool,
                        eff_z_top,
                        eff_z_bot,
                        jaw_top_z,
                        parallels_top_z,
                        s_title,
                        st_title,
                        report,
                    );
                }
                if matches!(op.kind.as_str(), "sampled_surface" | "raw_toolpath") {
                    if let Some(side_val) = op.fields.get("side") {
                        match side_val.as_str() {
                            Some("inside" | "outside") => {}
                            other => {
                                let bad = other.unwrap_or("<non-ident>");
                                report.add_error(
                                    "CNC-U12",
                                    "invalid_explicit_toolpath_side",
                                    format!(
                                        "Operation '{}' side '{bad}' is not recognized. Expected 'inside' or 'outside'.",
                                        op.kind
                                    ),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Use `side: inside` or `side: outside` alongside `contour` or `boundary`."),
                                );
                            }
                        }
                    }
                    for k in ["leave_wall", "leave_floor"] {
                        if let Some(v) = op.fields.get(k) {
                            check_qty_unit_and_sign(
                                v,
                                &[Dimension::Length],
                                SignRule::NonNeg,
                                &format!("{}.{k}", op.kind),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                report,
                            );
                        }
                    }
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
                            } else if let Some(sz) = czone.stud_z_top() {
                                if op_rz <= sz {
                                    report.add_error(
                                        "CNC-M07",
                                        "mill_retract_below_clamp_stud",
                                        format!("{} retract_z ({op_rz}mm) is at or below clamp '{cname}' protruding stud top (stud_z_top={sz}mm).", op.kind),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Raise retract_z above the protruding clamp stud (`stud_z_top`)."),
                                    );
                                }
                            }
                        }
                    }
                    if let Some((min_z, max_z, pts)) = inspect_raw_moves(op) {
                        if cut_depth <= 0.0 {
                            cut_depth = (max_z.min(0.0) - min_z).max(-min_z).max(0.0);
                        }
                        eff_z_bot = min_z;
                        total_immersion = (0.0 - min_z).max(cut_depth);
                        let mut flagged_clamps: std::collections::HashSet<String> = std::collections::HashSet::new();
                        for (mx, my, mz) in &pts {
                            for (cname, czone) in &active_clamps {
                                if flagged_clamps.contains(cname) {
                                    continue;
                                }
                                if *mz < czone.z_top() - 0.05 && czone.contains_xy_with_margin(*mx, *my, visual_margin_mm) {
                                    flagged_clamps.insert(cname.clone());
                                    report.add_error(
                                        "CNC-M06",
                                        "mill_clamp_collision",
                                        format!("{} move at ({mx:.1}mm, {my:.1}mm, {mz:.1}mm) collides with active clamp '{cname}'.", op.kind),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Insert a 'clamp_swap' step or clear clamp keep-out before this 3D toolpath."),
                                    );
                                } else if let Some(sz) = czone.stud_z_top() {
                                    if *mz < sz - 0.05 && czone.stud_contains_xy_with_margin(*mx, *my, visual_margin_mm) {
                                        flagged_clamps.insert(cname.clone());
                                        report.add_error(
                                            "CNC-M06",
                                            "mill_clamp_collision",
                                            format!("{} move at ({mx:.1}mm, {my:.1}mm, {mz:.1}mm) collides with protruding stud on active clamp '{cname}' (stud_z_top={sz:.1}mm).", op.kind),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            Some("Retract above clamp stud_z_top before traversing over the clamp stud, or relocate the clamp."),
                                        );
                                    }
                                }
                            }
                        }
                        // Also sample segments between consecutive moves so a low rapid/cut crossing
                        // straight across a protruding clamp stud is caught mid-flight!
                        for w in pts.windows(2) {
                            let (ax, ay, az) = w[0];
                            let (bx, by, bz) = w[1];
                            let seg_len = (bx - ax).hypot(by - ay);
                            if seg_len < 1e-3 {
                                continue;
                            }
                            let samples = ((seg_len / 2.0).ceil() as usize).clamp(2, 200);
                            for (cname, czone) in &active_clamps {
                                if flagged_clamps.contains(cname) {
                                    continue;
                                }
                                let Some(sz) = czone.stud_z_top() else {
                                    continue;
                                };
                                if az.min(bz) >= sz - 0.05 {
                                    continue;
                                }
                                for k in 1..samples {
                                    let t = (k as f64) / (samples as f64);
                                    let mx = ax + (bx - ax) * t;
                                    let my = ay + (by - ay) * t;
                                    let mz = az + (bz - az) * t;
                                    if mz < sz - 0.05 && czone.stud_contains_xy_with_margin(mx, my, visual_margin_mm) {
                                        flagged_clamps.insert(cname.clone());
                                        report.add_error(
                                            "CNC-M06",
                                            "mill_clamp_collision",
                                            format!("{} traverse passing ({mx:.1}mm, {my:.1}mm, {mz:.1}mm) collides with protruding stud on active clamp '{cname}' (stud_z_top={sz:.1}mm).", op.kind),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            Some("Retract above clamp stud_z_top before traversing over the clamp stud, or relocate the clamp."),
                                        );
                                        break;
                                    }
                                }
                            }
                        }
                    }
                }

                // Track Op 1 outer_profile envelope for CNC-M13 carrier-tab overhang & full-depth wall checks
                if op.kind == "profile_outside" {
                    let (sides_is_all, sides_mask) = match op.fields.get("sides") {
                        None => (true, [true; 4]),
                        Some(v) if v.as_str().is_some() => match v.as_str().unwrap() {
                            "all" => (true, [true; 4]),
                            "x_ends" => (false, [false, true, false, true]),
                            "left" => (false, [false, true, false, false]),
                            "right" => (false, [false, false, false, true]),
                            "y_ends" => (false, [true, false, true, false]),
                            "front" => (false, [true, false, false, false]),
                            "rear" => (false, [false, false, true, false]),
                            other => {
                                report.add_error(
                                    "CNC-M15",
                                    "invalid_profile_sides",
                                    format!(
                                        "profile_outside has invalid sides '{other}' (expected one of: all, x_ends, left, right, y_ends, front, rear, or a list of sides)."
                                    ),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Use `sides: x_ends` (or `left`/`right`) for full-depth non-jaw clearance in a vise."),
                                );
                                (true, [true; 4])
                            }
                        },
                        Some(EvalVal::List(items)) => {
                            let mut mask = [false; 4];
                            let mut ok = !items.is_empty();
                            for it in items {
                                match it.as_str() {
                                    Some("all") => mask = [true; 4],
                                    Some("x_ends") => { mask[1] = true; mask[3] = true; }
                                    Some("y_ends") => { mask[0] = true; mask[2] = true; }
                                    Some("front") => mask[0] = true,
                                    Some("left") => mask[1] = true,
                                    Some("rear") => mask[2] = true,
                                    Some("right") => mask[3] = true,
                                    _ => {
                                        ok = false;
                                    }
                                }
                            }
                            if !ok {
                                report.add_error(
                                    "CNC-M15",
                                    "invalid_profile_sides",
                                    "profile_outside has invalid sides list (expected non-empty list of: front, rear, left, right, x_ends, y_ends, all).",
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Use `sides: x_ends` or `sides: [left, right]` / `[front, rear]`."),
                                );
                                (true, [true; 4])
                            } else {
                                (mask.iter().all(|&b| b), mask)
                            }
                        }
                        Some(_) => {
                            report.add_error(
                                "CNC-M15",
                                "invalid_profile_sides",
                                "profile_outside has invalid sides value (expected string or list of side names).",
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Use `sides: x_ends` (or `left`/`right`/`front`/`rear`/`y_ends`)."),
                            );
                            (true, [true; 4])
                        }
                    };
                    let finished_top_z = if z_zero_str == "stock_top" {
                        -cur_removed_top_alw
                    } else {
                        0.0
                    };
                    let cum_wall_depth = (finished_top_z - eff_z_bot).max(cut_depth);
                    if let Some(cname) = op.fields.get("contour").and_then(EvalVal::as_str) {
                        if let Some(cont) = prog.contours.get(cname) {
                            if let Some((x0, x1, y0, y1)) = contour_xy_bbox(cont, &op.transform) {
                                let w = (x1 - x0).abs();
                                let h = (y1 - y0).abs();
                                let is_larger = cur_outer_info.map_or(true, |(cw, ch, _)| w * h >= cw * ch - 1.0);
                                if is_larger {
                                    let prev_d = cur_outer_info.map(|(_, _, d)| d).unwrap_or(0.0);
                                    let next_d = if sides_is_all {
                                        prev_d.max(cum_wall_depth)
                                    } else {
                                        prev_d
                                    };
                                    cur_outer_info = Some((w, h, next_d));
                                    if sides_mask[1] {
                                        cur_left_depth = cur_left_depth.max(cum_wall_depth);
                                    }
                                    if sides_mask[3] {
                                        cur_right_depth = cur_right_depth.max(cum_wall_depth);
                                    }
                                }
                            }
                        }
                    }
                }

                // Track published cross-setup datum_tag / datum_tags features
                for (dtag, info) in collect_published_datum_entries(
                    op,
                    prog,
                    tool,
                    setup.index,
                    cut_depth,
                    z_top,
                    z_bot,
                ) {
                    cur_setup_datums.insert(dtag, info);
                }

                // Track pockets for cross-setup breakthrough detection (CNC-M11)
                if op.kind == "pocket" {
                    let bname = op.fields.get("boundary").and_then(EvalVal::as_str).unwrap_or("");
                    if let Some(cont) = prog.contours.get(bname) {
                        if cont.items.len() == 1 && cont.items[0].kind == "circle" {
                            if let Some((x0, x1, y0, y1)) = contour_xy_bbox(cont, &op.transform) {
                                let cdia = ((x1 - x0).abs() + (y1 - y0).abs()) * 0.5;
                                let ckey = (
                                    (((x0 + x1) * 0.5) * 100.0).round() as i64,
                                    (((y0 + y1) * 0.5) * 100.0).round() as i64,
                                );
                                circular_pockets
                                    .entry(ckey)
                                    .and_modify(|e| {
                                        e.0 = e.0.max(cdia);
                                        e.1 = e.1.max(cut_depth);
                                    })
                                    .or_insert((cdia, cut_depth));
                            }
                        }
                        if let Some((x_min, x_max, y_min, y_max)) = contour_xy_bbox(cont, &op.transform) {
                            let cur_bbox = SetupPocketBBox {
                                name: bname.to_string(),
                                x_min,
                                x_max,
                                y_min,
                                y_max,
                                depth_mm: cut_depth,
                            };
                            if let (Some(src_idx), Some(pt_h)) = (from_setup_idx.filter(|_| is_opp_from_setup), part_thickness) {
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
                // Check total immersion below effective uncut stock against tool reach (CNC-M05).
                // For stepped cavities (`eff_z_top < 0` with prior upper material removal in this setup),
                // evaluate actual remaining stock height under the tool holder cylinder at `z_bottom + reach`
                // instead of blindly assuming solid stock at Z=0 directly above the cutter.
                let reach = q_val(tool.get("reach"), &[Dimension::Length]);
                let flute_len = q_val(tool.get("flute_len"), &[Dimension::Length]);
                let tool_dia_opt = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]);
                let neck_dia_opt = q_val(tool.get("neck_dia"), &[Dimension::Length, Dimension::Diameter]);
                let has_relieved_neck = match (neck_dia_opt, tool_dia_opt) {
                    (Some(nd), Some(td)) => nd < td - 1e-6,
                    _ => false,
                };
                let holder_stages = parse_tool_holder_stages(tool, reach);
                let stepped_cavity_active = eff_z_top < -1e-4 && cleared_stock.has_cleared_below_zero();
                let stepped_center_pts: Option<Vec<(f64, f64)>> = if stepped_cavity_active {
                    collect_op_tool_centerline_points(
                        op,
                        prog,
                        tool_dia_opt.unwrap_or(0.0),
                        cleared_stock.footprint.stock_box_2d(),
                    )
                } else {
                    None
                };

                if let Some(r) = reach {
                    if total_immersion > r + 1e-6 {
                        let (eff_immersion, upper_stock_z) = if cut_depth > r + 1e-6 {
                            (total_immersion, 0.0)
                        } else if let Some(ref cpts) = stepped_center_pts {
                            let holder_r =
                                reach_holder_radius_mm(tool, tool_dia_opt, r, &holder_stages);
                            let z_holder = eff_z_bot + r;
                            let mut max_h = eff_z_top;
                            for &(cx, cy) in cpts {
                                if let Some(h) =
                                    cleared_stock.max_stock_z_in_disk(cx, cy, holder_r, z_holder)
                                {
                                    if h > max_h {
                                        max_h = h;
                                    }
                                    if max_h >= -1e-6 {
                                        break;
                                    }
                                }
                            }
                            ((max_h - eff_z_bot).max(cut_depth).min(total_immersion), max_h)
                        } else {
                            (total_immersion, 0.0)
                        };

                        if eff_immersion > r + 1e-6 {
                            let msg = if cut_depth > r + 1e-6 {
                                format!(
                                    "Operation '{}' depth ({cut_depth:.2}mm) exceeds tool '{tool_name}' reach ({r:.2}mm).",
                                    op.kind
                                )
                            } else if stepped_center_pts.is_some() {
                                format!(
                                    "Operation '{}' effective immersion depth ({eff_immersion:.2}mm below surrounding stock Z={upper_stock_z:.2}mm, cutting from Z={eff_z_top:.2}mm to Z={eff_z_bot:.2}mm) exceeds tool '{tool_name}' reach ({r:.2}mm) — tool holder will interfere with upper cavity wall.",
                                    op.kind
                                )
                            } else if total_immersion > cut_depth + 1e-4 {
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
                }
                if let Some(fl) = flute_len {
                    let is_indexable_fm_open_pocket = op.kind == "pocket"
                        && crate::adaptive_mill::tool_is_indexable_face_mill(tool)
                        && q_val(op.fields.get("step_down"), &[Dimension::Length])
                            .is_some_and(|sd| sd <= fl + 1e-6)
                        && (op.fields.contains_key("open_sides")
                            || crate::adaptive_mill::is_geom_open_pocket(
                                prog,
                                setup,
                                op,
                                tool_dia_opt.unwrap_or(50.0),
                            ));
                    if matches!(
                        op.kind.as_str(),
                        "pocket" | "rest_pocket" | "profile_outside" | "profile_inside" | "slot" | "surface_finish"
                    ) && cut_depth > fl + 1e-6
                        && !has_relieved_neck
                        && !is_indexable_fm_open_pocket
                    {
                        report.add_error(
                            "CNC-M05",
                            "mill_flute_length",
                            format!("Operation '{}' full wall depth ({cut_depth}mm) exceeds '{tool_name}' flute_len ({fl}mm).", op.kind),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Use a longer-flute cutter, a relieved-neck tool (`neck_dia < dia`), or split into stepped clearance passes."),
                        );
                        report.add_warning(
                            "CNC-M12",
                            "mill_shank_rubbing_warning",
                            format!(
                                "Non-relieved shank rubbing risk: '{}' cuts {cut_depth:.2}mm deep with '{tool_name}' (flute_len={fl:.2}mm) without a relieved neck (`neck_dia < dia`).",
                                op.kind
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Use a relieved-neck end mill (`neck_dia < dia`) or a cutter with `flute_len >= cut_depth`."),
                        );
                    }
                }
                if !holder_stages.is_empty() {
                    let feature_span_opt: Option<(&str, f64)> = match op.kind.as_str() {
                        "pocket" | "rest_pocket" | "profile_inside" => {
                            let cname = op
                                .fields
                                .get("boundary")
                                .or_else(|| op.fields.get("contour"))
                                .and_then(EvalVal::as_str)
                                .unwrap_or("");
                            prog.contours
                                .get(cname)
                                .and_then(contour_min_span_mm)
                                .map(|span| (cname, span))
                        }
                        "slot" => {
                            if let Some(w) = q_val(op.fields.get("width"), &[Dimension::Length]) {
                                Some(("slot", w))
                            } else if let Some(cname) = op
                                .fields
                                .get("path")
                                .or_else(|| op.fields.get("contour"))
                                .or_else(|| op.fields.get("boundary"))
                                .and_then(EvalVal::as_str)
                            {
                                prog.contours
                                    .get(cname)
                                    .and_then(contour_min_span_mm)
                                    .map(|span| (cname, span))
                            } else {
                                tool_dia_opt.map(|td| ("slot", td))
                            }
                        }
                        _ => None,
                    };
                    if let Some((feat_name, span)) = feature_span_opt {
                        // These ops run the cutter along the feature wall, so a holder stage below
                        // the wall top must fit inside the cutter radius (plus any wall stock left),
                        // not just inside half the feature width.
                        let leave_wall = q_val(op.fields.get("leave_wall"), &[Dimension::Length]).unwrap_or(0.0).max(0.0);
                        let wall_clearance = tool_dia_opt
                            .map_or(span * 0.5, |td| (td * 0.5 + leave_wall).min(span * 0.5));
                        let feat_xy = prog
                            .contours
                            .get(feat_name)
                            .and_then(|c| contour_xy_bbox(c, &op.transform))
                            .map(|(x0, x1, y0, y1)| (0.5 * (x0 + x1), 0.5 * (y0 + y1)))
                            .unwrap_or((0.0, 0.0));

                        let holder_hit: Option<(turning_geom::SteppedHolderStage, f64, (f64, f64), Option<f64>)> =
                            if let Some(ref cpts) = stepped_center_pts {
                                // Stepped cavity: check (1) recessed feature's own wall (`cut_depth`)
                                // AND (2) every holder stage against surrounding uncut upper stock walls.
                                let mut worst: Option<(
                                    turning_geom::SteppedHolderStage,
                                    f64,
                                    (f64, f64),
                                    Option<f64>,
                                )> = turning_geom::check_stepped_holder_radial_clearance(
                                    &holder_stages,
                                    cut_depth,
                                    wall_clearance,
                                )
                                .map(|(st, pen)| (st, pen, feat_xy, None));

                                for &st in &holder_stages {
                                    let stage_r = st.dia_mm * 0.5;
                                    if stage_r <= wall_clearance + 1e-3 {
                                        continue;
                                    }
                                    let z_stage = eff_z_bot + st.z_from_tip_mm;
                                    if z_stage >= -1e-4 {
                                        continue;
                                    }
                                    for &(cx, cy) in cpts {
                                        if let Some(wall_z) = cleared_stock
                                            .max_stock_z_in_disk(cx, cy, stage_r, z_stage)
                                        {
                                            if wall_z > z_stage + 1e-4 {
                                                let pen = cleared_stock
                                                    .radial_penetration_above_z(
                                                        cx, cy, stage_r, z_stage,
                                                    );
                                                if pen > 1e-3
                                                    && worst.map_or(true, |(_, wp, _, _)| pen > wp)
                                                {
                                                    worst = Some((st, pen, (cx, cy), Some(wall_z)));
                                                }
                                            }
                                        }
                                    }
                                }
                                worst
                            } else {
                                turning_geom::check_stepped_holder_radial_clearance(
                                    &holder_stages,
                                    total_immersion,
                                    wall_clearance,
                                )
                                .map(|(st, pen)| (st, pen, feat_xy, None))
                            };

                        if let Some((stage, pen, hit_xy, upper_wall_z)) = holder_hit {
                            let z_stage = eff_z_bot + stage.z_from_tip_mm;
                            let msg = if let Some(wz) = upper_wall_z {
                                format!(
                                    "Stepped tool holder collision: '{tool_name}' stage Ø{:.1}mm (at {:.1}mm from tip, Z={z_stage:.2}mm) interferes {:.2}mm radially with surrounding upper cavity wall (top Z={wz:.2}mm) while cutting {} '{feat_name}' (Z={eff_z_top:.2}mm to Z={eff_z_bot:.2}mm).",
                                    stage.dia_mm, stage.z_from_tip_mm, pen, op.kind
                                )
                            } else {
                                format!(
                                    "Stepped tool holder collision: '{tool_name}' stage Ø{:.1}mm (at {:.1}mm from tip) immerses to {total_immersion:.2}mm inside {} '{feat_name}' (width {span:.1}mm) and reaches {:.2}mm into the wall the cutter runs along.",
                                    stage.dia_mm, stage.z_from_tip_mm, op.kind, pen
                                )
                            };
                            report.add_error(
                                "CNC-M12",
                                "mill_holder_clearance",
                                msg,
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Use a longer-reach tool, a slim-fit shrink/collet holder (`holder_stages` / `holder_dia < feature width`), or reduce pocket/slot depth."),
                            );
                            report.attach_last_location(DiagnosticLocation {
                                setup_index: None,
                                x: hit_xy.0 + datum_frame.shift_x,
                                y: hit_xy.1 + datum_frame.shift_y,
                                z: z_stage,
                                dia: Some(stage.dia_mm),
                                overlay_kind: Some("holder_ring".into()),
                                short_label: Some(format!("CNC-M12 · Holder clash ({:.1}mm)", pen)),
                                wedge_rz: None,
                                profile_rz: None,
                                angle_cue: None,
                                radius_mm: Some(stage.dia_mm * 0.5),
                                z_span: Some([z_stage, z_stage + 10.0]),
                                ..Default::default()
                            });
                        }
                    }
                    // Also check stepped holder against active strap clamps when cutting adjacent pockets/profiles
                    if let Some(tdia) = tool_dia_opt {
                        let c_rad = tdia * 0.5;
                        let op_bbox = op
                            .fields
                            .get("boundary")
                            .or_else(|| op.fields.get("contour"))
                            .and_then(EvalVal::as_str)
                            .and_then(|cn| prog.contours.get(cn))
                            .and_then(|c| contour_xy_bbox(c, &op.transform));
                        if let Some((x0, x1, y0, y1)) = op_bbox {
                            let (cx, cy) = (0.5 * (x0 + x1), 0.5 * (y0 + y1));
                            for (cl_name, czone) in &active_clamps {
                                let clamp_clearance_from_tip = czone.z_top() - eff_z_bot;
                                let mut hit_clamp_holder = false;
                                if clamp_clearance_from_tip > 0.0 && czone.contains_xy_with_margin(cx, cy, visual_margin_mm) {
                                    if let Some((stage, pen)) = turning_geom::check_stepped_holder_radial_clearance(
                                        &holder_stages,
                                        clamp_clearance_from_tip,
                                        c_rad,
                                    ) {
                                        hit_clamp_holder = true;
                                        report.add_error(
                                            "CNC-M12",
                                            "mill_holder_clamp_collision",
                                            format!(
                                                "Stepped tool holder collision: '{tool_name}' stage Ø{:.1}mm (at {:.1}mm from tip) collides {:.2}mm with active clamp '{cl_name}' (top Z={:.1}mm).",
                                                stage.dia_mm, stage.z_from_tip_mm, pen, czone.z_top()
                                            ),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            Some("Use a longer-reach holder or relocate the clamp via `clamp_swap`."),
                                        );
                                        let z_stage = eff_z_bot + stage.z_from_tip_mm;
                                        report.attach_last_location(DiagnosticLocation {
                                            setup_index: None,
                                            x: cx + datum_frame.shift_x,
                                            y: cy + datum_frame.shift_y,
                                            z: z_stage,
                                            dia: Some(stage.dia_mm),
                                            overlay_kind: Some("holder_ring".into()),
                                            short_label: Some(format!("CNC-M12 · Holder/clamp ({:.1}mm)", pen)),
                                            wedge_rz: None,
                                            profile_rz: None,
                                            angle_cue: None,
                                            radius_mm: Some(stage.dia_mm * 0.5),
                                            z_span: Some([z_stage, czone.z_top().max(z_stage + 8.0)]),
                                            ..Default::default()
                                        });
                                    }
                                }
                                if !hit_clamp_holder {
                                    if let Some(sz_top) = czone.stud_z_top() {
                                        let stud_clearance_from_tip = sz_top - eff_z_bot;
                                        if stud_clearance_from_tip > 0.0 {
                                            if let Some((stage, pen)) = turning_geom::check_stepped_holder_radial_clearance(
                                                &holder_stages,
                                                stud_clearance_from_tip,
                                                c_rad,
                                            ) {
                                                let holder_margin = (stage.dia_mm * 0.5 + visual_margin_mm).max(c_rad);
                                                if czone.stud_contains_xy_with_margin(cx, cy, holder_margin) {
                                                    report.add_error(
                                                        "CNC-M12",
                                                        "mill_holder_clamp_collision",
                                                        format!(
                                                            "Stepped tool holder collision: '{tool_name}' stage Ø{:.1}mm (at {:.1}mm from tip) collides {:.2}mm with protruding stud on active clamp '{cl_name}' (stud_z_top={sz_top:.1}mm).",
                                                            stage.dia_mm, stage.z_from_tip_mm, pen
                                                        ),
                                                        Some(op.span),
                                                        Some(s_title),
                                                        Some(st_title),
                                                        Some("Use a longer-reach holder, shorten the clamp stud, or relocate the clamp via `clamp_swap`."),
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

                // Update stepped-cavity cleared-stock surface AFTER validating this op's own reach & holder clearance.
                cleared_stock.record_op(op, prog, tool, eff_z_top, eff_z_bot);

                if op.kind == "profile_outside" {
                    let is_non_jaw_sides = match op.fields.get("sides") {
                        Some(v) if v.as_str().is_some() => {
                            matches!(v.as_str().unwrap(), "x_ends" | "left" | "right")
                        }
                        Some(EvalVal::List(items)) => {
                            !items.is_empty()
                                && items.iter().all(|it| {
                                    matches!(it.as_str(), Some("x_ends" | "left" | "right"))
                                })
                        }
                        _ => false,
                    };
                    let sides_label = op
                        .fields
                        .get("sides")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("x_ends");
                    if !is_non_jaw_sides {
                        if let (Some(jtz), Some(zb)) = (jaw_top_z, z_bot) {
                            if zb <= jtz + 0.5 {
                                report.add_error(
                                    "CNC-M06",
                                    "mill_vise_jaw_collision",
                                    format!("Outer profile cuts to Z={zb}mm, colliding with vise jaw top at Z={jtz}mm."),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Stay above vise jaw_top_z (+0.5mm margin), or use `sides: x_ends` (non-jaw ±X ends) for full-depth end clearance."),
                                );
                            }
                        }
                    } else if let (Some(ptz), Some(zb)) = (parallels_top_z, z_bot) {
                        if zb < ptz - 0.05 {
                            report.add_warning(
                                "CNC-M04",
                                "mill_non_jaw_side_parallels_clearance",
                                format!(
                                    "Non-jaw outer profile (sides: {sides_label}) cuts to Z={zb:.2}mm, below parallels top Z={ptz:.2}mm; confirm vise parallels do not extend under the ±X end overhang."
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Use parallels narrower than the part width in X, or stop Z slightly above parallels_top_z."),
                            );
                        }
                    }
                    // Issue #45 Bug #3: Check outer perimeter breakthrough against modeled under-part parallels/risers
                    if !under_supports.is_empty() {
                        if let Some(zb) = z_bot {
                            let tdia_p = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(0.0);
                            let tr_p = tdia_p * 0.5;
                            let lw_p = q_val(op.fields.get("leave_wall"), &[Dimension::Length]).unwrap_or(0.0);
                            let cname_p = op.fields.get("contour").and_then(EvalVal::as_str);
                            if let Some(cont) = cname_p.and_then(|cn| prog.contours.get(cn)) {
                                if let Some(poly) = contour_to_polygon(cont) {
                                    let world_poly: Vec<(f64, f64)> = poly
                                        .into_iter()
                                        .map(|(x, y)| op.transform.apply_xy(x, y))
                                        .collect();
                                    // Compute signed area to orient outward normal cleanly
                                    let mut area2 = 0.0;
                                    for i in 0..world_poly.len() {
                                        let a = world_poly[i];
                                        let b = world_poly[(i + 1) % world_poly.len()];
                                        area2 += a.0 * b.1 - b.0 * a.1;
                                    }
                                    let out_sign = if area2 >= 0.0 { 1.0 } else { -1.0 };
                                    let out_off = tr_p + lw_p;
                                    let op_stage_filter = multistage_cfg
                                        .as_ref()
                                        .map(|cfg| crate::workholding_stages::parse_op_stage_filter(op, cfg).0);
                                    'sup_prof: for sup in &under_supports {
                                        if let (Some(ref sname), Some(ref cfg), Some(ref flt)) =
                                            (&sup.stage_name, &multistage_cfg, &op_stage_filter)
                                        {
                                            let active_for_op = cfg.stages.iter().enumerate().any(|(i, st)| {
                                                st.name.trim().eq_ignore_ascii_case(sname.trim())
                                                    && flt.allowed.get(i).copied().unwrap_or(true)
                                            });
                                            if !active_for_op {
                                                continue;
                                            }
                                        }
                                        if zb >= sup.z_top - 0.05 {
                                            continue;
                                        }
                                        for i in 0..world_poly.len() {
                                            let a = world_poly[i];
                                            let b = world_poly[(i + 1) % world_poly.len()];
                                            let dx = b.0 - a.0;
                                            let dy = b.1 - a.1;
                                            let len = dx.hypot(dy);
                                            if len < 1e-6 {
                                                continue;
                                            }
                                            // For CCW polygon (area2 > 0), right-hand normal (dy, -dx)/len points outward
                                            let nx = out_sign * (dy / len);
                                            let ny = out_sign * (-dx / len);
                                            let samples = ((len / 2.0).ceil() as usize).clamp(2, 160);
                                            for k in 0..=samples {
                                                let t = (k as f64) / (samples as f64);
                                                let cx = a.0 + dx * t + nx * out_off;
                                                let cy = a.1 + dy * t + ny * out_off;
                                                let sdx = if cx < sup.x_min { sup.x_min - cx } else if cx > sup.x_max { cx - sup.x_max } else { 0.0 };
                                                let sdy = if cy < sup.y_min { sup.y_min - cy } else if cy > sup.y_max { cy - sup.y_max } else { 0.0 };
                                                if sdx.hypot(sdy) < (tr_p - 0.05).max(0.0) {
                                                    report.add_error(
                                                        "CNC-M06",
                                                        "mill_parallel_riser_collision",
                                                        format!(
                                                            "Outer profile cuts to Z={zb:.2}mm, colliding {:.2}mm into under-part support '{}' (top Z={:.2}mm) near ({cx:.1}, {cy:.1})mm.",
                                                            sup.z_top - zb, sup.name, sup.z_top
                                                        ),
                                                        Some(op.span),
                                                        Some(s_title),
                                                        Some(st_title),
                                                        Some("Move parallels/risers inward clear of the outer profile tool sweep, or stop Z above the support top."),
                                                    );
                                                    break 'sup_prof;
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }

                if op.kind == "face_mill" {
                    // Advisory vise overhang warning on high-force large face mills in high-force alloys (steel/stainless/Ti)
                    if !warned_vise_overhang
                        && wh_type == "vise"
                        && setup_mat_env.specific_cutting_force_n_mm2 >= 1800.0
                    {
                        let tdia_fm = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(0.0);
                        if let (Some(gz), Some((_, _, sz))) = (grip_z, stock_dims) {
                            let overhang_z = (sz - gz).max(0.0);
                            if tdia_fm >= 40.0 && gz < 8.0 && overhang_z > gz {
                                warned_vise_overhang = true;
                                report.add_warning(
                                    "CNC-M14",
                                    "mill_vise_shallow_grip_overhang",
                                    format!(
                                        "High-force face milling with Ø{tdia_fm:.0}mm '{tool_name}' runs against shallow vise grip ({gz:.1}mm gripped, {overhang_z:.1}mm sticking above jaws)."
                                    ),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Verify vise clamping torque, use climb passes with <= 60% step_over, or increase jaw grip depth if chatter occurs."),
                                );
                            }
                        }
                    }
                    // Bug #9: Enforce vise jaw clearance on face_mill just like profile_outside
                    if let Some(jtz) = jaw_top_z {
                        if eff_z_bot <= jtz + 0.5 {
                            report.add_error(
                                "CNC-M06",
                                "mill_vise_jaw_collision",
                                format!(
                                    "Face mill cuts to Z={eff_z_bot:.2}mm, colliding with vise jaw top at Z={jtz:.2}mm."
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Keep face_mill to_z strictly above vise jaw_top_z (+0.5mm margin)."),
                            );
                        }
                    }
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
                    let tdia_cc = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter])
                        .unwrap_or(10.0);
                    let has_open_sides = op.kind == "pocket"
                        && (op.fields.contains_key("open_sides")
                            || crate::adaptive_mill::is_geom_open_pocket(prog, setup, op, tdia_cc));
                    let has_entry_pilot = op.kind == "slot"
                        && q_val(
                            op.fields.get("_entry_pilot_dia"),
                            &[Dimension::Length, Dimension::Diameter],
                        )
                        .is_some_and(|pd| pd >= 0.50 * tdia_cc - 1e-4);
                    if !cc && entry_kind == "plunge" && !has_open_sides && !has_entry_pilot {
                        report.add_error(
                            "CNC-M01",
                            "mill_non_center_plunge",
                            format!("Tool '{tool_name}' is not center-cutting and cannot plunge vertically in '{}'.", op.kind),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Specify entry: helix(...), ramp(...), pre_drill, or open_sides for horizontal open-air entry."),
                        );
                    }
                }

                if matches!(op.kind.as_str(), "pocket" | "rest_pocket") {
                    let bname = op
                        .fields
                        .get("boundary")
                        .or_else(|| op.fields.get("contour"))
                        .and_then(EvalVal::as_str)
                        .unwrap_or("");
                    let cur_tdia_opt = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]);
                    if op.kind == "rest_pocket"
                        && !op.fields.contains_key("from_tool")
                        && !op.fields.contains_key("prev_tool")
                        && !op.fields.contains_key("prev_tool_dia")
                        && !bname.is_empty()
                    {
                        let cur_d = cur_tdia_opt.unwrap_or(0.0);
                        let has_prior_larger = roughed_boundaries
                            .get(bname)
                            .is_some_and(|dias| dias.iter().any(|&d| d > cur_d + 1e-4));
                        if !has_prior_larger {
                            report.add_error(
                                "CNC-M10",
                                "rest_pocket_missing_from_tool",
                                format!(
                                    "Operation 'rest_pocket' on '{bname}' omits 'from_tool' / 'prev_tool_dia' and has no preceding larger roughing tool on '{bname}' in this setup."
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Specify `from_tool: <rougher>`, `prev_tool: <rougher>`, or `prev_tool_dia: <dia>` explicitly, or rough the boundary with a larger cutter first."),
                            );
                        }
                    }
                    if let (Some(cont), Some(tdia)) = (
                        prog.contours.get(bname),
                        cur_tdia_opt,
                    ) {
                        let stock_poly_opt = if op.kind == "pocket" {
                            crate::adaptive_mill::resolve_setup_stock_polygon_2d(prog, setup, None)
                        } else {
                            None
                        };
                        let stock_box_here = if op.kind == "pocket" {
                            crate::adaptive_mill::resolve_setup_stock_box_2d(prog, setup, None)
                        } else {
                            None
                        };
                        let lw_here = q_val(op.fields.get("leave_wall"), &[Dimension::Length]).unwrap_or(0.0);
                        let open_edges = if op.kind == "pocket" {
                            stock_box_here
                                .map(|st| {
                                    crate::adaptive_mill::resolve_open_pocket_edges_with_poly(
                                        op,
                                        cont,
                                        &op.transform,
                                        st,
                                        stock_poly_opt.as_deref(),
                                        tdia,
                                        lw_here,
                                    )
                                })
                                .unwrap_or_default()
                        } else {
                            crate::adaptive_mill::OpenEdges::default()
                        };
                        // Shop-floor safety guard (`CNC-M16`): when an open `pocket` operates on
                        // `stock { form: polygon }`, verify that at least one unblocked open side
                        // offers a valid open-air plunge point clearing the actual stock polygon by
                        // `>= tool_radius` (warn if walls/jaws force an entry plunge into polygon stock).
                        if op.kind == "pocket" && open_edges.any() {
                            if let (Some(st), Some(spoly)) = (stock_box_here, stock_poly_opt.as_deref()) {
                                let tr = tdia * 0.5;
                                let keep = tr + lw_here;
                                let open_ext = tr + crate::adaptive_mill::OPEN_SIDE_EXTRA_MARGIN_MM;
                                let z_top_p = q_val(op.fields.get("z_top"), &[Dimension::Length]).unwrap_or(0.0);
                                let z_bot_p = q_val(op.fields.get("z_bottom"), &[Dimension::Length])
                                    .or_else(|| {
                                        q_val(op.fields.get("depth"), &[Dimension::Length])
                                            .map(|d| z_top_p - d.abs())
                                    })
                                    .unwrap_or(-10.0);
                                let jaw_top_z = q_val(setup.workholding.get("jaw_top_z"), &[Dimension::Length]);
                                let mut eff_open = open_edges;
                                if let Some(jtz) = jaw_top_z {
                                    if z_bot_p <= jtz + 0.5 {
                                        eff_open.pos_y = false;
                                        eff_open.neg_y = false;
                                    }
                                }
                                if eff_open.any() {
                                    let mut has_clear_air_plunge = false;
                                    let probe_point_ok = |pt: (f64, f64)| -> bool {
                                        crate::adaptive_mill::stock_polygon_outside_clearance(pt, spoly)
                                            >= tr - 1e-3
                                            && crate::adaptive_mill::open_pocket_signed_dist_with_poly(
                                                pt,
                                                cont,
                                                &op.transform,
                                                st,
                                                Some(spoly),
                                                eff_open,
                                                tdia,
                                            )
                                            .is_some_and(|sd| sd >= keep - 1e-3)
                                    };
                                    if let Some(cpoly) = contour_to_polygon(cont) {
                                        let wpts: Vec<(f64, f64)> = cpoly
                                            .into_iter()
                                            .map(|(x, y)| op.transform.apply_xy(x, y))
                                            .collect();
                                        if let Some((bx0, bx1, by0, by1)) = polygon_bounds(&wpts) {
                                            let n_samples = 24usize;
                                            if eff_open.neg_x {
                                                let x = st.x_min - open_ext;
                                                for i in 0..=n_samples {
                                                    let y = (by0 - open_ext)
                                                        + ((by1 - by0 + 2.0 * open_ext) * (i as f64))
                                                            / (n_samples as f64);
                                                    if probe_point_ok((x, y)) {
                                                        has_clear_air_plunge = true;
                                                        break;
                                                    }
                                                }
                                            }
                                            if !has_clear_air_plunge && eff_open.pos_x {
                                                let x = st.x_max + open_ext;
                                                for i in 0..=n_samples {
                                                    let y = (by0 - open_ext)
                                                        + ((by1 - by0 + 2.0 * open_ext) * (i as f64))
                                                            / (n_samples as f64);
                                                    if probe_point_ok((x, y)) {
                                                        has_clear_air_plunge = true;
                                                        break;
                                                    }
                                                }
                                            }
                                            if !has_clear_air_plunge && eff_open.neg_y {
                                                let y = st.y_min - open_ext;
                                                for i in 0..=n_samples {
                                                    let x = (bx0 - open_ext)
                                                        + ((bx1 - bx0 + 2.0 * open_ext) * (i as f64))
                                                            / (n_samples as f64);
                                                    if probe_point_ok((x, y)) {
                                                        has_clear_air_plunge = true;
                                                        break;
                                                    }
                                                }
                                            }
                                            if !has_clear_air_plunge && eff_open.pos_y {
                                                let y = st.y_max + open_ext;
                                                for i in 0..=n_samples {
                                                    let x = (bx0 - open_ext)
                                                        + ((bx1 - bx0 + 2.0 * open_ext) * (i as f64))
                                                            / (n_samples as f64);
                                                    if probe_point_ok((x, y)) {
                                                        has_clear_air_plunge = true;
                                                        break;
                                                    }
                                                }
                                            }
                                        }
                                    }
                                    if !has_clear_air_plunge {
                                        report.add_warning(
                                            "CNC-M16",
                                            "open_pocket_plunge_intersects_stock",
                                            format!(
                                                "Open pocket '{bname}' has no unobstructed open-air plunge position clearing the `stock` polygon by >= tool radius ({:.2}mm); entry will fall back to helical ramping inside the pocket.",
                                                tr
                                            ),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            Some("Extend the open pocket boundary past the sloped/polygon stock edge by at least `tool_radius + 2mm` (or verify `open_sides` / `jaw_top_z` leave an unobstructed open stock edge)."),
                                        );
                                    }
                                }
                            }
                        }
                        if !open_edges.any() {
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
                        } else if let Some(poly) = contour_to_polygon(cont) {
                            let wpts: Vec<(f64, f64)> = poly.into_iter().map(|(x, y)| op.transform.apply_xy(x, y)).collect();
                            if let Some((bx0, bx1, by0, by1)) = polygon_bounds(&wpts) {
                                let closed_x_span = (!open_edges.neg_x && !open_edges.pos_x).then_some(bx1 - bx0);
                                let closed_y_span = (!open_edges.neg_y && !open_edges.pos_y).then_some(by1 - by0);
                                let closed_min = match (closed_x_span, closed_y_span) {
                                    (Some(a), Some(b)) => Some(a.min(b)),
                                    (Some(a), None) => Some(a),
                                    (None, Some(b)) => Some(b),
                                    (None, None) => None,
                                };
                                if let Some(min_span) = closed_min {
                                    if tdia >= min_span - 1e-6 {
                                        report.add_error(
                                            "CNC-M10",
                                            "mill_pocket_tool_fit",
                                            format!("Cutter '{tool_name}' (Ø{tdia}mm) does not fit between closed walls of open pocket '{bname}' (closed span {min_span}mm)."),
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
                    // Bug #20: Reject islands larger than pocket or leaving zero cutter room
                    validate_pocket_islands_clearance(op, prog, Some(setup), tool_name, tool, s_title, st_title, report);
                }

                if matches!(
                    op.kind.as_str(),
                    "pocket" | "rest_pocket" | "profile_inside" | "level_rough" | "slot"
                ) {
                    if let (Some(bname), Some(tdia)) = (
                        op.fields
                            .get("boundary")
                            .or_else(|| op.fields.get("contour"))
                            .and_then(EvalVal::as_str),
                        q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]),
                    ) {
                        roughed_boundaries
                            .entry(bname.to_string())
                            .or_default()
                            .push(tdia);
                    }
                }

                if op.kind == "slot" {
                    // Bug #20: Reject oversize slot cutter
                    validate_slot_cutter_fit(op, prog, tool_name, tool, s_title, st_title, report);
                }
                if op.kind == "engrave" {
                    crate::engrave_tslot::validate_engrave_op(
                        op, prog, tool_name, tool, s_title, st_title, report,
                    );
                }
                if op.kind == "t_slot" {
                    crate::engrave_tslot::validate_tslot_op(
                        op,
                        prog,
                        setup,
                        tool_name,
                        tool,
                        &drilled_holes,
                        &circular_pockets,
                        s_title,
                        st_title,
                        report,
                    );
                }

                if matches!(
                    op.kind.as_str(),
                    "profile_outside"
                        | "profile_inside"
                        | "edge_break"
                        | "engrave"
                        | "pocket"
                        | "rest_pocket"
                        | "level_rough"
                        | "face_mill"
                        | "surface_finish"
                ) {
                    if let Some(ov) = op.fields.get("order") {
                        let valid_order = ov.as_str().is_some_and(|s| {
                            matches!(s.to_ascii_lowercase().as_str(), "auto" | "shortest" | "strict")
                        });
                        if !valid_order {
                            report.add_error(
                                "CNC-U04",
                                "invalid_contour_order",
                                format!(
                                    "Operation '{}' has unknown order '{}'. Expected 'auto' or 'strict'.",
                                    op.kind,
                                    ov.as_str().unwrap_or("<non-string>")
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Use 'order: auto' (shortest-travel contour sequencing) or 'order: strict' (preserve exact written order)."),
                            );
                        }
                    }
                }

                if matches!(op.kind.as_str(), "spot_drill" | "drill" | "countersink" | "ream" | "bore" | "circle_mill" | "tap" | "thread_mill") {
                    if let Some(ov) = op.fields.get("order") {
                        let valid_order = ov.as_str().is_some_and(|s| {
                            matches!(s.to_ascii_lowercase().as_str(), "auto" | "shortest" | "strict")
                        });
                        if !valid_order {
                            report.add_error(
                                "CNC-U04",
                                "invalid_hole_order",
                                format!(
                                    "Operation '{}' has unknown order '{}'. Expected 'auto' or 'strict'.",
                                    op.kind,
                                    ov.as_str().unwrap_or("<non-string>")
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Use 'order: auto' (shortest-path routing) or 'order: strict' (preserve exact written order)."),
                            );
                        }
                    }
                    if op.kind == "drill" {
                        if let Err(msg) = crate::cycle_opt::parse_peck_mode_val(op.fields.get("peck_mode")) {
                            report.add_error(
                                "CNC-U04",
                                "invalid_peck_mode",
                                format!("Operation 'drill' has invalid peck_mode: {msg}"),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Use 'peck_mode: chip_break' (G73) or 'peck_mode: full_retract' (G83), or omit for automatic selection."),
                            );
                        }
                    }
                    let pts = resolve_op_points(op, prog);
                    for (px, py) in &pts {
                        for (cname, czone) in &active_clamps {
                            if czone.contains_xy_with_margin(*px, *py, visual_margin_mm) {
                                report.add_error(
                                    "CNC-M06",
                                    "mill_clamp_collision",
                                    format!("Operation '{}' at ({px}mm, {py}mm) collides with active clamp '{cname}'.", op.kind),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Insert a 'clamp_swap' step to move the clamp before cutting this zone."),
                                );
                            } else if let Some(sz_top) = czone.stud_z_top() {
                                if let Some(stud_margin) = crate::workholding_stages::effective_radial_margin(
                                    tool,
                                    eff_z_bot,
                                    sz_top,
                                    visual_margin_mm,
                                ) {
                                    if czone.stud_contains_xy_with_margin(*px, *py, stud_margin) {
                                        report.add_error(
                                            "CNC-M06",
                                            "mill_clamp_collision",
                                            format!("Operation '{}' at ({px}mm, {py}mm) collides with protruding stud on active clamp '{cname}' (stud_z_top={sz_top:.1}mm).", op.kind),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            Some("Insert a 'clamp_swap' step, shorten the clamp stud, or use a longer-reach toolholder."),
                                        );
                                    }
                                }
                            }
                        }
                    }

                    if op.kind == "spot_drill" {
                        let sd_tdia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(10.0);
                        let sd_angle = q_val(tool.get("angle"), &[Dimension::Angle]).unwrap_or(90.0);
                        let sd_tip_dia = q_val(tool.get("tip_dia"), &[Dimension::Length, Dimension::Diameter])
                            .or_else(|| {
                                q_val(tool.get("tip_rad"), &[Dimension::Length, Dimension::Radius])
                                    .map(|r| 2.0 * r)
                            })
                            .unwrap_or(0.0);
                        let sd_ttype = tool.get("type").and_then(EvalVal::as_str).unwrap_or("");
                        let sd_dep = depth_f.unwrap_or(0.0);
                        if sd_dep > 0.0 {
                            let h_cone = crate::cutting_physics::spot_drill_cone_height_mm(
                                sd_tdia,
                                sd_angle,
                                sd_tip_dia,
                            );
                            if sd_ttype == "spot_drill" && h_cone > 0.0 && sd_dep > h_cone + 0.02 {
                                let safe_dep = 0.88 * h_cone;
                                let hint = format!(
                                    "For '{tool_name}' (Ø{sd_tdia:.1}mm × {sd_angle:.0}°, h_cone={h_cone:.2}mm), command depth <= {safe_dep:.2}mm (or omit `depth` for Auto web-relief sizing) so the unrelieved cylindrical margin never enters solid stock."
                                );
                                report.add_error(
                                    "CNC-M16",
                                    "spot_drill_depth_exceeds_cone",
                                    format!(
                                        "Spot drill '{tool_name}' (Ø{sd_tdia:.1}mm × {sd_angle:.0}°) commands depth={sd_dep:.2}mm, exceeding physical cutting cone height h_cone={h_cone:.2}mm by {:.2}mm — unrelieved cylindrical body has zero radial clearance and will rub/fracture in solid stock.",
                                        sd_dep - h_cone
                                    ),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some(&hint),
                                );
                            } else if sd_ttype == "spot_drill" && h_cone > 0.0 && sd_dep > 0.90 * h_cone {
                                let safe_dep = 0.85 * h_cone;
                                let hint = format!(
                                    "Reduce spot_drill depth to <= {safe_dep:.2}mm (or omit `depth` for Auto web-relief sizing) to leave shoulder clearance below the Ø{sd_tdia:.1}mm cylindrical margin."
                                );
                                report.add_warning(
                                    "CNC-M16",
                                    "spot_drill_near_full_cone",
                                    format!(
                                        "Spot drill '{tool_name}' (Ø{sd_tdia:.1}mm × {sd_angle:.0}°) commands depth={sd_dep:.2}mm ({:.0}% of h_cone={h_cone:.2}mm) — almost zero shoulder margin before the unrelieved cylindrical shank rubs in solid stock.",
                                        (sd_dep / h_cone) * 100.0
                                    ),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some(&hint),
                                );
                            }
                            let spot_dia = (sd_tip_dia + 2.0 * sd_dep * (sd_angle.to_radians() * 0.5).tan()).min(sd_tdia);
                            for (px, py) in &pts {
                                let key = ((*px * 100.0).round() as i64, (*py * 100.0).round() as i64);
                                spotted_holes.insert(key, (spot_dia, sd_angle, sd_dep, tool_name.to_string()));
                            }
                        }
                    } else if op.kind == "drill" {
                        if let Err(bad) = parse_depth_ref(op.fields.get("depth_ref")) {
                            report.add_error(
                                "CNC-M16",
                                "invalid_depth_ref",
                                format!(
                                    "Operation 'drill' has unknown depth_ref '{bad}'. Expected 'full_dia' or 'tip'."
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Use 'depth_ref: full_dia' (adds drill point cone height) or 'depth_ref: tip' (exact tip depth)."),
                            );
                        }
                        let tdia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(0.0);
                        let tool_type = tool.get("type").and_then(EvalVal::as_str).unwrap_or("");
                        let is_udrill_m3 = crate::process_health::is_udrill_type(tool_type);
                        let tip_angle = if is_udrill_m3 {
                            180.0
                        } else {
                            q_val(tool.get("angle"), &[Dimension::Angle]).unwrap_or(118.0)
                        };
                        let explicit_dref = resolve_explicit_depth_ref(op, tool);
                        let cone_mm = drill_point_cone_mm(tdia, tip_angle);
                        let htop = z_top.unwrap_or(0.0);
                        let hdep = depth_f.unwrap_or(0.0);
                        let eff_tip_depth = if tool_type == "twist_drill"
                            && explicit_dref == Some(LatheDepthRef::FullDia)
                        {
                            hdep + cone_mm
                        } else {
                            hdep
                        };
                        let actual_tip_z = htop - eff_tip_depth;
                        let cone_tip_z = if explicit_dref == Some(LatheDepthRef::Tip) {
                            htop - hdep
                        } else {
                            htop - hdep - cone_mm
                        };
                        let worst_tip_z = actual_tip_z.min(cone_tip_z);
                        // Limitation #5: Hard `max_drill_tip_z` guard (op-level overrides setup.safety)
                        let max_tip_limit = q_val(op.fields.get("max_drill_tip_z"), &[Dimension::Length])
                            .or_else(|| q_val(setup.safety.get("max_drill_tip_z"), &[Dimension::Length]));
                        if let Some(limit_z) = max_tip_limit {
                            if worst_tip_z < limit_z - 1e-6 {
                                report.add_error(
                                    "CNC-M04",
                                    "drill_tip_exceeds_max_z",
                                    format!(
                                        "Drill tip reaches Z={worst_tip_z:.3}mm (programmed Z={:.3}mm with Ø{tdia:.2}mm {tip_angle:.0}° point cone={cone_mm:.3}mm), exceeding max_drill_tip_z limit Z={limit_z:.2}mm.",
                                        htop - hdep
                                    ),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Reduce drill depth, use `depth_ref: tip`, or raise stock on taller parallels/risers before adjusting `max_drill_tip_z`."),
                                );
                            }
                        }
                        let mut warned_breakthrough = false;
                        // Issue #45 Bug #3: Exact XY + Z collision check against modeled under-part parallels/risers
                        if !under_supports.is_empty() {
                            let dr_r = (tdia * 0.5 - 0.05).max(0.0);
                            let op_stage_filter = multistage_cfg
                                .as_ref()
                                .map(|cfg| crate::workholding_stages::parse_op_stage_filter(op, cfg).0);
                            'sup_drill: for sup in &under_supports {
                                if let (Some(ref sname), Some(ref cfg), Some(ref flt)) =
                                    (&sup.stage_name, &multistage_cfg, &op_stage_filter)
                                {
                                    let active_for_op = cfg.stages.iter().enumerate().any(|(i, st)| {
                                        st.name.trim().eq_ignore_ascii_case(sname.trim())
                                            && flt.allowed.get(i).copied().unwrap_or(true)
                                    });
                                    if !active_for_op {
                                        continue;
                                    }
                                }
                                if worst_tip_z >= sup.z_top - 0.05 {
                                    continue;
                                }
                                for &(px, py) in &pts {
                                    let sdx = if px < sup.x_min { sup.x_min - px } else if px > sup.x_max { px - sup.x_max } else { 0.0 };
                                    let sdy = if py < sup.y_min { sup.y_min - py } else if py > sup.y_max { py - sup.y_max } else { 0.0 };
                                    if sdx.hypot(sdy) <= dr_r {
                                        warned_breakthrough = true;
                                        report.add_error(
                                            "CNC-M06",
                                            "mill_parallel_riser_collision",
                                            format!(
                                                "Drill tip reaches Z={worst_tip_z:.2}mm at ({px:.1}, {py:.1})mm, colliding {:.2}mm into under-part support '{}' (top Z={:.2}mm).",
                                                sup.z_top - worst_tip_z, sup.name, sup.z_top
                                            ),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            Some("Reposition parallels/risers clear of through-hole exit coordinates or reduce drill depth."),
                                        );
                                        break 'sup_drill;
                                    }
                                }
                            }
                        }
                        if let Some(ptz) = parallels_top_z {
                            if htop - eff_tip_depth < ptz {
                                warned_breakthrough = true;
                                report.add_warning(
                                    "CNC-M04",
                                    "mill_through_hole_clearance",
                                    format!(
                                        "Drill reaches Z={:.2}mm (point tip Z={cone_tip_z:.2}mm with {tip_angle:.0}° cone={cone_mm:.2}mm, below parallels Z={ptz:.2}mm); confirm parallels clear hole exits.",
                                        htop - eff_tip_depth
                                    ),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Verify vise parallels are positioned clear of all through-hole exit coordinates."),
                                );
                            } else if cone_tip_z < ptz - 1e-6 {
                                warned_breakthrough = true;
                                report.add_warning(
                                    "CNC-M04",
                                    "mill_drill_cone_breakthrough",
                                    format!(
                                        "Drill point cone breaks through parallels: programmed depth Z={:.2}mm stops above parallels Z={ptz:.2}mm, but Ø{tdia:.2}mm {tip_angle:.0}° drill tip cone ({cone_mm:.2}mm) punches through to Z={cone_tip_z:.2}mm.",
                                        htop - hdep
                                    ),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Position parallels clear of the hole exit or reduce drill depth to account for the drill point cone."),
                                );
                            }
                        }
                        // Limitation #5: Stock-bottom breakthrough warning even when `parallels_top_z` is omitted
                        if !warned_breakthrough {
                            let stock_h_opt = part_thickness.or_else(|| {
                                if let Some(EvalVal::Tuple(v)) = prog.stock.get("size") {
                                    v.get(2).and_then(EvalVal::as_qty).map(|q| q.value)
                                } else {
                                    None
                                }
                            });
                            if let Some(sh) = stock_h_opt.filter(|&h| h > 0.5) {
                                let stock_bot_z = -sh;
                                // Require breakthrough > 0.05mm so flush-bottom trig overhangs
                                // (e.g. 0.004mm rounding on 118° cone) don't emit a bogus "by 0.00mm" warning.
                                if worst_tip_z < stock_bot_z - 0.05 {
                                    let protrude = stock_bot_z - worst_tip_z;
                                    report.add_warning(
                                        "CNC-M04",
                                        "drill_stock_bottom_breakthrough",
                                        format!(
                                            "Drill tip reaches Z={worst_tip_z:.3}mm (programmed Z={:.3}mm + Ø{tdia:.2}mm {tip_angle:.0}° cone={cone_mm:.3}mm), breaking through stock bottom Z={stock_bot_z:.2}mm by {protrude:.2}mm — verify parallels/table clearance.",
                                            htop - hdep
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Verify fixture/table clearance below the raw stock bottom or set `max_drill_tip_z` to enforce a hard Z floor."),
                                    );
                                }
                            }
                        }
                        let mut warned_spot_dia = false;
                        let mut warned_spot_angle = false;
                        let mut warned_udrill_prior = false;
                        let mut warned_oversized_pilot = false;
                        let mut warned_mill_scale_entry = false;
                        let is_gummy_mild_m3 = crate::turning_geom::is_low_carbon_gummy_steel(&prog.material);
                        let is_hss_sub = matches!(
                            crate::process_health::tool_substrate_class(tool),
                            "hss" | "hss_oxide" | "hss_co"
                        );
                        if is_udrill_m3 {
                            validate_udrill_common_safety(
                                op,
                                tool_name,
                                tool,
                                eff_tip_depth,
                                "CNC-M14",
                                s_title,
                                st_title,
                                report,
                            );
                        }
                        for (px, py) in pts {
                            let key = ((px * 100.0).round() as i64, (py * 100.0).round() as i64);
                            if is_udrill_m3 {
                                let has_prior_spot = spotted_holes.contains_key(&key);
                                let has_prior_pilot = drilled_holes
                                    .get(&key)
                                    .is_some_and(|&(prev_d, _, _)| tdia > 0.5 && prev_d < tdia - 0.05);
                                if !warned_udrill_prior && (has_prior_spot || has_prior_pilot) {
                                    warned_udrill_prior = true;
                                    report.add_warning(
                                        "CNC-M14",
                                        "udrill_prior_spot_or_pilot",
                                        format!(
                                            "Indexable U-drill '{tool_name}' at ({px:.2}mm, {py:.2}mm) runs after a prior spot_drill/center_drill or smaller pilot drill — pre-spotting or pilot drilling causes severe radial deflection and indexable insert fracture."
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Remove the prior spot_drill/pilot drill at U-drill hole coordinates and start directly on a flat solid face."),
                                    );
                                }
                            } else {
                                if !warned_oversized_pilot {
                                    if let Some(&(prev_d, prev_dep, _)) = drilled_holes.get(&key) {
                                        if prev_dep > 0.5 && tdia > 0.5 && prev_d < tdia - 0.05 && prev_d > 0.35 * tdia {
                                            // If the user explicitly provided BOTH a >=20% derated RPM AND a gentle
                                            // peck (<= 0.30×D or `peck_mode: chip_break`), they have already mitigated
                                            // piloted corner chatter (e.g. Issue #43 Ø6.5 -> Ø9.0 @ S230 F22 Q1.2).
                                            let is_auto_speed = op
                                                .fields
                                                .get("_auto_speed")
                                                .and_then(EvalVal::as_bool)
                                                == Some(true);
                                            let explicit_derated_rpm = !is_auto_speed
                                                && op.fields.get("speed").and_then(EvalVal::as_qty).is_some_and(|sp| {
                                                    let (_vc_min, vc_max) = crate::process_health::mill_vc_window_for(
                                                        &prog.material,
                                                        "drill",
                                                        Some(tool),
                                                        crate::process_health::is_tsc_coolant(op, Some(tool)),
                                                    );
                                                    let max_rpm = (1000.0 * vc_max) / (std::f64::consts::PI * tdia.max(0.5));
                                                    let prog_rpm = match sp.dimension {
                                                        Dimension::SpindleSpeed => sp.value,
                                                        Dimension::SurfaceSpeed => (1000.0 * sp.value) / (std::f64::consts::PI * tdia.max(0.5)),
                                                        _ => max_rpm,
                                                    };
                                                    prog_rpm <= max_rpm * 0.85 + 1e-3
                                                });
                                            let gentle_peck = q_val(op.fields.get("peck"), &[Dimension::Length])
                                                .is_some_and(|q| q <= 0.30 * tdia + 1e-3)
                                                || op.fields.get("peck_mode").and_then(EvalVal::as_str) == Some("chip_break");
                                            if !(explicit_derated_rpm && gentle_peck) {
                                                warned_oversized_pilot = true;
                                                let pct = (prev_d / tdia) * 100.0;
                                                let rec_pilot = (tdia * 0.30 * 10.0).floor() / 10.0;
                                                report.add_warning(
                                                    "CNC-M16",
                                                    "drill_oversized_pilot_chatter",
                                                    format!(
                                                        "Twist drill '{tool_name}' (Ø{tdia:.1}mm) counter-drills over prior Ø{prev_d:.1}mm pilot ({pct:.0}% of D > 35% chisel web) at ({px:.2}mm, {py:.2}mm) — chisel edge floats in air, causing severe outer-corner chatter and chipping."
                                                    ),
                                                    Some(op.span),
                                                    Some(s_title),
                                                    Some(st_title),
                                                    Some(&format!(
                                                        "Open the hole with `bore` using an end mill, or keep pilot drill <= Ø{rec_pilot:.1}mm (<= 30% of D) with chip-break pecks (`peck_mode: chip_break`)."
                                                    )),
                                                );
                                            }
                                        }
                                    }
                                }
                                if !warned_mill_scale_entry
                                    && is_gummy_mild_m3
                                    && is_hss_sub
                                    && tip_angle <= 125.0
                                    && htop >= -0.05
                                    && !spotted_holes.contains_key(&key)
                                    && !drilled_holes.contains_key(&key)
                                {
                                    warned_mill_scale_entry = true;
                                    report.add_warning(
                                        "CNC-M14",
                                        "unspotted_hss_mill_scale_entry",
                                        format!(
                                            "Unspotted {tip_angle:.0}° HSS drill '{tool_name}' enters raw hot-rolled {} top surface directly at ({px:.2}mm, {py:.2}mm) — black mill scale (~50 HRC) causes drill walk and premature outer-corner wear.",
                                            prog.material
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Add a `spot_drill` (or `face_mill` off the mill scale, or use a 135°–140° split-point drill / helical `bore`)."),
                                    );
                                }
                                if let Some((spot_dia, spot_angle, spot_dep, spot_tool)) = spotted_holes.get(&key) {
                                // For tapped holes, spotting up to tap_major + 1.2mm is an intentional 45-deg thread lead-in chamfer.
                                let max_ok_spot_dia = tapped_hole_major
                                    .get(&key)
                                    .map(|&maj| maj + 1.2)
                                    .unwrap_or(tdia - 0.05);
                                if !warned_spot_dia && *spot_dia >= max_ok_spot_dia {
                                    warned_spot_dia = true;
                                    report.add_warning(
                                        "CNC-M14",
                                        "spot_dia_exceeds_drill_dia",
                                        format!(
                                            "Spot drill '{spot_tool}' produces Ø{spot_dia:.2}mm cone at top face (depth {spot_dep:.2}mm × {spot_angle:.0}°), which meets/exceeds following Ø{tdia:.2}mm drill '{tool_name}'."
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Reduce spot_drill depth so computed spot diameter stays below the following drill diameter (unless an intentional top chamfer is desired)."),
                                    );
                                }
                                if !warned_spot_angle && setup_mat_env.work_hardening && *spot_angle < tip_angle - 1.0 {
                                    warned_spot_angle = true;
                                    report.add_warning(
                                        "CNC-M14",
                                        "spot_angle_sharper_than_drill",
                                        format!(
                                            "Spot drill '{spot_tool}' ({spot_angle:.0}°) is sharper than following drill '{tool_name}' ({tip_angle:.0}°) in work-hardening {}; outer corners of the drill will engage first and may chip or burn.",
                                            setup_mat_env.name
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Use a spot drill with point angle >= the following twist drill angle (e.g. 120°/140° spot drill for 118°/135° twist drills), or skip spotting for split-point carbide drills."),
                                    );
                                }
                            }
                            }
                            drilled_holes
                                .entry(key)
                                .and_modify(|e| {
                                    if tdia >= e.0 {
                                        *e = (tdia, eff_tip_depth, tip_angle);
                                    }
                                })
                                .or_insert((tdia, eff_tip_depth, tip_angle));
                        }
                    } else if op.kind == "thread_mill" {
                        crate::thread_mill::validate_thread_mill_op(
                            op,
                            prog,
                            tool_name,
                            tool,
                            &pts,
                            eff_z_top,
                            cut_depth,
                            &drilled_holes,
                            &circular_pockets,
                            s_title,
                            st_title,
                            report,
                        );
                    } else if op.kind == "countersink" && is_orbital_countersink_op(op, tool) {
                        // Validate orbital countersink cone geometry, bevel capacity, and floor/wall clearance
                        let first_pilot_dia = pts.first().and_then(|&(px, py)| {
                            let key = ((px * 100.0).round() as i64, (py * 100.0).round() as i64);
                            drilled_holes.get(&key).map(|&(d, _, _)| d)
                        });
                        if let Some(g) = resolve_orbital_countersink_geom(op, tool, first_pilot_dia, &prog.material) {
                            let major_dia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(10.0);
                            let tip_dia = q_val(tool.get("tip_dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(0.0);
                            if g.chamfer_axial > g.max_bevel + 1e-4 {
                                report.add_error(
                                    "CNC-M15",
                                    "mill_chamfer_exceeds_bevel",
                                    format!(
                                        "Orbital countersink Ø{:.2}mm on Ø{:.2}mm hole (bevel {:.2}mm) exceeds cutting bevel capacity ({:.2}mm) of '{tool_name}' (Ø{major_dia:.1}mm, tip Ø{tip_dia:.1}mm, {:.0}°).",
                                        g.csk_dia, g.hole_dia, g.chamfer_axial, g.max_bevel, g.angle_deg
                                    ),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Use a larger-diameter chamfer/countersink mill or reduce target `dia`."),
                                );
                            }
                            let res = turning_geom::evaluate_chamfer_cone_clearance(
                                g.z_top,
                                g.chamfer_axial,
                                g.tip_offset,
                                tip_dia,
                                major_dia,
                                g.angle_deg,
                                parallels_top_z,
                                if g.hole_dia > 0.1 { Some(g.hole_dia) } else { None },
                            );
                            if res.floor_penetration_mm > 1e-3 {
                                if let Some(ptz) = parallels_top_z {
                                    report.add_error(
                                        "CNC-M15",
                                        "mill_chamfer_tip_floor_collision",
                                        format!(
                                            "Orbital countersink '{tool_name}' tip reaches Z={:.2}mm, colliding {:.2}mm into parallels top at Z={ptz:.2}mm.",
                                            res.tip_z_mm, res.floor_penetration_mm
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Reduce `tip_offset` or verify parallels clear the hole openings."),
                                    );
                                }
                            }
                            if res.wall_penetration_mm > 1e-3 {
                                report.add_error(
                                    "CNC-M15",
                                    "mill_chamfer_wall_collision",
                                    format!(
                                        "Orbital countersink '{tool_name}' upper cone (Ø{major_dia:.1}mm) collides {:.2}mm with opposite wall of Ø{:.2}mm pilot hole.",
                                        res.wall_penetration_mm, g.hole_dia
                                    ),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Use a smaller-diameter chamfer mill so its upper cone clears inside the pilot hole."),
                                );
                            }
                        }
                    } else if is_helical_bore_op(op, tool) {
                        if let Some(bg) = resolve_helical_bore_geom(op, tool) {
                            if bg.bore_dia <= bg.tool_dia + 1e-4 {
                                report.add_error(
                                    "CNC-M01",
                                    "mill_bore_tool_too_large",
                                    format!(
                                        "Operation '{}' target bore Ø{:.2}mm must be strictly larger than end mill '{tool_name}' diameter (Ø{:.2}mm).",
                                        op.kind, bg.bore_dia, bg.tool_dia
                                    ),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Use an end mill smaller than the target bore diameter (typically <= 75% of bore dia)."),
                                );
                            }
                            if bg.leave_wall > 0.0 && bg.bore_dia - 2.0 * bg.leave_wall <= bg.tool_dia + 1e-4 {
                                report.add_error(
                                    "CNC-M01",
                                    "mill_bore_leave_wall_too_large",
                                    format!(
                                        "Operation '{}' leave_wall ({:.2}mm) leaves roughing bore Ø{:.2}mm <= tool '{tool_name}' Ø{:.2}mm.",
                                        op.kind, bg.leave_wall, bg.bore_dia - 2.0 * bg.leave_wall, bg.tool_dia
                                    ),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Reduce `leave_wall` or use a smaller-diameter end mill."),
                                );
                            }
                            if let Some(pd) = bg.pilot_dia {
                                if pd > bg.bore_dia + 1e-4 {
                                    report.add_error(
                                        "CNC-M01",
                                        "mill_bore_pilot_exceeds_dia",
                                        format!(
                                            "Operation '{}' pilot_dia (Ø{pd:.2}mm) exceeds target bore dia (Ø{:.2}mm).",
                                            op.kind, bg.bore_dia
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Verify `pilot_dia` <= target `dia`."),
                                    );
                                }
                            }
                            let center_cutting = tool.get("center_cutting").and_then(EvalVal::as_bool).unwrap_or(true);
                            for (px, py) in &pts {
                                let key = ((*px * 100.0).round() as i64, (*py * 100.0).round() as i64);
                                let has_pilot = bg.pilot_dia.is_some_and(|pd| pd >= bg.tool_dia - 0.1)
                                    || drilled_holes.get(&key).is_some_and(|&(pd, _, _)| pd >= bg.tool_dia - 0.1);
                                if !center_cutting && !has_pilot {
                                    report.add_error(
                                        "CNC-M02",
                                        "mill_non_center_cutting_bore",
                                        format!(
                                            "Helical '{}' with non-center-cutting tool '{tool_name}' at ({px:.2}mm, {py:.2}mm) requires a pre-drilled pilot hole >= Ø{:.2}mm.",
                                            op.kind, bg.tool_dia
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Pre-drill a pilot hole or use a center-cutting end mill."),
                                    );
                                }
                                drilled_holes
                                    .entry(key)
                                    .and_modify(|e| {
                                        if bg.bore_dia >= e.0 {
                                            *e = (bg.bore_dia, bg.depth.max(e.1), 180.0);
                                        }
                                    })
                                    .or_insert((bg.bore_dia, bg.depth, 180.0));
                            }
                        }
                    } else if matches!(op.kind.as_str(), "tap" | "ream" | "bore") {
                        for (px, py) in pts {
                            let key = ((px * 100.0).round() as i64, (py * 100.0).round() as i64);
                            let Some(&(pilot_dia, pilot_depth, pilot_angle)) = drilled_holes.get(&key) else {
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
                                validate_tap_feed_vs_pitch(op, tool, "CNC-M02", s_title, st_title, report);
                                let spec = op
                                    .fields
                                    .get("spec")
                                    .or_else(|| tool.get("spec"))
                                    .and_then(EvalVal::as_str)
                                    .unwrap_or("");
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
                                    let z_tap_bot = eff_z_top - tap_depth;
                                    report.attach_last_location(DiagnosticLocation {
                                        setup_index: None,
                                        x: px + datum_frame.shift_x,
                                        y: py + datum_frame.shift_y,
                                        z: z_tap_bot,
                                        dia: Some(pilot_dia),
                                        overlay_kind: Some("tap_cone".into()),
                                        short_label: Some("CNC-M03 · Tap depth > hole".into()),
                                        wedge_rz: None,
                                        profile_rz: None,
                                        angle_cue: None,
                                        radius_mm: Some(pilot_dia * 0.5),
                                        z_span: Some([eff_z_top - req_hole, eff_z_top - pilot_depth]),
                                        ..Default::default()
                                    });
                                }
                                let prev_diag_len = report.diagnostics.len();
                                check_tap_blind_bottoming(
                                    op,
                                    tool,
                                    pilot_dia,
                                    pilot_depth,
                                    pilot_angle,
                                    tap_depth,
                                    "CNC-M11",
                                    &format!("at ({px:.1}mm, {py:.1}mm)"),
                                    s_title,
                                    st_title,
                                    report,
                                );
                                if report.diagnostics.len() > prev_diag_len {
                                    let cone_h = drill_point_cone_mm(pilot_dia, pilot_angle);
                                    let z_hole_bot = eff_z_top - pilot_depth;
                                    report.attach_last_location(DiagnosticLocation {
                                        setup_index: None,
                                        x: px + datum_frame.shift_x,
                                        y: py + datum_frame.shift_y,
                                        z: z_hole_bot + cone_h * 0.5,
                                        dia: Some(pilot_dia),
                                        overlay_kind: Some("tap_cone".into()),
                                        short_label: Some("CNC-M11 · Tap bottoms in cone".into()),
                                        wedge_rz: None,
                                        profile_rz: None,
                                        angle_cue: None,
                                        radius_mm: Some(pilot_dia * 0.5),
                                        z_span: Some([z_hole_bot, z_hole_bot + cone_h]),
                                        ..Default::default()
                                    });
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
                    left_depth_mm: cur_left_depth.max(depth_mm),
                    right_depth_mm: cur_right_depth.max(depth_mm),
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
                    left_depth_mm: sz,
                    right_depth_mm: sz,
                    removed_top_alw: cur_removed_top_alw,
                },
            );
        }
        validate_sibling_boss_clearance(prog, setup, report);
    }
}

/// CNC-M25: Check exact world-space minimum edge-to-edge gap between every pair of sibling
/// bosses in a multi-contour `profile_outside` group (`>= 2` contours).
/// If `min_gap < min_tool_dia + 2 * leave_wall - 0.02`, emit a blocking `CNC-M25` diagnostic
/// naming both bosses, the exact gap, and the required cutter clearance.
pub(crate) fn validate_sibling_boss_clearance(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    report: &mut ValidationReport,
) {
    let s_title = setup.title.as_str();
    for step in &setup.steps {
        let st_title = step.title.as_str();
        let mut groups: Vec<(String, Vec<&ExpandedOp>)> = Vec::new();
        let mut group_idx: HashMap<String, usize> = HashMap::new();

        for op in &step.ops {
            if op.kind != "profile_outside" {
                continue;
            }
            if op.fields.get("_mt_invalid").and_then(EvalVal::as_bool) == Some(true) {
                continue;
            }
            let (sides_all, _) = crate::adaptive_mill::parse_profile_outside_sides_mask(op);
            if !sides_all {
                continue;
            }
            let Some(gid) = op.fields.get("_mc_group_id").and_then(EvalVal::as_str) else {
                continue;
            };
            if let Some(&idx) = group_idx.get(gid) {
                groups[idx].1.push(op);
            } else {
                let idx = groups.len();
                group_idx.insert(gid.to_string(), idx);
                groups.push((gid.to_string(), vec![op]));
            }
        }

        for (_gid, ops) in groups {
            if ops.len() < 2 {
                continue;
            }
            let mut bosses: Vec<(&str, &ExpandedOp, &EvaluatedContour)> = Vec::new();
            let mut seen_names: std::collections::HashSet<&str> = std::collections::HashSet::new();
            for op in &ops {
                if let Some(cname) = op.fields.get("contour").and_then(EvalVal::as_str) {
                    if seen_names.insert(cname) {
                        if let Some(cont) = prog.contours.get(cname) {
                            bosses.push((cname, *op, cont));
                        }
                    }
                }
            }
            if bosses.len() < 2 {
                continue;
            }

            // Resolve smallest cutter diameter for this group
            let mut min_tool_dia: Option<(f64, String)> = None;
            for &(_, op, _) in &bosses {
                if let Some(tname) = op.fields.get("tool").and_then(EvalVal::as_str) {
                    if let Some(tf) = prog.tools.get(tname) {
                        if let Some(d) = q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter]) {
                            if min_tool_dia.as_ref().is_none_or(|(md, _)| d < *md) {
                                min_tool_dia = Some((d, tname.to_string()));
                            }
                        }
                    }
                }
            }
            let Some((tdia, tool_label)) = min_tool_dia else {
                continue;
            };
            let leave_w = q_val(bosses[0].1.fields.get("leave_wall"), &[Dimension::Length])
                .unwrap_or(0.0)
                .max(0.0);
            let z_top = q_val(bosses[0].1.fields.get("z_top"), &[Dimension::Length]).unwrap_or(0.0);
            let required_gap = tdia + 2.0 * leave_w;

            for i in 0..bosses.len() {
                for j in (i + 1)..bosses.len() {
                    let (name_i, op_i, cont_i) = bosses[i];
                    let (name_j, op_j, cont_j) = bosses[j];
                    if let Some((min_gap, (mid_x, mid_y))) =
                        crate::geom2d::min_contour_gap_mm(cont_i, &op_i.transform, cont_j, &op_j.transform)
                    {
                        if min_gap < required_gap - 0.02 {
                            let max_fit_dia = (min_gap - 2.0 * leave_w).max(0.0);
                            report.add_error(
                                "CNC-M25",
                                "mill_sibling_boss_clearance",
                                format!(
                                    "Insufficient clearance between sibling bosses '{name_i}' and '{name_j}': exact gap is {min_gap:.2}mm, but tool '{tool_label}' requires {required_gap:.2}mm (Ø{tdia:.1}mm + 2×{leave_w:.2}mm leave_wall)."
                                ),
                                Some(op_i.span),
                                Some(s_title),
                                Some(st_title),
                                Some(&format!(
                                    "Use a smaller endmill (<= Ø{max_fit_dia:.1}mm) or switch to a multi-tool pool (`tools: [{tool_label}, finish_small], finish: true`) so the larger tool clears outside and the smaller tool clears the {min_gap:.2}mm inter-boss channel."
                                )),
                            );
                            report.attach_last_location(crate::diagnostics::DiagnosticLocation {
                                setup_index: Some(setup.index),
                                x: mid_x,
                                y: mid_y,
                                z: z_top,
                                overlay_kind: Some("zone_ring".into()),
                                radius_mm: Some((tdia * 0.5).max(1.0)),
                                short_label: Some(format!(
                                    "CNC-M25 · Boss gap {min_gap:.1}mm < {required_gap:.1}mm"
                                )),
                                ..Default::default()
                            });
                        }
                    }
                }
            }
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

fn validate_clamp_stud_kwargs(
    kwargs: &HashMap<String, EvalVal>,
    clamp_label: &str,
    span: Option<crate::diagnostics::SourceSpan>,
    setup_title: Option<&str>,
    step_title: Option<&str>,
    report: &mut ValidationReport,
) {
    let z_top = q_val(kwargs.get("z_top"), &[Dimension::Length]).unwrap_or(16.0);
    if let Some(szt) = kwargs.get("stud_z_top") {
        if let Some(sz) = check_qty_unit_and_sign(
            szt,
            &[Dimension::Length],
            SignRule::Any,
            &format!("{clamp_label}.stud_z_top"),
            span,
            setup_title,
            step_title,
            report,
        ) {
            if sz < z_top - 1e-6 {
                report.add_error(
                    "CNC-M06",
                    "invalid_clamp_geometry",
                    format!(
                        "{clamp_label} stud_z_top ({sz:.1}mm) must be >= clamp z_top ({z_top:.1}mm)."
                    ),
                    span,
                    setup_title,
                    step_title,
                    Some("Set `stud_z_top` to the top Z height of the protruding threaded stud / flange nut (at or above `z_top`)."),
                );
            }
        }
    }
    if let Some(so) = kwargs.get("stud_offset") {
        check_qty_unit_and_sign(
            so,
            &[Dimension::Length],
            SignRule::NonNeg,
            &format!("{clamp_label}.stud_offset"),
            span,
            setup_title,
            step_title,
            report,
        );
    }
    if let Some(sd) = kwargs.get("stud_dia") {
        check_qty_unit_and_sign(
            sd,
            &[Dimension::Length, Dimension::Diameter],
            SignRule::Positive,
            &format!("{clamp_label}.stud_dia"),
            span,
            setup_title,
            step_title,
            report,
        );
    }
}

fn validate_under_support_list_val(
    val: &EvalVal,
    field_label: &str,
    span: Option<crate::diagnostics::SourceSpan>,
    setup_title: Option<&str>,
    report: &mut ValidationReport,
) {
    let EvalVal::List(items) = val else {
        report.add_error(
            "CNC-M06",
            "invalid_under_support_geometry",
            format!("Field '{field_label}' must be a list of riser(...), parallel(...), or support(...) entries."),
            span,
            setup_title,
            None,
            Some("Example: `risers: [riser(name: \"center_base\", center: (0mm, 0mm), size: (265mm, 250mm), z_top: -20mm, height: 25mm)]`."),
        );
        return;
    };
    for (idx, it) in items.iter().enumerate() {
        let EvalVal::Call { name, kwargs, .. } = it else {
            report.add_error(
                "CNC-M06",
                "invalid_under_support_geometry",
                format!("{field_label}[{idx}] must be a riser(...), parallel(...), support(...), block(...), or jack(...) entry."),
                span,
                setup_title,
                None,
                None,
            );
            continue;
        };
        if !matches!(
            name.as_str(),
            "parallel" | "riser" | "support" | "block" | "jack"
        ) {
            report.add_error(
                "CNC-M06",
                "invalid_under_support_geometry",
                format!("{field_label}[{idx}] uses unknown support call '{name}'. Expected riser(...), parallel(...), support(...), block(...), or jack(...)."),
                span,
                setup_title,
                None,
                None,
            );
            continue;
        }
        let sname = kwargs
            .get("name")
            .and_then(EvalVal::as_str)
            .map(str::to_owned)
            .unwrap_or_else(|| format!("{name}_{}", idx + 1));
        let lbl = format!("{field_label} '{sname}'");
        if let Some(zt) = kwargs.get("z_top") {
            check_qty_unit_and_sign(zt, &[Dimension::Length], SignRule::Any, &format!("{lbl}.z_top"), span, setup_title, None, report);
        }
        if let Some(ht) = kwargs.get("height") {
            if check_qty_unit_and_sign(ht, &[Dimension::Length], SignRule::Positive, &format!("{lbl}.height"), span, setup_title, None, report).is_none() {
                report.add_error(
                    "CNC-M06",
                    "invalid_under_support_geometry",
                    format!("{lbl} height must be a strictly positive length in mm."),
                    span,
                    setup_title,
                    None,
                    Some("Specify a positive support height (e.g. `height: 25mm`)."),
                );
            }
        }
        if let Some(center) = kwargs.get("center") {
            match center {
                EvalVal::Tuple(t) if t.len() >= 2 => {
                    check_qty_unit_and_sign(&t[0], &[Dimension::Length], SignRule::Any, &format!("{lbl}.center.x"), span, setup_title, None, report);
                    check_qty_unit_and_sign(&t[1], &[Dimension::Length], SignRule::Any, &format!("{lbl}.center.y"), span, setup_title, None, report);
                }
                _ => {
                    report.add_error(
                        "CNC-M06",
                        "invalid_under_support_geometry",
                        format!("{lbl} center must be an (X mm, Y mm) tuple."),
                        span,
                        setup_title,
                        None,
                        None,
                    );
                }
            }
        } else {
            if let Some(xv) = kwargs.get("x") {
                check_qty_unit_and_sign(xv, &[Dimension::Length], SignRule::Any, &format!("{lbl}.x"), span, setup_title, None, report);
            }
            if let Some(yv) = kwargs.get("y") {
                check_qty_unit_and_sign(yv, &[Dimension::Length], SignRule::Any, &format!("{lbl}.y"), span, setup_title, None, report);
            }
        }
        if let Some(sz) = kwargs.get("size") {
            match sz {
                EvalVal::Tuple(t) if t.len() >= 2 => {
                    let sx = check_qty_unit_and_sign(&t[0], &[Dimension::Length], SignRule::Positive, &format!("{lbl}.size.x"), span, setup_title, None, report);
                    let sy = check_qty_unit_and_sign(&t[1], &[Dimension::Length], SignRule::Positive, &format!("{lbl}.size.y"), span, setup_title, None, report);
                    if sx.is_none() || sy.is_none() {
                        report.add_error(
                            "CNC-M06",
                            "invalid_under_support_geometry",
                            format!("{lbl} size must specify strictly positive (X mm, Y mm) dimensions."),
                            span,
                            setup_title,
                            None,
                            Some("Use positive width and depth for every under-support (e.g. `size: (265mm, 250mm)`)."),
                        );
                    }
                }
                _ => {
                    report.add_error(
                        "CNC-M06",
                        "invalid_under_support_geometry",
                        format!("{lbl} size must be a strictly positive (X mm, Y mm) tuple."),
                        span,
                        setup_title,
                        None,
                        None,
                    );
                }
            }
        } else {
            let w_opt = kwargs.get("width").and_then(|v| {
                check_qty_unit_and_sign(v, &[Dimension::Length], SignRule::Positive, &format!("{lbl}.width"), span, setup_title, None, report)
            });
            let d_opt = kwargs.get("length").or_else(|| kwargs.get("depth")).and_then(|v| {
                check_qty_unit_and_sign(v, &[Dimension::Length], SignRule::Positive, &format!("{lbl}.depth"), span, setup_title, None, report)
            });
            if w_opt.is_none() || d_opt.is_none() {
                report.add_error(
                    "CNC-M06",
                    "invalid_under_support_geometry",
                    format!("{lbl} must specify strictly positive `size: (X mm, Y mm)` (or `width:` and `length:`/`depth:`)."),
                    span,
                    setup_title,
                    None,
                    Some("Add e.g. `size: (265mm, 250mm)`."),
                );
            }
        }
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
                    let stud = crate::workholding_stages::parse_clamp_eval(it, idx)
                        .and_then(|c| c.stud_keepout_box());
                    if let Some(poly_val) = kwargs.get("polygon").or_else(|| kwargs.get("points")) {
                        let verts = parse_eval_vertices(Some(poly_val), kwargs.get("bulges"));
                        let pts = tessellate_loop(&verts, DEFAULT_ARC_SEGS);
                        if let (true, Some(z_top)) = (pts.len() >= 3, zt) {
                            out.insert(cname, ClampZone::Polygon { pts, z_top, stud });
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
                        let hx = sx.abs() / 2.0;
                        let hy = sy.abs() / 2.0;
                        out.insert(
                            cname,
                            ClampZone::Box {
                                x_min: cx - hx,
                                x_max: cx + hx,
                                y_min: cy - hy,
                                y_max: cy + hy,
                                z_top,
                                stud,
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

fn flatten_at_eval_val(val: &EvalVal, prog: &ExpandedProgram, out: &mut Vec<(f64, f64)>) {
    match val {
        EvalVal::Ident(name) | EvalVal::Str(name) => {
            if let Some(pts) = prog.points.get(name) {
                out.extend_from_slice(pts);
            }
        }
        EvalVal::Tuple(t) if t.len() == 2 => {
            if let (Some(x), Some(y)) = (t[0].as_qty(), t[1].as_qty()) {
                out.push((x.value, y.value));
            }
        }
        EvalVal::List(items) => {
            for it in items {
                flatten_at_eval_val(it, prog, out);
            }
        }
        _ => {}
    }
}

pub fn resolve_op_points(op: &ExpandedOp, prog: &ExpandedProgram) -> Vec<(f64, f64)> {
    let mut raw = Vec::new();
    if let Some(av) = op.fields.get("at") {
        flatten_at_eval_val(av, prog, &mut raw);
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
            let od = q_val(
                prog.stock.get("od").or_else(|| prog.stock.get("dia")),
                &[Dimension::Length, Dimension::Diameter],
            )
            .unwrap_or(0.0);
            let id = q_val(
                prog.stock
                    .get("id")
                    .or_else(|| prog.stock.get("pre_bore"))
                    .or_else(|| prog.stock.get("bore")),
                &[Dimension::Length, Dimension::Diameter],
            )
            .unwrap_or(-1.0);
            let len = q_val(prog.stock.get("length"), &[Dimension::Length])
                .or_else(|| q_val(prog.stock.get("height"), &[Dimension::Length]))
                .or_else(|| q_val(prog.stock.get("stick_out"), &[Dimension::Length]))
                .or_else(|| q_val(prog.stock.get("len"), &[Dimension::Length]))
                .unwrap_or(0.0);
            if od <= 0.0 || id < 0.0 || id >= od {
                report.add_error(
                    "CNC-5X04",
                    "invalid_tube_stock",
                    format!("Tube stock requires 0 <= id/pre_bore < od/dia (got id={id:.2}mm, od={od:.2}mm)."),
                    None,
                    None,
                    None,
                    Some("Set `id` (or `pre_bore`) strictly smaller than `od` (or `dia`), e.g. `od: 90mm, id: 50mm`."),
                );
            }
            if len <= 0.0 {
                report.add_error(
                    "CNC-5X04",
                    "invalid_tube_stock",
                    "Tube stock requires a positive `length`, `height`, or `stick_out`.",
                    None,
                    None,
                    None,
                    None,
                );
            }
        }
        "revolved" | "revolved_blank" | "turned_blank" | "stepped_cylinder" | "stepped_bar" => {
            let prof_name = prog
                .stock
                .get("profile")
                .or_else(|| prog.stock.get("od_profile"))
                .and_then(EvalVal::as_str);
            match prof_name {
                None => {
                    report.add_error(
                        "CNC-U14",
                        "invalid_revolved_stock",
                        "Revolved blank stock requires `profile: <name>` (or `od_profile: <name>`) referencing a declared OD profile.",
                        None,
                        None,
                        None,
                        Some("Declare a `profile shaft_od (side: od) { ... }` block and reference it with `stock { form: revolved, axis: x, profile: shaft_od }`."),
                    );
                }
                Some(pn) if !prog.profiles.contains_key(pn) => {
                    report.add_error(
                        "CNC-U14",
                        "unknown_revolved_stock_profile",
                        format!("Revolved stock references unknown profile '{pn}'."),
                        None,
                        None,
                        None,
                        Some("Declare `profile {pn} (side: od) { ... }` in the program."),
                    );
                }
                Some(pn) => {
                    if let Some(bn) = prog
                        .stock
                        .get("bore_profile")
                        .or_else(|| prog.stock.get("id_profile"))
                        .and_then(EvalVal::as_str)
                    {
                        if !prog.profiles.contains_key(bn) {
                            report.add_error(
                                "CNC-U14",
                                "unknown_revolved_stock_profile",
                                format!("Revolved stock references unknown bore_profile '{bn}'."),
                                None,
                                None,
                                None,
                                None,
                            );
                        }
                    }
                    if turning_geom::extract_revolved_stock(prog).is_none() {
                        report.add_error(
                            "CNC-U14",
                            "invalid_revolved_stock",
                            format!("Revolved stock profile '{pn}' has degenerate or zero axial length / diameter."),
                            None,
                            None,
                            None,
                            None,
                        );
                    }
                }
            }
            if let Some(ax) = prog.stock.get("axis").and_then(EvalVal::as_str) {
                if !matches!(ax.to_ascii_lowercase().as_str(), "x" | "y" | "z") {
                    report.add_error(
                        "CNC-U14",
                        "invalid_revolved_stock_axis",
                        format!("Invalid revolved stock axis '{ax}'. Expected 'x', 'y', or 'z'."),
                        None,
                        None,
                        None,
                        None,
                    );
                }
            }
        }
        "round_blank" | "plate_blank" | "disc" | "flange_blank" => {
            let od = q_val(
                prog.stock.get("dia").or_else(|| prog.stock.get("od")),
                &[Dimension::Length, Dimension::Diameter],
            )
            .unwrap_or(0.0);
            let id = q_val(
                prog.stock
                    .get("id")
                    .or_else(|| prog.stock.get("pre_bore"))
                    .or_else(|| prog.stock.get("bore")),
                &[Dimension::Length, Dimension::Diameter],
            )
            .unwrap_or(0.0);
            let thick = q_val(prog.stock.get("thickness"), &[Dimension::Length])
                .or_else(|| q_val(prog.stock.get("length"), &[Dimension::Length]))
                .or_else(|| q_val(prog.stock.get("stick_out"), &[Dimension::Length]))
                .or_else(|| q_val(prog.stock.get("height"), &[Dimension::Length]))
                .or_else(|| q_val(prog.stock.get("len"), &[Dimension::Length]))
                .unwrap_or(0.0);
            if od <= 0.0 || thick <= 0.0 {
                report.add_error(
                    "CNC-5X04",
                    "invalid_round_blank_stock",
                    format!("Round blank / disc stock requires positive `dia`/`od` and `thickness`/`length`/`stick_out` (got dia={od:.2}mm, thickness={thick:.2}mm)."),
                    None,
                    None,
                    None,
                    Some("Specify e.g. `stock { form: round_blank, dia: 140mm, thickness: 25mm }`."),
                );
            }
            if id < 0.0 || (od > 0.0 && id >= od) {
                report.add_error(
                    "CNC-5X04",
                    "invalid_round_blank_stock",
                    format!("Round blank / disc stock optional bore/id ({id:.2}mm) must be >= 0 and strictly smaller than outer diameter ({od:.2}mm)."),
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
        "hex_bar" => {
            let af = q_val(prog.stock.get("across_flats"), &[Dimension::Length, Dimension::Diameter]);
            let ac = q_val(prog.stock.get("across_corners"), &[Dimension::Length, Dimension::Diameter]);
            let dia = q_val(prog.stock.get("dia"), &[Dimension::Length, Dimension::Diameter])
                .or_else(|| q_val(prog.stock.get("od"), &[Dimension::Length, Dimension::Diameter]));
            let has_pos = af.is_some_and(|v| v > 0.0)
                || ac.is_some_and(|v| v > 0.0)
                || dia.is_some_and(|v| v > 0.0);
            if !has_pos {
                report.add_error(
                    "CNC-U00",
                    "invalid_hex_bar_stock",
                    "Hex bar stock (`form: hex_bar`) requires a positive `across_flats` (or `across_corners` / `dia`).",
                    None,
                    None,
                    None,
                    Some("Specify `across_flats: 32mm` (primary machinist spec) or `across_corners: 36.95mm`."),
                );
            }
            if let (Some(af_mm), Some(ac_mm)) = (af.filter(|&v| v > 0.0), ac.filter(|&v| v > 0.0)) {
                let expected_ac = turning_geom::hex_across_corners_from_af(af_mm);
                let diff = (ac_mm - expected_ac).abs();
                if diff > 0.2 {
                    report.add_error(
                        "CNC-U00",
                        "hex_bar_dimension_mismatch",
                        format!(
                            "Hex bar stock dimensions are geometrically inconsistent: across_flats={af_mm:.2}mm implies across_corners={expected_ac:.2}mm, but across_corners={ac_mm:.2}mm (mismatch {diff:.2}mm > 0.20mm)."
                        ),
                        None,
                        None,
                        None,
                        Some("Omit `across_corners` so ClearNC computes exact AC = (2/sqrt(3)) * AF, or match exact hex geometry."),
                    );
                }
            }
        }
        "block" | "rectangular_block" => {
            if !prog.stock.contains_key("from_program") {
                match prog.stock.get("size") {
                    Some(EvalVal::Tuple(t)) if t.len() == 3 => {}
                    Some(_) => {
                        report.add_error(
                            "CNC-U00",
                            "invalid_block_stock_size",
                            "Block stock `size` must be a 3-tuple `(width, depth, height)` (e.g. `size: (100mm, 80mm, 25mm)`).",
                            crate::expander::field_span(&prog.stock, "size"),
                            None,
                            None,
                            Some("Provide all three X, Y, Z stock dimensions: `stock { form: block, size: (100mm, 80mm, 25mm) }`."),
                        );
                    }
                    None => {
                        report.add_error(
                            "CNC-U00",
                            "missing_block_stock_size",
                            format!("Block stock (`form: {form}`) requires `size: (X, Y, Z)`."),
                            crate::expander::field_span(&prog.stock, "form"),
                            None,
                            None,
                            Some("Write `stock { form: block, size: (100mm, 80mm, 25mm) }`."),
                        );
                    }
                }
            }
        }
        "" | "round_bar" | "bar" | "round" | "disk"
        | "tubular" | "pipe" | "hollow_bar" | "polygon" | "extruded" => {}
        other => {
            const VALID_FORMS: &[&str] = &[
                "block", "plate_blank", "dovetail_block", "polygon",
                "round_bar", "cylinder", "round_blank", "tube", "hex_bar", "revolved",
            ];
            let near = closest_allowed_keys(other, VALID_FORMS, 2);
            let hint = if matches!(other, "billet" | "plate" | "cube" | "box" | "sheet") {
                "Use `form: block` (or `form: plate_blank`) with `size: (X, Y, Z)`.".to_string()
            } else if !near.is_empty() {
                format!("Did you mean `form: {}`? Valid stock forms: {}.", near[0], VALID_FORMS.join(", "))
            } else {
                format!("Valid stock forms: {}.", VALID_FORMS.join(", "))
            };
            report.add_error(
                "CNC-U00",
                "unknown_stock_form",
                format!("Unknown stock form '{other}'."),
                crate::expander::field_span(&prog.stock, "form"),
                None,
                None,
                Some(&hint),
            );
        }
    }
}

fn validate_hex_bar_workholding(
    stock_spec: &turning_geom::TurningStockSpec,
    setup: &ExpandedSetup,
    s_title: &str,
    report: &mut ValidationReport,
) {
    if !stock_spec.is_hex_bar {
        return;
    }
    for ck_key in ["chuck", "main_chuck"] {
        if let Some(ck) = setup.workholding.get(ck_key).and_then(EvalVal::as_str) {
            match ck {
                "collet" | "collet_chuck" | "collet_5c" | "collet_er32" => {
                    report.add_warning(
                        "CNC-L13",
                        "hex_bar_round_collet",
                        format!(
                            "Hex bar stock (AF {:.1}mm) is held in standard round collet '{ck}'. A round collet cannot properly grip 6 hex flats — use `collet_hex` or a 3-jaw chuck (`hard_3jaw` / `soft_3jaw`).",
                            stock_spec.across_flats_mm
                        ),
                        Some(setup.span),
                        Some(s_title),
                        None,
                        Some("Use `collet_hex` or a 3-jaw chuck (`hard_3jaw`, `soft_3jaw`, `three_jaw_hard`, `three_jaw_soft`)."),
                    );
                }
                "4jaw" | "four_jaw" | "hard_4jaw" | "chuck_4jaw" => {
                    report.add_warning(
                        "CNC-L13",
                        "hex_bar_four_jaw_chuck",
                        format!(
                            "Hex bar stock (AF {:.1}mm) is held in 4-jaw chuck '{ck}'. A 4-jaw self-centering chuck cannot center a 6-sided hex bar — use a 3-jaw chuck (`hard_3jaw` / `soft_3jaw`) or `collet_hex`.",
                            stock_spec.across_flats_mm
                        ),
                        Some(setup.span),
                        Some(s_title),
                        None,
                        Some("Use a 3-jaw chuck (`hard_3jaw` / `soft_3jaw`) gripping 3 alternating hex flats, or `collet_hex`."),
                    );
                }
                _ => {}
            }
        }
    }
}

fn validate_mill_check_tool_op(
    op: &ExpandedOp,
    prog: &ExpandedProgram,
    s_title: &str,
    st_title: &str,
    report: &mut ValidationReport,
) {
    validate_op_unknown_keys(op, s_title, st_title, report);
    let tname = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("");
    if tname.is_empty() || !prog.tools.contains_key(tname) {
        report.add_error(
            "CNC-U10",
            "unknown_tool",
            format!("Tool '{tname}' referenced by 'check_tool' is not declared in 'tools'."),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Pass a declared tool name in `check_tool { tool: <tool_name>, mode: breakage }`."),
        );
    }
    if let Some(mv) = op.fields.get("mode") {
        if let Some(m) = mv.as_str() {
            if !matches!(
                m.trim().to_ascii_lowercase().as_str(),
                "breakage" | "length" | "radius" | "length_and_radius"
            ) {
                report.add_error(
                    "CNC-M16",
                    "invalid_check_tool_mode",
                    format!(
                        "Unknown check_tool mode '{m}'. Expected 'breakage', 'length', 'radius', or 'length_and_radius'."
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    None,
                );
            }
        } else {
            report.add_error(
                "CNC-M16",
                "invalid_check_tool_mode",
                "check_tool.mode must be one of 'breakage', 'length', 'radius', or 'length_and_radius'.",
                Some(op.span),
                Some(s_title),
                Some(st_title),
                None,
            );
        }
    }
    if let Some(tv) = op.fields.get("tol") {
        check_qty_unit_and_sign(
            tv,
            &[Dimension::Length],
            SignRule::Positive,
            "check_tool.tol",
            Some(op.span),
            Some(s_title),
            Some(st_title),
            report,
        );
    }
}

fn validate_mill_comp_mode_op(
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    s_title: &str,
    st_title: &str,
    report: &mut ValidationReport,
) {
    if let Some(cm_val) = op.fields.get("comp_mode") {
        if let Err(bad) = parse_mill_comp_mode(Some(cm_val)) {
            report.add_error(
                "CNC-M15",
                "invalid_comp_mode",
                format!(
                    "Operation '{}' has unknown comp_mode '{bad}'. Expected 'cam', 'wear', or 'controller'.",
                    op.kind
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Set comp_mode to 'cam' (default, G40), 'wear' (G41/G42 with D=0.000 start), or 'controller' (nominal contour with G41/G42 Dnn)."),
            );
        }
    }
    if resolve_mill_comp_mode(op, tool) == MillCompMode::Controller {
        let tdia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(0.0);
        let tr = tdia * 0.5;
        if let Some(li) = q_val(op.fields.get("lead_in"), &[Dimension::Length]) {
            if tr > 1e-6 && li <= tr + 1e-6 {
                report.add_error(
                    "CNC-M15",
                    "controller_crc_lead_in_too_small",
                    format!(
                        "Operation '{}' with comp_mode: 'controller' has lead_in ({li:.2}mm) <= cutter radius ({tr:.2}mm) — controller G41/G42 ramp-on will alarm or gouge.",
                        op.kind
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some(&format!(
                        "Increase lead_in above {:.2}mm (recommended >= {:.2}mm), or omit lead_in to let ClearNC auto-generate a safe linear lead-in.",
                        tr,
                        tr + 1.5
                    )),
                );
            }
        }
    }
}

fn validate_mill5(
    prog: &ExpandedProgram,
    machine: Option<&crate::machines::MachineProfile>,
    report: &mut ValidationReport,
) {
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
            "revolved" | "revolved_blank" | "turned_blank" | "stepped_cylinder" | "stepped_bar" => {
                let (sx, sy, sz) = turning_geom::extract_revolved_stock(prog)
                    .map(|r| r.bounding_box_dims())
                    .unwrap_or((100.0, 40.0, 40.0));
                ((sx * 0.5).powi(2) + (sy * 0.5).powi(2) + sz.powi(2)).sqrt()
            }
            "round_blank" | "plate_blank" | "disc" | "flange_blank" => {
                let dia = q_val(
                    prog.stock.get("dia").or_else(|| prog.stock.get("od")),
                    &[Dimension::Length, Dimension::Diameter],
                )
                .unwrap_or(80.0);
                let thick = q_val(prog.stock.get("thickness"), &[Dimension::Length])
                    .or_else(|| q_val(prog.stock.get("length"), &[Dimension::Length]))
                    .or_else(|| q_val(prog.stock.get("stick_out"), &[Dimension::Length]))
                    .or_else(|| q_val(prog.stock.get("height"), &[Dimension::Length]))
                    .unwrap_or(25.0);
                (dia * 0.5).hypot(thick)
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

    let mut published_datums: HashMap<String, DatumFeatureInfo> = HashMap::new();
    let setup_orientations = crate::motion::resolve_setup_orientations(&prog.setups);
    let setup_axes: HashMap<usize, &'static str> = setup_orientations
        .iter()
        .map(|o| (o.setup_index, o.declared_axis))
        .collect();

    for setup in &prog.setups {
        let s_title = setup.title.as_str();
        check_xy_datum(prog, setup, false, report);

        // Rule M10 parity: verify setup.datum.xy_from_datum references an earlier published datum_tag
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

        // Per-work-plane drilled & spotted hole maps: (plane_name, rx, ry)
        let mut drilled_holes: HashMap<(String, i64, i64), (f64, f64, f64)> = HashMap::new();
        let mut spotted_holes_m5: std::collections::HashSet<(String, i64, i64)> =
            std::collections::HashSet::new();
        let mut seen_cutting_op = false;
        let mut seen_precision_by_plane: std::collections::HashSet<String> = std::collections::HashSet::new();
        let mut needs_datum_relocate = false;
        let mut min_faced_z_by_plane: HashMap<String, f64> = HashMap::new();
        let mut unlocked_rotation_by_plane: HashMap<String, &'static str> = HashMap::new();
        let mut cur_setup_datums: HashMap<String, DatumFeatureInfo> = HashMap::new();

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
                    validate_mill5_tilted_travel_envelope(prog, setup, wp, machine, s_title, st_title, report);
                }

                if op.kind == "check_tool" {
                    validate_mill_check_tool_op(op, prog, s_title, st_title, report);
                    continue;
                }

                if op.kind == "probe_adjust" {
                    validate_op_unknown_keys(op, s_title, st_title, report);
                    crate::inprocess_probe::validate_probe_adjust_op(
                        op,
                        prog,
                        setup,
                        None,
                        None,
                        s_title,
                        st_title,
                        report,
                    );
                    continue;
                }

                if op.kind == "locate_datum" {
                    validate_op_unknown_keys(op, s_title, st_title, report);
                    let wp_key = op
                        .work_plane
                        .as_ref()
                        .map(|w| w.name.clone())
                        .unwrap_or_default();
                    if seen_precision_by_plane.contains(&wp_key) {
                        report.add_error(
                            "CNC-M12",
                            "datum_pickup_order_or_probe",
                            "Operation 'locate_datum' must appear before precision cutting operations on the same work plane (only pre-decking 'face_mill' and 'reclamp' may precede it).",
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Move 'locate_datum' before pockets, profiles, holes, or edge breaks on this plane."),
                        );
                    }
                    validate_datum_pickup_method(prog, op, s_title, st_title, report);
                    if let Some(pt_name) = op.fields.get("probe_tool").and_then(EvalVal::as_str) {
                        if !pt_name.is_empty() {
                            match prog.tools.get(pt_name) {
                                None => {
                                    report.add_error(
                                        "CNC-5X14",
                                        "mill5_locate_datum_probe_tool",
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
                                            "CNC-5X14",
                                            "mill5_locate_datum_probe_tool",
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
                    if let Some(tv) = op.fields.get("tol") {
                        check_qty_unit_and_sign(tv, &[Dimension::Length], SignRule::Positive, "locate_datum.tol", Some(op.span), Some(s_title), Some(st_title), report);
                    }

                    let mut datum_refs = Vec::new();
                    collect_datum_refs_from_val(op.fields.get("xy"), &mut datum_refs);
                    collect_datum_refs_from_val(op.fields.get("rotation"), &mut datum_refs);
                    collect_datum_refs_from_val(op.fields.get("z"), &mut datum_refs);
                    collect_datum_refs_from_val(op.fields.get("seed"), &mut datum_refs);
                    let plane_faced_z = min_faced_z_by_plane.get(&wp_key).copied();
                    for tag in &datum_refs {
                        if let Some(info) = published_datums.get(tag) {
                            let same_ax = op.work_plane.is_none()
                                && setup_axes
                                    .get(&info.setup_index)
                                    .is_some_and(|&ax| crate::motion::is_same_axis(ax, &setup.orientation));
                            let opp_ax = op.work_plane.is_none()
                                && setup_axes
                                    .get(&info.setup_index)
                                    .is_some_and(|&ax| crate::motion::is_opposite_axis(ax, &setup.orientation));
                            check_datum_machined_away_by_face_mill(
                                tag,
                                info,
                                plane_faced_z,
                                same_ax,
                                opp_ax,
                                part_thickness,
                                op,
                                s_title,
                                st_title,
                                report,
                            );
                        } else {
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
                    needs_datum_relocate = false;
                    if let Some(reason) = locate_datum_unlocked_rotation_reason(xy_call, rot_call, wh_type) {
                        unlocked_rotation_by_plane.insert(wp_key, reason);
                    } else {
                        unlocked_rotation_by_plane.remove(&wp_key);
                    }
                    continue;
                }

                if op.kind == "reclamp" {
                    validate_op_unknown_keys(op, s_title, st_title, report);
                    let action = op.fields.get("action").and_then(EvalVal::as_str).unwrap_or("");
                    let wp_key = op
                        .work_plane
                        .as_ref()
                        .map(|w| w.name.clone())
                        .unwrap_or_default();
                    let plane_faced_z = min_faced_z_by_plane.get(&wp_key).copied();
                    if let Some(EvalVal::List(seats)) = op.fields.get("seats") {
                        for sv in seats {
                            let mut refs = Vec::new();
                            collect_datum_refs_from_val(Some(sv), &mut refs);
                            for tag in refs {
                                if let Some(info) = published_datums.get(&tag) {
                                    let same_ax = op.work_plane.is_none()
                                        && setup_axes
                                            .get(&info.setup_index)
                                            .is_some_and(|&ax| crate::motion::is_same_axis(ax, &setup.orientation));
                                    let opp_ax = op.work_plane.is_none()
                                        && setup_axes
                                            .get(&info.setup_index)
                                            .is_some_and(|&ax| crate::motion::is_opposite_axis(ax, &setup.orientation));
                                    check_datum_machined_away_by_face_mill(
                                        &tag,
                                        info,
                                        plane_faced_z,
                                        same_ax,
                                        opp_ax,
                                        part_thickness,
                                        op,
                                        s_title,
                                        st_title,
                                        report,
                                    );
                                } else {
                                    report.add_error(
                                        "CNC-M10",
                                        "missing_datum_reference",
                                        format!(
                                            "reclamp seat references feature '{tag}', which was not published by any earlier setup."
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Add datum_tag or datum_tags on the earlier setup feature."),
                                    );
                                }
                            }
                        }
                    }
                    if action != "clamp_swap" {
                        needs_datum_relocate = true;
                        seen_precision_by_plane.clear();
                        unlocked_rotation_by_plane.clear();
                    }
                    continue;
                }

                if op.kind == "datum_pickup" {
                    validate_op_unknown_keys(op, s_title, st_title, report);
                    if seen_cutting_op && !needs_datum_relocate {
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
                    validate_datum_pickup_method(prog, op, s_title, st_title, report);
                    needs_datum_relocate = false;
                    continue;
                }

                if matches!(op.kind.as_str(), "clamp_swap" | "dwell" | "optional_stop") {
                    validate_op_unknown_keys(op, s_title, st_title, report);
                    continue;
                }

                seen_cutting_op = true;
                let op_wp_key = op
                    .work_plane
                    .as_ref()
                    .map(|w| w.name.clone())
                    .unwrap_or_default();
                if op.kind == "face_mill" {
                    let to_z = q_val(op.fields.get("to_z"), &[Dimension::Length]).unwrap_or(0.0);
                    min_faced_z_by_plane
                        .entry(op_wp_key.clone())
                        .and_modify(|prev| *prev = prev.min(to_z))
                        .or_insert(to_z);
                } else {
                    if needs_datum_relocate {
                        report.add_error(
                            "CNC-M12",
                            "reclamp_requires_locate_datum",
                            format!(
                                "Operation '{}' cannot execute after 'reclamp' until a 'locate_datum' step re-establishes X, Y, Z, and Z-rotation.",
                                op.kind
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Insert a 'locate_datum' step after 'reclamp' before precision cutting operations."),
                        );
                    }
                    seen_precision_by_plane.insert(op_wp_key.clone());
                    if let Some(&reason) = unlocked_rotation_by_plane.get(&op_wp_key) {
                        if !op_is_axisymmetric_about_origin(op, prog) {
                            let msg = if reason == "omitted_rotation_on_non_vise" {
                                format!(
                                    "Operation '{}' cuts a non-axisymmetric or off-center feature, but 'locate_datum' omitted 'rotation' on non-vise workholding ('{wh_type}') — Z-rotation is unlocked!",
                                    op.kind
                                )
                            } else {
                                format!(
                                    "Operation '{}' cuts a non-axisymmetric or off-center feature while locate_datum declared 'rotation: none_axisymmetric' (Z-rotation is unlocked!).",
                                    op.kind
                                )
                            };
                            report.add_error(
                                "CNC-M14",
                                "rotation_not_locked",
                                msg,
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Lock Z-rotation via fixed_jaw(...), edge_two_point(...), two_bores(...), dowel_pins(...), or soft_jaw_pocket(...)."),
                            );
                        }
                    }
                }

                if op.fields.get("_mt_invalid").and_then(EvalVal::as_bool) == Some(true)
                    || crate::multi_tool_planner::is_multi_tool_op(op)
                {
                    validate_op_unknown_keys(op, s_title, st_title, report);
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
                validate_common_op(op, prog, tool_name, tool, "mill_5axis", s_title, st_title, report);
                validate_milling_cutting_load(op, setup, prog, tool_name, tool, machine, s_title, st_title, report);
                if matches!(
                    op.kind.as_str(),
                    "profile_outside" | "profile_inside" | "pocket" | "thread_mill"
                ) {
                    validate_mill_comp_mode_op(op, tool, s_title, st_title, report);
                }
                if matches!(op.kind.as_str(), "profile_outside" | "profile_inside") {
                    if let Some(hr_val) = op.fields.get("helix_ramp") {
                        if hr_val.as_bool().is_none() {
                            report.add_error(
                                "CNC-VAL",
                                "invalid_helix_ramp",
                                format!("{} field 'helix_ramp' must be a boolean (true or false).", op.kind),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Use `helix_ramp: true` or `helix_ramp: false`."),
                            );
                        }
                    }
                }
                if op.kind == "edge_break" {
                    validate_chamfer_clearance(op, prog, tool_name, tool, None, None, s_title, st_title, report);
                }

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
                let z_top = q_val(op.fields.get("z_top"), &[Dimension::Length]);
                let z_bot = q_val(op.fields.get("z_bottom"), &[Dimension::Length]);
                let (cut_depth, eff_z_top, eff_z_bot, total_immersion) =
                    compute_op_depth_and_immersion(op, 10.0);
                for (dtag, info) in collect_published_datum_entries(
                    op,
                    prog,
                    tool,
                    setup.index,
                    cut_depth,
                    z_top,
                    z_bot,
                ) {
                    cur_setup_datums.insert(dtag, info);
                }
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

                // Per-plane center-cutting, pocket/slot fit, and drill-before-tap checks
                let wp_key = op.work_plane.as_ref().map(|w| w.name.clone()).unwrap_or_default();
                if matches!(op.kind.as_str(), "pocket" | "rest_pocket" | "slot" | "level_rough") {
                    let cc = tool.get("center_cutting").and_then(EvalVal::as_bool).unwrap_or(true);
                    let entry = match op.fields.get("entry") {
                        Some(EvalVal::Call { name, .. }) => name.as_str(),
                        Some(v) => v.as_str().unwrap_or("plunge"),
                        None => "plunge",
                    };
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
                if matches!(op.kind.as_str(), "pocket" | "rest_pocket") {
                    validate_pocket_islands_clearance(op, prog, None, tool_name, tool, s_title, st_title, report);
                }
                if op.kind == "slot" {
                    validate_slot_cutter_fit(op, prog, tool_name, tool, s_title, st_title, report);
                }
                if matches!(op.kind.as_str(), "spot_drill" | "center_drill") {
                    if op.kind == "spot_drill"
                        && tool.get("type").and_then(EvalVal::as_str) == Some("spot_drill")
                    {
                        let sd_tdia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(10.0);
                        let sd_angle = q_val(tool.get("angle"), &[Dimension::Angle]).unwrap_or(90.0);
                        let sd_tip_dia = q_val(tool.get("tip_dia"), &[Dimension::Length, Dimension::Diameter])
                            .or_else(|| {
                                q_val(tool.get("tip_rad"), &[Dimension::Length, Dimension::Radius])
                                    .map(|r| 2.0 * r)
                            })
                            .unwrap_or(0.0);
                        let sd_dep = q_val(op.fields.get("depth"), &[Dimension::Length])
                            .or_else(|| {
                                match (
                                    q_val(op.fields.get("z_top"), &[Dimension::Length]),
                                    q_val(op.fields.get("z_bottom"), &[Dimension::Length]),
                                ) {
                                    (Some(zt), Some(zb)) if zt > zb => Some(zt - zb),
                                    _ => None,
                                }
                            })
                            .unwrap_or(0.0);
                        let h_cone = crate::cutting_physics::spot_drill_cone_height_mm(
                            sd_tdia,
                            sd_angle,
                            sd_tip_dia,
                        );
                        if h_cone > 0.0 && sd_dep > h_cone + 0.02 {
                            let safe_dep = 0.88 * h_cone;
                            let hint = format!(
                                "For '{tool_name}' (Ø{sd_tdia:.1}mm × {sd_angle:.0}°, h_cone={h_cone:.2}mm), command depth <= {safe_dep:.2}mm (or omit `depth` for Auto web-relief sizing)."
                            );
                            report.add_error(
                                "CNC-M16",
                                "spot_drill_depth_exceeds_cone",
                                format!(
                                    "Spot drill '{tool_name}' (Ø{sd_tdia:.1}mm × {sd_angle:.0}°) commands depth={sd_dep:.2}mm, exceeding physical cutting cone height h_cone={h_cone:.2}mm by {:.2}mm — unrelieved cylindrical body has zero radial clearance and will rub/fracture in solid stock.",
                                    sd_dep - h_cone
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some(&hint),
                            );
                        }
                    }
                    for (x, y) in resolve_op_points(op, prog) {
                        spotted_holes_m5.insert((
                            wp_key.clone(),
                            (x * 100.0).round() as i64,
                            (y * 100.0).round() as i64,
                        ));
                    }
                }
                if op.kind == "drill" {
                    if let Err(bad) = parse_depth_ref(op.fields.get("depth_ref")) {
                        report.add_error(
                            "CNC-M16",
                            "invalid_depth_ref",
                            format!(
                                "Operation 'drill' has unknown depth_ref '{bad}'. Expected 'full_dia' or 'tip'."
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Use 'depth_ref: full_dia' (adds drill point cone height) or 'depth_ref: tip' (exact tip depth)."),
                        );
                    }
                    let tdia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(0.0);
                    let tool_type = tool.get("type").and_then(EvalVal::as_str).unwrap_or("");
                    let is_udrill_m5 = crate::process_health::is_udrill_type(tool_type);
                    let tip_angle = if is_udrill_m5 {
                        180.0
                    } else {
                        q_val(tool.get("angle"), &[Dimension::Angle]).unwrap_or(118.0)
                    };
                    let eff_tip_depth = if tool_type == "twist_drill"
                        && resolve_explicit_depth_ref(op, tool) == Some(LatheDepthRef::FullDia)
                    {
                        cut_depth + drill_point_cone_height_mm(tdia, tip_angle)
                    } else {
                        cut_depth
                    };
                    if is_udrill_m5 {
                        validate_udrill_common_safety(
                            op,
                            tool_name,
                            tool,
                            eff_tip_depth,
                            "CNC-M14",
                            s_title,
                            st_title,
                            report,
                        );
                    }
                    let mut warned_udrill_prior_m5 = false;
                    for (x, y) in resolve_op_points(op, prog) {
                        let key = (wp_key.clone(), (x * 100.0).round() as i64, (y * 100.0).round() as i64);
                        if is_udrill_m5 && !warned_udrill_prior_m5 {
                            let has_spot = spotted_holes_m5.contains(&key);
                            let has_pilot = drilled_holes
                                .get(&key)
                                .is_some_and(|&(prev_d, _, _)| tdia > 0.5 && prev_d < tdia - 0.05);
                            if has_spot || has_pilot {
                                warned_udrill_prior_m5 = true;
                                report.add_warning(
                                    "CNC-M14",
                                    "udrill_prior_spot_or_pilot",
                                    format!(
                                        "Indexable U-drill '{tool_name}' at ({x:.2}mm, {y:.2}mm) on plane '{wp_key}' runs after a prior spot_drill/center_drill or smaller pilot drill — pre-spotting causes severe radial deflection and insert fracture."
                                    ),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Remove the prior spot_drill/pilot drill and start the U-drill directly on a flat solid face."),
                                );
                            }
                        }
                        drilled_holes.insert(key, (tdia, eff_tip_depth, tip_angle));
                    }
                } else if op.kind == "tap" {
                    validate_tap_feed_vs_pitch(op, tool, "CNC-M02", s_title, st_title, report);
                    let spec = op
                        .fields
                        .get("spec")
                        .or_else(|| tool.get("spec"))
                        .and_then(EvalVal::as_str)
                        .unwrap_or("");
                    let lead = tool.get("lead_threads").and_then(EvalVal::as_qty).map(|q| q.value).unwrap_or(2.5);
                    let pitch = parse_iso_metric(spec).map(|(_, p)| p).unwrap_or(1.0);
                    let is_through = op.fields.get("through").and_then(EvalVal::as_bool).unwrap_or(false);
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
                            Some(&(ddia, ddepth, dangle)) => {
                                if let Some((_, p_min, p_max)) = iso_metric_minor_band(spec) {
                                    if ddia < p_min || ddia > p_max {
                                        report.add_error(
                                            "CNC-M02",
                                            "mill_tap_pilot_band",
                                            format!("Tap '{spec}' at ({x:.2}mm, {y:.2}mm) on plane '{wp_key}' has pilot Ø{ddia:.2}mm outside ISO minor-diameter band ({p_min:.2}..{p_max:.2}mm)."),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            None,
                                        );
                                    }
                                }
                                let req = cut_depth + lead * pitch;
                                if !is_through && ddepth + 0.01 < req {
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
                                check_tap_blind_bottoming(
                                    op,
                                    tool,
                                    ddia,
                                    ddepth,
                                    dangle,
                                    cut_depth,
                                    "CNC-M11",
                                    &format!("at ({x:.1}mm, {y:.1}mm) on plane '{wp_key}'"),
                                    s_title,
                                    st_title,
                                    report,
                                );
                            }
                        }
                    }
                }
            }
        }
        for (k, v) in cur_setup_datums {
            published_datums.insert(k, v);
        }
    }
}


fn validate_millturn(
    prog: &ExpandedProgram,
    machine: Option<&crate::machines::MachineProfile>,
    report: &mut ValidationReport,
) {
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

    let stock_spec = turning_geom::resolve_turning_stock(&prog.stock, 50.0);
    let stock_dia = if stock_spec.has_explicit_size {
        Some(stock_spec.envelope_dia_mm)
    } else {
        None
    };
    let stock_bore = q_val(prog.stock.get("pre_bore"), &[Dimension::Length, Dimension::Diameter])
        .or_else(|| q_val(prog.stock.get("id"), &[Dimension::Length, Dimension::Diameter]))
        .or_else(|| q_val(prog.stock.get("bore"), &[Dimension::Length, Dimension::Diameter]))
        .unwrap_or(0.0);

    for setup in &prog.setups {
        let s_title = setup.title.as_str();
        validate_hex_bar_workholding(&stock_spec, setup, s_title, report);
        if let Some(EvalVal::Tuple(items)) = setup.safety.get("safe_index") {
            if items.len() == 2 {
                if let (Some(sd), Some(sid)) = (
                    stock_dia,
                    q_val(Some(&items[0]), &[Dimension::Diameter, Dimension::Length]),
                ) {
                    if sid <= sd {
                        let msg = if stock_spec.is_hex_bar {
                            format!(
                                "safe_index diameter ({sid:.2}mm) must exceed raw hex bar across-corners envelope (Ø{sd:.2}mm, AF {:.2}mm).",
                                stock_spec.across_flats_mm
                            )
                        } else {
                            format!("safe_index diameter ({sid}mm) must exceed raw bar diameter ({sd}mm).")
                        };
                        report.add_error(
                            "CNC-L02",
                            "lathe_safe_index",
                            msg,
                            Some(setup.span),
                            Some(s_title),
                            None,
                            None,
                        );
                    }
                }
            }
        }
        let max_spindle = q_val(setup.safety.get("max_spindle"), &[Dimension::SpindleSpeed]);
        let jaw_face_z = q_val(setup.workholding.get("jaw_face_z"), &[Dimension::Length]);
        let sub_jaw_face_z = q_val(setup.workholding.get("sub_jaw_face_z"), &[Dimension::Length]);
        let jaw_margin = q_val(setup.safety.get("jaw_margin"), &[Dimension::Length]).unwrap_or(2.0);
        let setup_sub_spindle = setup
            .workholding
            .get("sub_spindle")
            .and_then(EvalVal::as_bool)
            .unwrap_or(machine_sub_spindle);

        if let Err(bad) = MillTurnCZero::parse(setup.datum.get("c_zero")) {
            report.add_error(
                "CNC-MT14",
                "invalid_millturn_c_zero",
                format!(
                    "Datum c_zero '{bad}' is invalid. Expected 'hex_flat', 'keyway', 'cross_hole', 'arbitrary', or 'feature'."
                ),
                Some(setup.span),
                Some(s_title),
                None,
                Some("Set `datum { c_zero: hex_flat | keyway | cross_hole | arbitrary | feature }`."),
            );
        }

        let mut current_bore_dia = stock_bore;
        let mut bore_profile = LatheBoreProfile::new(stock_bore);
        let mut turned_od_profile: Option<&EvaluatedProfile> = None;
        let mut prior_relief_zones: Vec<turning_geom::ClearedReliefZone> = Vec::new();
        let mut transferred_to_sub = false;
        let mut drilled_holes: HashMap<(String, i64, i64), (f64, f64, f64)> = HashMap::new();
        let mut spotted_holes_mt: std::collections::HashSet<(String, i64, i64)> =
            std::collections::HashSet::new();
        let mut center_drilled_mt = false;
        let mut last_centerline_drill: Option<(f64, f64, f64)> = None;
        let mut warned_b_axis_gauge: std::collections::HashSet<String> = std::collections::HashSet::new();

        for step in &setup.steps {
            let st_title = step.title.as_str();
            for op in &step.ops {
                if op.kind == "part_transfer" {
                    validate_op_unknown_keys(op, s_title, st_title, report);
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
                    if let Some(swo_val) = op.fields.get("sub_work_offset") {
                        let swo = swo_val.as_str().unwrap_or("").trim();
                        let valid_wo = !swo.is_empty()
                            && (swo.to_ascii_uppercase().starts_with("G5")
                                || swo.to_ascii_uppercase().starts_with("G15"));
                        if !valid_wo {
                            report.add_error(
                                "CNC-MT05",
                                "invalid_sub_work_offset",
                                format!(
                                    "`part_transfer` sub_work_offset '{swo}' is invalid. Expected a work offset such as \"G55\" or \"G56\"."
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Specify `sub_work_offset: \"G55\"` (or \"G56\"..\"G59\")."),
                            );
                        }
                    }
                    if let Err(bad) = parse_c_phase_sync(op.fields.get("c_phase_sync")) {
                        report.add_error(
                            "CNC-MT05",
                            "invalid_c_phase_sync",
                            format!(
                                "`part_transfer` c_phase_sync '{bad}' is invalid. Expected 'auto', true, or false."
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Set `c_phase_sync: auto` (default), `c_phase_sync: true`, or `c_phase_sync: false`."),
                        );
                    }
                    if let Err(bad) = parse_seat_mode(op.fields.get("seat_mode")) {
                        report.add_error(
                            "CNC-MT05",
                            "invalid_seat_mode",
                            format!(
                                "`part_transfer` seat_mode '{bad}' is invalid. Expected 'grip_len' or 'shoulder_seat'."
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Set `seat_mode: grip_len` (default) or `seat_mode: shoulder_seat`."),
                        );
                    }
                    transferred_to_sub = true;
                    continue;
                }

                if op.kind == "bar_stop" {
                    validate_op_unknown_keys(op, s_title, st_title, report);
                    let tname = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("");
                    match prog.tools.get(tname) {
                        None => {
                            report.add_error(
                                "CNC-U10",
                                "unknown_tool",
                                format!("Tool '{tname}' referenced by 'bar_stop' is not declared in 'tools'."),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Declare a bar stop tool (e.g. `tool stop { type: bar_stop }`) in the tools block."),
                            );
                        }
                        Some(tf) => {
                            let tt = tf.get("type").and_then(EvalVal::as_str).unwrap_or("");
                            if tt != "bar_stop" {
                                report.add_warning(
                                    "CNC-L29",
                                    "bar_stop_tool_type",
                                    format!("bar_stop tool '{tname}' has type '{tt}' rather than 'bar_stop'."),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Declare the stop tool with `type: bar_stop`."),
                                );
                            }
                        }
                    }
                    if let Some(zv) = op.fields.get("z") {
                        check_qty_unit_and_sign(zv, &[Dimension::Length], SignRule::Any, "bar_stop.z", Some(op.span), Some(s_title), Some(st_title), report);
                    }
                    if let Some(dv) = op.fields.get("dia") {
                        check_qty_unit_and_sign(dv, &[Dimension::Length, Dimension::Diameter], SignRule::NonNeg, "bar_stop.dia", Some(op.span), Some(s_title), Some(st_title), report);
                    }
                    if let Some(fv) = op.fields.get("feed") {
                        check_qty_unit_and_sign(fv, &[Dimension::FeedPerMin, Dimension::FeedPerRev], SignRule::Positive, "bar_stop.feed", Some(op.span), Some(s_title), Some(st_title), report);
                    }
                    continue;
                }

                if op.kind == "locate_datum" {
                    validate_op_unknown_keys(op, s_title, st_title, report);
                    validate_datum_pickup_method(prog, op, s_title, st_title, report);
                    if let Some(pt_name) = op.fields.get("probe_tool").and_then(EvalVal::as_str) {
                        if !pt_name.is_empty() {
                            match prog.tools.get(pt_name) {
                                None => {
                                    report.add_error(
                                        "CNC-MT12",
                                        "millturn_locate_datum_probe_tool",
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
                                            "CNC-MT12",
                                            "millturn_locate_datum_probe_tool",
                                            format!("locate_datum probe_tool '{pt_name}' has type '{ttype}', expected 'touch_probe'."),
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
                    if let Some(tv) = op.fields.get("tol") {
                        check_qty_unit_and_sign(tv, &[Dimension::Length, Dimension::Angle], SignRule::Positive, "locate_datum.tol", Some(op.span), Some(s_title), Some(st_title), report);
                    }
                    let has_z = op.fields.contains_key("z");
                    let has_c = op.fields.contains_key("c");
                    if !has_z && !has_c {
                        report.add_error(
                            "CNC-MT12",
                            "millturn_locate_datum_requires_z_or_c",
                            "Mill-turn 'locate_datum' requires a `z` clause (`front_face(...)` / `shoulder(...)`) and/or a `c` clause (`flat(...)` / `cross_hole(...)`).",
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Add `z: front_face(...)`, `z: shoulder(...)`, `c: flat(...)`, or `c: cross_hole(...)`."),
                        );
                    }
                    if let Some(zv) = op.fields.get("z") {
                        match zv {
                            EvalVal::Call { name, kwargs, .. } => {
                                let lname = name.to_ascii_lowercase();
                                if !matches!(lname.as_str(), "front_face" | "shoulder") {
                                    report.add_error(
                                        "CNC-MT12",
                                        "millturn_locate_datum_invalid_z",
                                        format!("Mill-turn locate_datum z clause '{name}(...)' is unsupported. Expected 'front_face(...)' or 'shoulder(...)'."),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        None,
                                    );
                                } else {
                                    if let Some(ez) = kwargs.get("expected_z") {
                                        check_qty_unit_and_sign(ez, &[Dimension::Length], SignRule::Any, "locate_datum.z.expected_z", Some(op.span), Some(s_title), Some(st_title), report);
                                    }
                                    if let Some(tv) = kwargs.get("tol") {
                                        check_qty_unit_and_sign(tv, &[Dimension::Length], SignRule::Positive, "locate_datum.z.tol", Some(op.span), Some(s_title), Some(st_title), report);
                                    }
                                    if let Some(dv) = kwargs.get("at_dia") {
                                        check_qty_unit_and_sign(dv, &[Dimension::Length, Dimension::Diameter], SignRule::Positive, "locate_datum.z.at_dia", Some(op.span), Some(s_title), Some(st_title), report);
                                    } else if lname == "shoulder" {
                                        report.add_error(
                                            "CNC-MT12",
                                            "millturn_locate_datum_invalid_z",
                                            "Mill-turn locate_datum `z: shoulder(...)` requires `at_dia`.",
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            Some("Provide `at_dia: <dia>mm` inside `shoulder(...)`."),
                                        );
                                    }
                                }
                            }
                            other => {
                                let s = other.as_str().unwrap_or("").to_ascii_lowercase();
                                if !matches!(s.as_str(), "front_face" | "shoulder") {
                                    report.add_error(
                                        "CNC-MT12",
                                        "millturn_locate_datum_invalid_z",
                                        format!("Mill-turn locate_datum z value '{s}' is unsupported. Expected `front_face(...)` or `shoulder(...)`."),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        None,
                                    );
                                }
                            }
                        }
                    }
                    if let Some(cv) = op.fields.get("c") {
                        match cv {
                            EvalVal::Call { name, kwargs, .. } => {
                                let lname = name.to_ascii_lowercase();
                                if !matches!(lname.as_str(), "flat" | "cross_hole") {
                                    report.add_error(
                                        "CNC-MT12",
                                        "millturn_locate_datum_invalid_c",
                                        format!("Mill-turn locate_datum c clause '{name}(...)' is unsupported. Expected 'flat(...)' or 'cross_hole(...)'."),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Use `c: flat(at_z: ..., expected_c: ...)` or `c: cross_hole(at_z: ..., expected_c: ...)`."),
                                    );
                                } else {
                                    if let Some(az) = kwargs.get("at_z") {
                                        check_qty_unit_and_sign(az, &[Dimension::Length], SignRule::Any, "locate_datum.c.at_z", Some(op.span), Some(s_title), Some(st_title), report);
                                    }
                                    if let Some(ad) = kwargs.get("at_dia") {
                                        check_qty_unit_and_sign(ad, &[Dimension::Length, Dimension::Diameter], SignRule::Positive, "locate_datum.c.at_dia", Some(op.span), Some(s_title), Some(st_title), report);
                                    }
                                    if let Some(ec) = kwargs.get("expected_c") {
                                        check_qty_unit_and_sign(ec, &[Dimension::Angle], SignRule::Any, "locate_datum.c.expected_c", Some(op.span), Some(s_title), Some(st_title), report);
                                    }
                                    if let Some(tv) = kwargs.get("tol") {
                                        check_qty_unit_and_sign(tv, &[Dimension::Angle, Dimension::Length], SignRule::Positive, "locate_datum.c.tol", Some(op.span), Some(s_title), Some(st_title), report);
                                    }
                                }
                            }
                            other => {
                                let s = other.as_str().unwrap_or("").to_ascii_lowercase();
                                if !matches!(s.as_str(), "flat" | "cross_hole") {
                                    report.add_error(
                                        "CNC-MT12",
                                        "millturn_locate_datum_invalid_c",
                                        format!("Mill-turn locate_datum c value '{s}' is unsupported. Expected `flat(...)` or `cross_hole(...)`."),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        None,
                                    );
                                }
                            }
                        }
                    }
                    continue;
                }

                if op.kind == "check_tool" {
                    validate_op_unknown_keys(op, s_title, st_title, report);
                    let tname = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("");
                    if !prog.tools.contains_key(tname) {
                        report.add_error(
                            "CNC-U10",
                            "unknown_tool",
                            format!("Tool '{tname}' referenced by 'check_tool' is not declared in 'tools'."),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            None,
                        );
                    }
                    if let Some(m) = op.fields.get("mode").and_then(EvalVal::as_str) {
                        if !matches!(m, "breakage" | "length" | "radius" | "length_and_radius") {
                            report.add_error(
                                "CNC-L31",
                                "invalid_check_tool_mode",
                                format!("Unknown check_tool mode '{m}'. Expected 'breakage', 'length', 'radius', or 'length_and_radius'."),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Set mode to 'breakage', 'length', 'radius', or 'length_and_radius'."),
                            );
                        }
                    } else if op.fields.contains_key("mode") {
                        report.add_error(
                            "CNC-L31",
                            "invalid_check_tool_mode",
                            "check_tool.mode must be one of 'breakage', 'length', 'radius', or 'length_and_radius'.",
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            None,
                        );
                    }
                    if let Some(tv) = op.fields.get("tol") {
                        check_qty_unit_and_sign(tv, &[Dimension::Length], SignRule::Positive, "check_tool.tol", Some(op.span), Some(s_title), Some(st_title), report);
                    }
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

                if op.fields.get("_mt_invalid").and_then(EvalVal::as_bool) == Some(true)
                    || crate::multi_tool_planner::is_multi_tool_op(op)
                {
                    validate_op_unknown_keys(op, s_title, st_title, report);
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
                let ttype = tool.get("type").and_then(EvalVal::as_str).unwrap_or("");

                // CNC-MT15: Warn if a `mounting: b_axis` tool lacks `gauge_len` when used on tilted work planes / B-axis indexing
                if let Some(ms) = tool.get("mounting").and_then(EvalVal::as_str) {
                    if MillTurnToolMounting::parse(ms) == Ok(MillTurnToolMounting::BAxis)
                        && tool.get("gauge_len").is_none()
                        && (op.work_plane.is_some()
                            || (transferred_to_sub && tool.contains_key("sub_spindle_offset")))
                        && warned_b_axis_gauge.insert(tool_name.to_string())
                    {
                        report.add_warning(
                            "CNC-MT15",
                            "millturn_b_axis_missing_gauge_len",
                            format!(
                                "B-axis tool '{tool_name}' (`mounting: b_axis`) is used on a tilted work plane / B-axis index without `gauge_len`. Pivot-to-tip gauge length is critical for B-axis kinematics and G68.2 / CALL OO88 accuracy."
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Add `gauge_len: <L>mm` (spindle gage line to tool tip) on the B-axis tool declaration."),
                        );
                    }
                }

                // Validate op-level comp_mode and depth_ref in mill_turn
                if matches!(op.kind.as_str(), "turn_finish" | "bore_finish") {
                    if let Some(cm_val) = op.fields.get("comp_mode") {
                        match parse_lathe_comp_mode(Some(cm_val)) {
                            Ok(_) => {}
                            Err(bad) if bad.trim().eq_ignore_ascii_case("wear") => {
                                report.add_error(
                                    "CNC-L27",
                                    "lathe_comp_mode_wear_unsupported",
                                    format!(
                                        "Operation '{}' specifies comp_mode: 'wear', which is not used on turning passes. In turning, 'cam' mode (G40) already allows direct X/Z wear offset adjustments at the controller, while 'controller' mode emits nominal profile coordinates with G41/G42 TNRC.",
                                        op.kind
                                    ),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Use `comp_mode: cam` (default, G40 with X/Z wear offsets) or `comp_mode: controller` (G41/G42 TNRC)."),
                                );
                            }
                            Err(bad) => {
                                report.add_error(
                                    "CNC-L27",
                                    "invalid_comp_mode",
                                    format!(
                                        "Operation '{}' has unknown comp_mode '{bad}'. Expected 'cam' or 'controller'.",
                                        op.kind
                                    ),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Set comp_mode to 'cam' (default) or 'controller'."),
                                );
                            }
                        }
                    }
                    if resolve_lathe_comp_mode(op, tool) == LatheCompMode::Controller {
                        let nr = q_val(tool.get("nose_rad"), &[Dimension::Length]).unwrap_or(0.0);
                        if nr <= 1e-6 {
                            report.add_error(
                                "CNC-L27",
                                "controller_tnrc_missing_nose_rad",
                                format!(
                                    "Operation '{}' uses comp_mode: 'controller' (G41/G42 TNRC), but tool '{tool_name}' has nose_rad <= 0mm.",
                                    op.kind
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Declare a positive `nose_rad` (e.g. `nose_rad: 0.4mm`) on the turning/boring tool."),
                            );
                        }
                    }
                } else if matches!(op.kind.as_str(), "profile_outside" | "profile_inside") {
                    if let Err(bad) = parse_mill_comp_mode(op.fields.get("comp_mode")) {
                        report.add_error(
                            "CNC-MT16",
                            "invalid_comp_mode",
                            format!(
                                "Operation '{}' has unknown comp_mode '{bad}'. Expected 'cam', 'wear', or 'controller'.",
                                op.kind
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Set comp_mode to 'cam' (default), 'wear', or 'controller'."),
                        );
                    }
                }
                if op.kind == "drill" {
                    if let Err(bad) = parse_depth_ref(op.fields.get("depth_ref")) {
                        report.add_error(
                            "CNC-L26",
                            "invalid_depth_ref",
                            format!(
                                "Operation 'drill' has unknown depth_ref '{bad}'. Expected 'full_dia' or 'tip'."
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Use `depth_ref: full_dia` (adds drill cone height) or `depth_ref: tip`."),
                        );
                    }
                }

                // Common op checks: unknown keys, strict tool-type match (CNC-MT04), speed/feed units & positivity,
                // non-negative allowances, unknown contour/island/points, required params, inverted Z
                validate_common_op(op, prog, tool_name, tool, "mill_turn", s_title, st_title, report);
                if MILLTURN_TURN_OPS.contains(&op.kind.as_str()) {
                    validate_turning_cutting_load(op, prog, tool_name, tool, stock_dia, machine, s_title, st_title, report);
                } else {
                    validate_milling_cutting_load(op, setup, prog, tool_name, tool, machine, s_title, st_title, report);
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
                        let expected_side = if op.kind.starts_with("turn_") { "od" } else { "id" };
                        let headstock = if transferred_to_sub {
                            HeadstockSide::Right
                        } else {
                            HeadstockSide::Left
                        };
                        if prof.side == expected_side {
                            let (_, mt_turret, mt_default_mounting) =
                                turning_geom::resolve_lathe_machine_layout(&prog.machine, None);
                            validate_turning_profile_accessibility(
                                op,
                                tool_name,
                                tool,
                                pname,
                                prof,
                                expected_side,
                                headstock,
                                mt_turret,
                                mt_default_mounting,
                                turned_od_profile,
                                0.0,
                                &prior_relief_zones,
                                stock_dia.map(|d| d * 0.5),
                                s_title,
                                st_title,
                                report,
                            );
                        }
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
                        if op.kind.starts_with("turn_") {
                            for pair in prof.segments.windows(2) {
                                let (a, b) = (&pair[0], &pair[1]);
                                if (a.z_mm - b.z_mm).abs() > 1e-6 {
                                    let z_lo = a.z_mm.min(b.z_mm);
                                    let z_hi = a.z_mm.max(b.z_mm);
                                    let min_seg_od = a.dia_mm.min(b.dia_mm);
                                    let max_bore = bore_profile.max_dia_on_range(z_lo, z_hi);
                                    if max_bore > 1e-3 && min_seg_od <= max_bore + 1e-6 {
                                        report.add_error(
                                            "CNC-L09",
                                            "lathe_od_breaks_through_bore",
                                            format!(
                                                "OD profile '{pname}' turns down to Ø{min_seg_od:.2}mm across Z={z_lo:.1}..{z_hi:.1}mm, cutting into existing internal bore Ø{max_bore:.2}mm."
                                            ),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            None,
                                        );
                                        break;
                                    }
                                }
                            }
                            turned_od_profile = Some(prof);
                        }
                        if op.kind.starts_with("bore_") {
                            let is_udrill_mt_bore = crate::process_health::tool_is_udrill(tool);
                            let min_z_b = prof.segments.iter().map(|s| s.z_mm).reduce(f64::min).unwrap_or(0.0);
                            let max_z_b = prof.segments.iter().map(|s| s.z_mm).reduce(f64::max).unwrap_or(0.0);
                            let bore_depth_mt = if transferred_to_sub {
                                (max_z_b - min_z_b).abs()
                            } else {
                                min_z_b.abs()
                            };
                            if is_udrill_mt_bore {
                                validate_udrill_eccentric_bore(
                                    op,
                                    tool_name,
                                    tool,
                                    pname,
                                    prof,
                                    bore_depth_mt,
                                    s_title,
                                    st_title,
                                    report,
                                );
                            } else if let Some(mb) = q_val(tool.get("min_bore"), &[Dimension::Length, Dimension::Diameter]) {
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
                                if !is_udrill_mt_bore && bore_depth_mt > mr + 1e-6 {
                                    report.add_error(
                                        "CNC-L04",
                                        "lathe_boring_bar_reach",
                                        format!(
                                            "Bore depth ({bore_depth_mt:.2}mm) exceeds boring bar '{tool_name}' max_reach ({mr:.2}mm)."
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
                            bore_profile.add_bore_profile(prof);
                        }
                    }
                    "groove" => {
                        let is_id_groove = op.fields.get("side").and_then(EvalVal::as_str) == Some("id")
                            || ttype == "id_groove";
                        let is_face_groove = op.fields.get("side").and_then(EvalVal::as_str) == Some("face")
                            || ttype == "face_groove";
                        if !is_face_groove {
                            if let (Some(zs), Some(td)) = (
                                q_val(op.fields.get("z_start"), &[Dimension::Length]).map(|z| z + op.transform.dz),
                                q_val(op.fields.get("to_dia"), &[Dimension::Length, Dimension::Diameter]),
                            ) {
                                let w = q_val(op.fields.get("width"), &[Dimension::Length])
                                    .or_else(|| q_val(tool.get("width"), &[Dimension::Length]))
                                    .unwrap_or(3.0)
                                    .max(0.1);
                                prior_relief_zones.push(turning_geom::ClearedReliefZone {
                                    z_lo: zs - w,
                                    z_hi: zs,
                                    rad_mm: td * 0.5,
                                    is_id: is_id_groove,
                                });
                            }
                        }
                        if is_id_groove {
                            if let Some(mb) = q_val(tool.get("min_bore"), &[Dimension::Length, Dimension::Diameter]) {
                                if current_bore_dia < mb - 1e-6 {
                                    report.add_error(
                                        "CNC-L04",
                                        "lathe_boring_bar_fit",
                                        format!(
                                            "ID grooving tool '{tool_name}' requires pre-existing bore >= {mb}mm, but current bore is {current_bore_dia}mm."
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Add a prior centerline `drill` or `bore` wider than `min_bore` before ID grooving."),
                                    );
                                }
                            }
                        }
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
                        let z_start = q_val(op.fields.get("z_start"), &[Dimension::Length]);
                        let z_end = q_val(op.fields.get("z_end"), &[Dimension::Length]);
                        let spec = op.fields.get("spec").and_then(EvalVal::as_str).unwrap_or("");
                        let thread_side = op.fields.get("side").and_then(EvalVal::as_str).unwrap_or(
                            if ttype == "id_thread" { "id" } else { "od" },
                        );
                        if let Some(tspec) = turning_geom::resolve_lathe_thread_spec(&op.fields) {
                            let major_dia = tspec.major_dia_mm;
                            let pitch = tspec.pitch_mm;
                            let spec_lbl = if spec.is_empty() { tspec.label.as_str() } else { spec };
                            if let Some(EvalVal::Range(a, b)) = tool.get("pitch_range") {
                                if let (Some(pa), Some(pb)) = (
                                    q_val(Some(a), &[Dimension::Length]),
                                    q_val(Some(b), &[Dimension::Length]),
                                ) {
                                    let (p_lo, p_hi) = (pa.min(pb), pa.max(pb));
                                    if pitch < p_lo - 1e-6 || pitch > p_hi + 1e-6 {
                                        report.add_error(
                                            "CNC-L05",
                                            "lathe_thread_pitch_range",
                                            format!(
                                                "Thread '{spec_lbl}' pitch ({pitch:.3}mm) is outside tool '{tool_name}' pitch_range ({p_lo:.3}mm..{p_hi:.3}mm)."
                                            ),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            None,
                                        );
                                    }
                                }
                            }
                            if let (Some(zs), Some(ze)) = (z_start, z_end) {
                                let z_lo = zs.min(ze);
                                let z_hi = zs.max(ze);
                                let taper_dia_pad = if tspec.taper_ratio > 0.0 {
                                    (z_hi - z_lo) * tspec.taper_ratio * 2.0 + 0.5
                                } else {
                                    0.0
                                };
                                if thread_side == "od" {
                                    if let Some((_, max_od)) =
                                        od_dia_range_on_z(turned_od_profile, z_lo, z_hi, stock_dia)
                                    {
                                        if max_od > major_dia + 1.0 + taper_dia_pad {
                                            report.add_error(
                                                "CNC-L05",
                                                "lathe_thread_diameter_mismatch",
                                                format!(
                                                    "OD thread '{spec_lbl}' (major Ø{major_dia:.2}mm) does not match workpiece OD (up to Ø{max_od:.2}mm across Z={z_lo:.1}..{z_hi:.1}mm)."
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
                        }
                        if !transferred_to_sub {
                            if let (Some(zs), Some(ze), Some(jfz)) = (z_start, z_end, jaw_face_z) {
                                let min_z = zs.min(ze);
                                if min_z <= jfz + jaw_margin {
                                    report.add_error(
                                        "CNC-MT03",
                                        "millturn_chuck_collision",
                                        format!(
                                            "Thread end Z={min_z:.2}mm violates main chuck jaw face Z={jfz:.2}mm."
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
                    "center_drill" | "spot_drill" => {
                        if op.work_plane.is_none() && op.fields.get("at").is_none() {
                            center_drilled_mt = true;
                        } else {
                            let wp_key = op.work_plane.as_ref().map(|w| w.name.clone()).unwrap_or_default();
                            for (x, y) in resolve_op_points(op, prog) {
                                spotted_holes_mt.insert((
                                    wp_key.clone(),
                                    (x * 100.0).round() as i64,
                                    (y * 100.0).round() as i64,
                                ));
                            }
                        }
                    }
                    "drill" => {
                        let tdia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(0.0);
                        let is_udrill_mt = crate::process_health::tool_is_udrill(tool);
                        let tip_angle = if is_udrill_mt {
                            180.0
                        } else {
                            q_val(tool.get("angle"), &[Dimension::Angle]).unwrap_or(118.0)
                        };
                        let depth = q_val(op.fields.get("depth"), &[Dimension::Length]).unwrap_or(10.0);
                        if is_udrill_mt {
                            validate_udrill_common_safety(
                                op,
                                tool_name,
                                tool,
                                depth,
                                "CNC-MT14",
                                s_title,
                                st_title,
                                report,
                            );
                        }
                        if op.work_plane.is_none() && op.fields.get("at").is_none() {
                            if is_udrill_mt {
                                let prior_smaller = last_centerline_drill
                                    .is_some_and(|(prev_d, _, _)| tdia > 0.5 && prev_d < tdia - 0.05);
                                if center_drilled_mt || prior_smaller {
                                    report.add_warning(
                                        "CNC-MT14",
                                        "udrill_prior_spot_or_pilot",
                                        format!(
                                            "Indexable U-drill '{tool_name}' runs on spindle centerline after a prior center_drill/spot_drill or smaller pilot drill — pre-spotting causes severe radial deflection and insert fracture."
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        Some("Remove the prior center_drill/spot_drill/pilot drill and start the U-drill directly on a flat solid face."),
                                    );
                                }
                            }
                            let max_drill_bar = if stock_spec.has_explicit_size {
                                Some(stock_spec.across_flats_mm)
                            } else {
                                None
                            };
                            if let Some(sd) = max_drill_bar {
                                if tdia >= sd - 1e-6 {
                                    let bar_desc = if stock_spec.is_hex_bar {
                                        format!("hex bar across-flats ({sd:.2}mm)")
                                    } else {
                                        format!("bar stock diameter (Ø{sd:.2}mm)")
                                    };
                                    report.add_error(
                                        "CNC-L08",
                                        "lathe_drill_exceeds_stock",
                                        format!(
                                            "Centerline drill '{tool_name}' diameter (Ø{tdia:.2}mm) must be smaller than {bar_desc}."
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        None,
                                    );
                                }
                            }
                            current_bore_dia = current_bore_dia.max(tdia);
                            last_centerline_drill = Some((tdia, depth, tip_angle));
                            if !transferred_to_sub {
                                bore_profile.add_axial_hole(0.0, -depth, tdia);
                            }
                        } else {
                            let wp_key = op.work_plane.as_ref().map(|w| w.name.clone()).unwrap_or_default();
                            let mut warned_udrill_mt_offaxis = false;
                            for (x, y) in resolve_op_points(op, prog) {
                                let key = (wp_key.clone(), (x * 100.0).round() as i64, (y * 100.0).round() as i64);
                                if is_udrill_mt && !warned_udrill_mt_offaxis {
                                    let has_spot = spotted_holes_mt.contains(&key);
                                    let has_pilot = drilled_holes
                                        .get(&key)
                                        .is_some_and(|&(prev_d, _, _)| tdia > 0.5 && prev_d < tdia - 0.05);
                                    if has_spot || has_pilot {
                                        warned_udrill_mt_offaxis = true;
                                        report.add_warning(
                                            "CNC-MT14",
                                            "udrill_prior_spot_or_pilot",
                                            format!(
                                                "Indexable U-drill '{tool_name}' at ({x:.2}mm, {y:.2}mm) on plane '{wp_key}' runs after a prior spot_drill/center_drill or smaller pilot drill — pre-spotting causes severe radial deflection and insert fracture."
                                            ),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            Some("Remove the prior spot_drill/pilot drill and start the U-drill directly on a flat solid face."),
                                        );
                                    }
                                }
                                drilled_holes.insert(key, (tdia, depth, tip_angle));
                            }
                        }
                    }
                    "pocket" | "rest_pocket" => {
                        validate_pocket_islands_clearance(op, prog, None, tool_name, tool, s_title, st_title, report);
                    }
                    "slot" => {
                        validate_slot_cutter_fit(op, prog, tool_name, tool, s_title, st_title, report);
                    }
                    "tap" if op.work_plane.is_some() || op.fields.get("at").is_some() => {
                        validate_tap_feed_vs_pitch(op, tool, "CNC-M02", s_title, st_title, report);
                        let wp_key = op.work_plane.as_ref().map(|w| w.name.clone()).unwrap_or_default();
                        let depth = q_val(op.fields.get("depth"), &[Dimension::Length]).unwrap_or(10.0);
                        let spec = op
                            .fields
                            .get("spec")
                            .or_else(|| tool.get("spec"))
                            .and_then(EvalVal::as_str)
                            .unwrap_or("");
                        let lead = tool.get("lead_threads").and_then(EvalVal::as_qty).map(|q| q.value).unwrap_or(2.5);
                        let pitch = parse_iso_metric(spec).map(|(_, p)| p).unwrap_or(1.0);
                        let is_through = op.fields.get("through").and_then(EvalVal::as_bool).unwrap_or(false);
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
                                Some(&(ddia, ddepth, dangle)) => {
                                    if let Some((_, p_min, p_max)) = iso_metric_minor_band(spec) {
                                        if ddia < p_min || ddia > p_max {
                                            report.add_error(
                                                "CNC-M02",
                                                "mill_tap_pilot_band",
                                                format!("Tap '{spec}' at ({x:.2}mm, {y:.2}mm) on plane '{wp_key}' has pilot Ø{ddia:.2}mm outside ISO minor-diameter band ({p_min:.2}..{p_max:.2}mm)."),
                                                Some(op.span),
                                                Some(s_title),
                                                Some(st_title),
                                                None,
                                            );
                                        }
                                    }
                                    let req = depth + lead * pitch;
                                    if !is_through && ddepth + 0.01 < req {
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
                                    check_tap_blind_bottoming(
                                        op,
                                        tool,
                                        ddia,
                                        ddepth,
                                        dangle,
                                        depth,
                                        "CNC-M11",
                                        &format!("at ({x:.1}mm, {y:.1}mm) on plane '{wp_key}'"),
                                        s_title,
                                        st_title,
                                        report,
                                    );
                                }
                            }
                        }
                    }
                    "tap" => {
                        validate_tap_feed_vs_pitch(op, tool, "CNC-L08", s_title, st_title, report);
                        let spec = op
                            .fields
                            .get("spec")
                            .or_else(|| tool.get("spec"))
                            .and_then(EvalVal::as_str)
                            .unwrap_or("");
                        let tap_depth = q_val(op.fields.get("depth"), &[Dimension::Length]).unwrap_or(10.0);
                        if current_bore_dia < 1e-3 {
                            report.add_error(
                                "CNC-L08",
                                "lathe_tap_requires_pilot",
                                format!("Centerline tap '{tool_name}' ({spec}) requires a prior drilled/bored pilot hole."),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                None,
                            );
                        } else {
                            if let Some((_, p_min, p_max)) = iso_metric_minor_band(spec) {
                                if current_bore_dia < p_min || current_bore_dia > p_max {
                                    report.add_error(
                                        "CNC-L08",
                                        "lathe_tap_pilot_band",
                                        format!(
                                            "Centerline tap '{spec}' has pilot bore Ø{current_bore_dia:.2}mm outside ISO minor-diameter band ({p_min:.2}..{p_max:.2}mm)."
                                        ),
                                        Some(op.span),
                                        Some(s_title),
                                        Some(st_title),
                                        None,
                                    );
                                }
                            }
                            if let Some((ddia, ddepth, dangle)) = last_centerline_drill {
                                check_tap_blind_bottoming(
                                    op,
                                    tool,
                                    ddia,
                                    ddepth,
                                    dangle,
                                    tap_depth,
                                    "CNC-L14",
                                    "on mill-turn centerline",
                                    s_title,
                                    st_title,
                                    report,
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

/// Defense-in-depth validation on the **final resolved** tool station/pocket map (after merging
/// program declarations, external Tool Crib / CLI `tooling_map` overrides, and fallbacks).
/// Guarantees two distinct tools can never silently emit the same `T<num>` / `H<off>` pair.
pub fn validate_resolved_tool_slots(
    plan: &crate::motion::MotionPlan,
    tooling_map: Option<&crate::motion::ToolingMap>,
    report: &mut ValidationReport,
) {
    let slot_map = plan.resolve_tool_slot_map(tooling_map);
    let is_milling = matches!(plan.flavor.as_str(), "mill_3axis" | "mill_5axis");
    let mut seen: HashMap<(usize, usize), String> = HashMap::new();
    let mut ordered_tools: Vec<&String> = Vec::new();
    for tn in plan.tools_declared.iter().chain(plan.tools_used.iter()) {
        if !ordered_tools.contains(&tn) && plan.tools_used.contains(tn) {
            ordered_tools.push(tn);
        }
    }
    for tname in ordered_tools {
        if let Some(slot) = slot_map.get(tname) {
            let key = if is_milling {
                (slot.tool_number, 0)
            } else {
                (slot.tool_number, slot.h_offset())
            };
            if let Some(prev_tool) = seen.insert(key, tname.clone()) {
                let msg = if is_milling {
                    format!(
                        "Tools '{prev_tool}' and '{tname}' both resolved to milling ATC pocket T{:02} (check tool declarations and active Tool Crib mappings).",
                        key.0
                    )
                } else {
                    format!(
                        "Tools '{prev_tool}' and '{tname}' both resolved to station/pocket T{:02} with offset {:02} (check tool declarations and active Tool Crib mappings).",
                        key.0, key.1
                    )
                };
                report.add_error(
                    "CNC-T13",
                    "duplicate_tool_station",
                    msg,
                    None,
                    None,
                    None,
                    Some("Assign each tool a unique station/pocket number in `tools { ... }` or update conflicting Tool Crib pocket assignments."),
                );
            }
        }
    }
}
