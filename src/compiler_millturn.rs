//! Mazak INTEGREX i-200ST Mill-Turn Compiler (`flavor: mill_turn`).
//!
//! Lowers unified turning ops, 3+2 B/C-axis milling ops inside `work_plane`s,
//! and automated Op 1 -> Sub-Spindle `part_transfer` + Op 2 back-working into a
//! single neutral `MotionPlan` in horizontal-Z INTEGREX coordinates:
//! - `Z = 0` at finished front face (`-Z` toward Main Chuck, `+Z` toward Sub-Spindle)
//! - `+X` radial UP toward upper B-axis swivel head; `+Y` completes right-handed `(X,Y,Z)`
//! - Authentic Mazak INTEGREX B/C basis = `compiler_mill5::work_plane_basis(0.0, B, C)`:
//!   - `B = 0°` -> axial front face toward `-Z` (`w = [0, 0, +1]`)
//!   - `B = 90°, C = 0°` -> radial down onto OD (`w = [+1, 0, 0]`)
//!   - `B = 45°` -> 45° angled port
//!   - `B = 180°` -> axial back face toward `+Z` (`w = [0, 0, -1]`)

use std::collections::HashMap;

use serde_json::json;

use crate::compiler_lathe::{
    build_turning_envelope_on, compensated_od_finish_path, default_tip_direction,
    od_rough_z_intervals_with_tool, parse_tool_hand, profile_finish_min_z, sample_profile_polyline,
    tip_vector, tnrc_code_for_tip,
};
use crate::compiler_mill3::{
    compile_mill3_with_pickup_mode, resolve_op_datum_pickup, resolve_setup_has_probe, PickupMode,
    TouchProbeSpec,
};
use crate::compiler_mill5::{op_spindle_rpm, work_plane_basis};
use crate::expander::{EvalVal, EvaluatedProfile, ExpandedOp, ExpandedProgram, ExpandedSetup, ExpandedStep, WorkPlaneSpec};
use crate::lathe_path;
use crate::motion::{MotionPlan, Move, SetupMotion};
use crate::turning_geom::{
    required_spindle_dir, HeadstockSide, ToolMounting, TurningHand, TurretPosition,
};
use crate::units::Dimension;
use crate::validator::{
    drill_point_cone_height_mm, od_dia_at_z, parse_c_phase_sync,
    parse_seat_mode, program_uses_millturn_referencing, resolve_explicit_depth_ref,
    resolve_lathe_comp_mode, resolve_mill_comp_mode, resolve_ref_edge, LatheCompMode,
    LatheDepthRef, MillCompMode, MillTurnCZero, PartTransferCPhaseSync, PartTransferSeatMode,
};

/// Compute authentic Mazak INTEGREX right-handed work-plane basis `(u, v, w)` for `R = Rz(C) * Ry(B)`.
pub fn integrex_work_plane_basis(tilt_b_deg: f64, rotate_c_deg: f64) -> ([f64; 3], [f64; 3], [f64; 3]) {
    work_plane_basis(0.0, tilt_b_deg, rotate_c_deg)
}

#[inline]
fn r4(v: f64) -> f64 {
    let x = (v * 10000.0).round() / 10000.0;
    if x == 0.0 { 0.0 } else { x }
}

#[inline]
fn transform_pt(origin: [f64; 3], u: [f64; 3], v: [f64; 3], w: [f64; 3], lx: f64, ly: f64, lz: f64) -> [f64; 3] {
    [
        r4(origin[0] + lx * u[0] + ly * v[0] + lz * w[0]),
        r4(origin[1] + lx * u[1] + ly * v[1] + lz * w[1]),
        r4(origin[2] + lx * u[2] + ly * v[2] + lz * w[2]),
    ]
}

fn q_or(v: Option<&EvalVal>, default: f64) -> f64 {
    v.and_then(EvalVal::as_qty).map(|q| q.value).unwrap_or(default)
}

fn feed_args(op: &ExpandedOp) -> (f64, String) {
    if let Some(q) = op.fields.get("feed").and_then(EvalVal::as_qty) {
        if q.dimension == Dimension::FeedPerMin {
            return (q.value, "mm_min".into());
        }
        return (q.value, "mm_rev".into());
    }
    (0.2, "mm_rev".into())
}

fn profile_z_at_dia(prof: &EvaluatedProfile, target_dia: f64) -> f64 {
    let mut best_z = prof.segments.last().map(|s| s.z_mm).unwrap_or(-20.0);
    for pair in prof.segments.windows(2) {
        let (a, b) = (&pair[0], &pair[1]);
        if b.dia_mm >= target_dia - 1e-6 && a.dia_mm <= target_dia + 1e-6 {
            best_z = a.z_mm.max(b.z_mm);
            break;
        }
    }
    best_z
}

/// True when `prof` is a strictly monotonic orthogonal-step OD profile whose corner modifiers
/// (if any) only trim outer (convex) corners. Non-monotonic flanged/valley profiles, tapers,
/// arc segments, and inner-corner fillets/chamfers use full `od_rough_z_intervals` roughing.
fn is_simple_monotonic_stepped_od(prof: &EvaluatedProfile) -> bool {
    let segs = &prof.segments;
    if segs.len() < 2 {
        return true;
    }
    for i in 1..segs.len() {
        let prev = &segs[i - 1];
        let cur = &segs[i];
        if cur.kind == "arc" {
            return false;
        }
        if cur.dia_mm < prev.dia_mm - 1e-4 || cur.z_mm > prev.z_mm + 1e-4 {
            return false;
        }
        let dz = (cur.z_mm - prev.z_mm).abs();
        let dd = (cur.dia_mm - prev.dia_mm).abs();
        if dz > 1e-4 && dd > 1e-4 {
            return false;
        }
        if (cur.chamfer_mm.is_some_and(|c| c > 1e-6) || cur.fillet_mm.is_some_and(|f| f > 1e-6))
            && i + 1 < segs.len()
        {
            let next = &segs[i + 1];
            let d_in = (cur.z_mm - prev.z_mm, (cur.dia_mm - prev.dia_mm) * 0.5);
            let d_out = (next.z_mm - cur.z_mm, (next.dia_mm - cur.dia_mm) * 0.5);
            let cross = d_in.0 * d_out.1 - d_in.1 * d_out.0;
            if cross <= 1e-6 {
                return false;
            }
        }
    }
    true
}

fn is_turning_op(op: &ExpandedOp) -> bool {
    match op.kind.as_str() {
        "face" | "back_face" | "turn_rough" | "turn_finish" | "bore_rough" | "bore_finish"
        | "groove" | "thread" | "knurl" | "corner_break" | "part_off" => true,
        "center_drill" | "drill" | "ream" | "tap" => {
            op.work_plane.is_none() && op.fields.get("at").is_none()
        }
        _ => false,
    }
}

fn wp_same(a: &Option<WorkPlaneSpec>, b: &Option<WorkPlaneSpec>) -> bool {
    match (a, b) {
        (None, None) => true,
        (Some(x), Some(y)) => {
            x.name == y.name
                && (x.tilt_b_deg - y.tilt_b_deg).abs() < 1e-4
                && (x.rotate_c_deg - y.rotate_c_deg).abs() < 1e-4
                && (x.origin_mm[0] - y.origin_mm[0]).abs() < 1e-4
                && (x.origin_mm[1] - y.origin_mm[1]).abs() < 1e-4
                && (x.origin_mm[2] - y.origin_mm[2]).abs() < 1e-4
        }
        _ => false,
    }
}

fn mirror_tip_direction_for_sub(tip: i64) -> i64 {
    match tip {
        3 => 4,
        4 => 3,
        2 => 1,
        1 => 2,
        other => other,
    }
}

fn mirror_hand_for_sub(hand: TurningHand) -> TurningHand {
    match hand {
        TurningHand::Right => TurningHand::Left,
        TurningHand::Left => TurningHand::Right,
        TurningHand::Neutral => TurningHand::Neutral,
    }
}

fn tool_sub_spindle_offset(tf: &HashMap<String, EvalVal>) -> Option<usize> {
    tf.get("sub_spindle_offset")
        .and_then(EvalVal::as_qty)
        .map(|q| q.value.round() as usize)
        .filter(|&v| v > 0)
}

pub fn compile_millturn(prog: &ExpandedProgram) -> MotionPlan {
    compile_millturn_with_options(prog, PickupMode::Manual)
}

pub fn compile_millturn_with_options(
    prog: &ExpandedProgram,
    pickup_mode: PickupMode,
) -> MotionPlan {
    let stock_spec = crate::turning_geom::resolve_turning_stock(&prog.stock, 50.0);
    let stock_dia = stock_spec.envelope_dia_mm;
    let uses_phase2_ref = program_uses_millturn_referencing(prog);
    let mut tools_used: Vec<String> = Vec::new();
    let mut setups: Vec<SetupMotion> = Vec::new();

    for setup in &prog.setups {
        let (si_dia, si_z) = match setup.safety.get("safe_index") {
            Some(EvalVal::Tuple(t)) if t.len() == 2 => (
                t[0].as_qty().map(|q| q.value).unwrap_or(stock_dia + 80.0),
                t[1].as_qty().map(|q| q.value).unwrap_or(50.0),
            ),
            _ => (stock_dia + 80.0, 50.0),
        };
        let clr_r = q_or(setup.safety.get("clearance_rad"), 2.0);
        let clr_z = q_or(setup.safety.get("clearance_z"), 2.0);
        let retract_z = q_or(setup.safety.get("retract_z"), 30.0);
        let max_rpm = q_or(setup.safety.get("max_spindle"), 3000.0);
        let jaw_margin = q_or(setup.safety.get("jaw_margin"), 3.0);
        let jaw_face_z = setup
            .workholding
            .get("jaw_face_z")
            .and_then(EvalVal::as_qty)
            .map(|q| q.value);
        let work_offset = setup
            .datum
            .get("work_offset")
            .and_then(EvalVal::as_str)
            .filter(|s| !s.is_empty())
            .map(str::to_string)
            .unwrap_or_else(|| "G54".into());

        // Pre-scan setup ops for transfer policy and per-tool referencing contract metadata
        let mut active_sub_work_offset = "G55".to_string();
        let mut tool_comp_used: HashMap<String, String> = HashMap::new();
        let mut tool_tnrc_used: HashMap<String, (&'static str, i64)> = HashMap::new();
        let mut tool_depth_ref_used: HashMap<String, LatheDepthRef> = HashMap::new();
        let mut transfer_summary_info: Option<(String, bool, &'static str, PartTransferSeatMode)> = None;

        // Flatten step/op index for post-transfer milling lookahead
        let flat_ops: Vec<(usize, usize, &ExpandedOp)> = setup
            .steps
            .iter()
            .enumerate()
            .flat_map(|(si, st)| st.ops.iter().enumerate().map(move |(oi, op)| (si, oi, op)))
            .collect();

        let mut transfer_sync_by_pos: HashMap<(usize, usize), (bool, &'static str)> = HashMap::new();
        for (pos, &(si, oi, op)) in flat_ops.iter().enumerate() {
            if op.kind == "part_transfer" {
                let has_post_mill = flat_ops[pos + 1..].iter().any(|&(_, _, later_op)| {
                    if matches!(
                        later_op.kind.as_str(),
                        "part_transfer" | "bar_stop" | "locate_datum" | "check_tool" | "dwell"
                    ) {
                        return false;
                    }
                    !is_turning_op(later_op) || later_op.work_plane.is_some()
                });
                let sync_opt = parse_c_phase_sync(op.fields.get("c_phase_sync"))
                    .ok()
                    .flatten()
                    .unwrap_or(PartTransferCPhaseSync::Auto);
                let (sync_on, policy_lbl) = match sync_opt {
                    PartTransferCPhaseSync::On => (true, "FORCED ON"),
                    PartTransferCPhaseSync::Off => (false, "FORCED OFF"),
                    PartTransferCPhaseSync::Auto => (
                        has_post_mill,
                        if has_post_mill {
                            "AUTO ON - OP2 MILLING"
                        } else {
                            "AUTO OFF - CONCENTRIC OP2"
                        },
                    ),
                };
                transfer_sync_by_pos.insert((si, oi), (sync_on, policy_lbl));
                let sub_wo = op
                    .fields
                    .get("sub_work_offset")
                    .and_then(EvalVal::as_str)
                    .filter(|s| !s.is_empty())
                    .unwrap_or("G55")
                    .to_string();
                let seat = parse_seat_mode(op.fields.get("seat_mode"))
                    .ok()
                    .flatten()
                    .unwrap_or(PartTransferSeatMode::GripLen);
                transfer_summary_info = Some((sub_wo, sync_on, policy_lbl, seat));
            }
            if uses_phase2_ref {
                let tn = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("");
                if !tn.is_empty() {
                    if let Some(tf) = prog.tools.get(tn) {
                        if matches!(op.kind.as_str(), "turn_finish" | "bore_finish")
                            && resolve_lathe_comp_mode(op, tf) == LatheCompMode::Controller
                        {
                            let is_id = op.kind == "bore_finish";
                            let hand = parse_tool_hand(tf);
                            let tip_dir = tf
                                .get("tip_direction")
                                .and_then(EvalVal::as_qty)
                                .map(|q| q.value.round() as i64)
                                .unwrap_or_else(|| default_tip_direction(hand, is_id));
                            let reversed = op
                                .fields
                                .get("profile")
                                .and_then(EvalVal::as_str)
                                .and_then(|n| prog.profiles.get(n))
                                .and_then(|pr| pr.segments.first().zip(pr.segments.last()))
                                .is_some_and(|(a, b)| a.z_mm < b.z_mm - 1e-6);
                            tool_tnrc_used.insert(
                                tn.to_string(),
                                (tnrc_code_for_tip(tip_dir, is_id, reversed), tip_dir),
                            );
                            tool_comp_used.insert(tn.to_string(), "controller".into());
                        } else if matches!(op.kind.as_str(), "profile_outside" | "profile_inside") {
                            let mcm = resolve_mill_comp_mode(op, tf);
                            if mcm != MillCompMode::Cam {
                                tool_comp_used.insert(tn.to_string(), mcm.as_str().into());
                            }
                        }
                        if op.kind == "drill" {
                            if let Some(dref) = resolve_explicit_depth_ref(op, tf) {
                                tool_depth_ref_used.insert(tn.to_string(), dref);
                            }
                        }
                    }
                }
            }
        }

        let mut datum_comments: Vec<String> = Vec::new();
        if uses_phase2_ref {
            let z0_label = setup
                .datum
                .get("z_zero")
                .or_else(|| setup.datum.get("z0"))
                .and_then(EvalVal::as_str)
                .map(|s| s.to_ascii_uppercase())
                .unwrap_or_else(|| "FRONT FACE".into());
            let c0_label = MillTurnCZero::parse(setup.datum.get("c_zero"))
                .ok()
                .flatten()
                .map(MillTurnCZero::header_label)
                .unwrap_or("ARBITRARY");
            if let Some((ref sub_wo, sync_on, policy_lbl, seat)) = transfer_summary_info {
                datum_comments.push(format!(
                    "MAIN: {work_offset} Z0={z0_label} C0={c0_label} | SUB: {sub_wo}"
                ));
                datum_comments.push(format!(
                    "TRANSFER: C-PHASE SYNC: {} ({policy_lbl}) | SEAT: {}",
                    if sync_on { "ON" } else { "OFF" },
                    seat.header_label()
                ));
            } else {
                datum_comments.push(format!(
                    "MAIN: {work_offset} Z0={z0_label} C0={c0_label}"
                ));
            }
        }

        let build_mt_tc_meta = |tn: &str,
                                mt_mode: &str,
                                spindle: &str,
                                cur_sub_wo: &str|
         -> serde_json::Value {
            let empty = HashMap::new();
            let tf = prog.tools.get(tn).unwrap_or(&empty);
            let sub_off = tool_sub_spindle_offset(tf);
            let is_sub_flip = spindle == "sub" && sub_off.is_some();
            let mut m = json!({
                "mt_mode": mt_mode,
                "spindle": spindle,
            });
            if spindle == "sub" && cur_sub_wo != "G55" {
                m["work_offset"] = json!(cur_sub_wo);
            }
            if is_sub_flip {
                if let Some(so) = sub_off {
                    m["active_offset"] = json!(so);
                    m["sub_spindle_offset"] = json!(so);
                    m["b_axis_flip_deg"] = json!(180.0);
                    m["mirrored_for_sub"] = json!(true);
                }
            }
            if uses_phase2_ref {
                let tt = tf.get("type").and_then(EvalVal::as_str).unwrap_or("");
                m["tool_type"] = json!(tt);
                if let Some(ms) = tf.get("mounting").and_then(EvalVal::as_str) {
                    m["mounting"] = json!(ms);
                }
                if let Some(gl) = tf.get("gauge_len").and_then(EvalVal::as_qty) {
                    m["gauge_len_mm"] = json!(gl.value);
                }
                if let Some(so) = sub_off {
                    m["sub_spindle_offset"] = json!(so);
                }
                if matches!(tt, "od_turn" | "id_bore") {
                    let is_id = tt == "id_bore";
                    let hand = parse_tool_hand(tf);
                    let base_tip = tf
                        .get("tip_direction")
                        .and_then(EvalVal::as_qty)
                        .map(|q| q.value.round() as i64)
                        .unwrap_or_else(|| default_tip_direction(hand, is_id));
                    let eff_tip = if is_sub_flip {
                        mirror_tip_direction_for_sub(base_tip)
                    } else {
                        base_tip
                    };
                    let nr = q_or(tf.get("nose_rad"), 0.0);
                    m["eff_tip_direction"] = json!(eff_tip);
                    m["nose_rad_mm"] = json!(nr);
                    if let Some(&(tnrc, td)) = tool_tnrc_used.get(tn) {
                        m["comp_mode"] = json!("controller");
                        m["tnrc"] = json!(tnrc);
                        m["eff_tip_direction"] = json!(if is_sub_flip {
                            mirror_tip_direction_for_sub(td)
                        } else {
                            td
                        });
                    } else if crate::validator::parse_lathe_comp_mode(tf.get("comp_mode"))
                        .ok()
                        .flatten()
                        == Some(LatheCompMode::Controller)
                    {
                        m["comp_mode"] = json!("controller");
                        m["tnrc"] = json!(tnrc_code_for_tip(eff_tip, is_id, false));
                    } else {
                        m["comp_mode"] = json!("cam");
                    }
                } else if matches!(tt, "part_off" | "od_groove" | "id_groove" | "face_groove") {
                    let re = resolve_ref_edge(tf);
                    let bw = q_or(tf.get("width"), 3.0);
                    m["ref_edge"] = json!(re.as_str());
                    m["ref_edge_label"] = json!(re.header_label());
                    m["blade_width_mm"] = json!(bw);
                } else if matches!(
                    tt,
                    "twist_drill" | "center_drill" | "spot_drill" | "u_drill" | "indexable_drill"
                ) {
                    if let Some(&dref) = tool_depth_ref_used.get(tn) {
                        m["depth_ref"] = json!(dref.as_str());
                    } else if let Ok(Some(dref)) =
                        crate::validator::parse_depth_ref(tf.get("depth_ref"))
                    {
                        m["depth_ref"] = json!(dref.as_str());
                    }
                } else if let Some(cm) = tool_comp_used.get(tn) {
                    m["comp_mode"] = json!(cm);
                } else if let Ok(Some(cm)) =
                    crate::validator::parse_mill_comp_mode(tf.get("comp_mode"))
                {
                    m["comp_mode"] = json!(cm.as_str());
                }
            }
            m
        };

        let mut moves: Vec<Move> = Vec::new();
        let mut active_mode: Option<&'static str> = None; // "turn" | "mill"
        let mut active_spindle: &'static str = "main"; // "main" | "sub"
        let mut active_tool: Option<String> = None;
        let mut active_wp: Option<WorkPlaneSpec> = None;
        let mut active_wp_idx = 0usize;
        let mut turned_od_profile: Option<&EvaluatedProfile> = None;
        let mut turned_id_profile: Option<&EvaluatedProfile> = None;
        let mut drilled_bore_dia: f64 = 0.0;
        let mut rear_face_z: f64 = -80.0;
        let mut cur_global = [si_dia * 0.5, 0.0, si_z];

        let emit_wp_cancel = |moves: &mut Vec<Move>,
                              active_wp: &mut Option<WorkPlaneSpec>,
                              cur_global: [f64; 3],
                              step_index: usize,
                              step_title: &str,
                              source_line: usize,
                              setup_title: &str| {
            if let Some(prev_wp) = active_wp.take() {
                moves.push(Move {
                    kind: "work_plane_off".into(),
                    x: Some(cur_global[0]),
                    y: Some(cur_global[1]),
                    z: Some(cur_global[2]),
                    b: Some(0.0),
                    c: Some(0.0),
                    tx: Some(0.0),
                    ty: Some(0.0),
                    tz: Some(1.0),
                    meta: json!({ "plane_name": prev_wp.name, "mt_mode": "mill" }),
                    setup_title: setup_title.to_string(),
                    step_index,
                    step_title: step_title.to_string(),
                    op_kind: "work_plane".into(),
                    source_line,
                    ..Default::default()
                });
            }
        };

        for (step_pos, step) in setup.steps.iter().enumerate() {
            for (op_pos, op) in step.ops.iter().enumerate() {
                let base = Move {
                    setup_title: setup.title.clone(),
                    step_index: step.index,
                    step_title: step.title.clone(),
                    op_kind: op.kind.clone(),
                    source_line: op.span.line,
                    transform_label: op.transform.label.clone(),
                    ..Default::default()
                };

                // 0. Mill-Turn Referencing Ops: bar_stop, locate_datum, check_tool
                if op.kind == "bar_stop" {
                    emit_wp_cancel(
                        &mut moves,
                        &mut active_wp,
                        cur_global,
                        step.index,
                        &step.title,
                        op.span.line,
                        &setup.title,
                    );
                    if active_mode != Some("turn") {
                        if active_tool.is_some() {
                            moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                            moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });
                        }
                        moves.push(Move {
                            kind: "mode_turn".into(),
                            meta: json!({ "spindle": active_spindle, "mt_mode": "turn" }),
                            ..base.clone()
                        });
                        active_mode = Some("turn");
                        active_tool = None;
                    }
                    let stop_tool = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("").to_string();
                    if !stop_tool.is_empty() && !tools_used.contains(&stop_tool) {
                        tools_used.push(stop_tool.clone());
                    }
                    let stop_z = q_or(op.fields.get("z"), 0.0);
                    let stop_dia = q_or(op.fields.get("dia"), 0.0);
                    let stop_feed = q_or(op.fields.get("feed"), 200.0).max(1.0);
                    let clr_stop_z = stop_z + clr_z.max(10.0);
                    let note = op
                        .fields
                        .get("pause_note")
                        .and_then(EvalVal::as_str)
                        .filter(|s| !s.trim().is_empty())
                        .map(str::to_string)
                        .unwrap_or_else(|| {
                            format!("PULL BAR AGAINST STOP AT Z={stop_z:.2}MM & CLAMP")
                        });
                    moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                    moves.push(Move {
                        kind: "rapid".into(),
                        dia: Some(si_dia),
                        x: Some(si_dia * 0.5),
                        y: Some(0.0),
                        z: Some(si_z),
                        meta: json!({ "mt_turn": true, "mt_mode": "turn", "spindle": active_spindle, "bar_stop": true }),
                        ..base.clone()
                    });
                    moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });
                    if !stop_tool.is_empty() && active_tool.as_deref() != Some(stop_tool.as_str()) {
                        moves.push(Move {
                            kind: "tool_change".into(),
                            tool_name: Some(stop_tool.clone()),
                            meta: build_mt_tc_meta(&stop_tool, "turn", active_spindle, &active_sub_work_offset),
                            ..base.clone()
                        });
                        active_tool = Some(stop_tool.clone());
                    }
                    moves.push(Move {
                        kind: "rapid".into(),
                        dia: Some(stop_dia),
                        x: Some(stop_dia * 0.5),
                        y: Some(0.0),
                        z: Some(clr_stop_z),
                        meta: json!({ "mt_turn": true, "mt_mode": "turn", "spindle": active_spindle, "bar_stop": true }),
                        ..base.clone()
                    });
                    moves.push(Move {
                        kind: "linear".into(),
                        dia: Some(stop_dia),
                        x: Some(stop_dia * 0.5),
                        y: Some(0.0),
                        z: Some(stop_z),
                        feed: Some(stop_feed),
                        feed_mode: Some("mm_min".into()),
                        meta: json!({ "mt_turn": true, "mt_mode": "turn", "spindle": active_spindle, "bar_stop": true }),
                        ..base.clone()
                    });
                    moves.push(Move {
                        kind: "pause".into(),
                        meta: json!({
                            "reason": note,
                            "bar_stop": true,
                            "z_mm": stop_z,
                            "dia_mm": stop_dia,
                            "spindle": active_spindle,
                            "mt_mode": "turn",
                        }),
                        ..base.clone()
                    });
                    moves.push(Move {
                        kind: "rapid".into(),
                        dia: Some(stop_dia),
                        x: Some(stop_dia * 0.5),
                        y: Some(0.0),
                        z: Some(clr_stop_z),
                        meta: json!({ "mt_turn": true, "mt_mode": "turn", "spindle": active_spindle, "bar_stop": true }),
                        ..base.clone()
                    });
                    moves.push(Move {
                        kind: "rapid".into(),
                        dia: Some(si_dia),
                        x: Some(si_dia * 0.5),
                        y: Some(0.0),
                        z: Some(si_z),
                        meta: json!({ "mt_turn": true, "mt_mode": "turn", "spindle": active_spindle, "bar_stop": true }),
                        ..base.clone()
                    });
                    cur_global = [si_dia * 0.5, 0.0, si_z];
                    continue;
                }

                if op.kind == "locate_datum" {
                    emit_wp_cancel(
                        &mut moves,
                        &mut active_wp,
                        cur_global,
                        step.index,
                        &step.title,
                        op.span.line,
                        &setup.title,
                    );
                    let default_wo = if active_spindle == "sub" {
                        active_sub_work_offset.as_str()
                    } else {
                        work_offset.as_str()
                    };
                    let loc_wo = op
                        .fields
                        .get("work_offset")
                        .and_then(EvalVal::as_str)
                        .filter(|s| !s.is_empty())
                        .unwrap_or(default_wo)
                        .to_string();
                    let wo_num: u64 = loc_wo
                        .trim()
                        .trim_start_matches(['G', 'g'])
                        .parse()
                        .unwrap_or(if active_spindle == "sub" { 55 } else { 54 });
                    let (resolved_pickup, probe_tool) =
                        resolve_op_datum_pickup(prog, setup, op, pickup_mode);
                    let manual_method = op
                        .fields
                        .get("manual_method")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("touch_face");
                    let manual_note = op
                        .fields
                        .get("manual_note")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("");
                    let default_ez = if active_spindle == "sub" { rear_face_z } else { 0.0 };
                    let z_clause = op.fields.get("z").map(|zv| match zv {
                        EvalVal::Call { name, kwargs, .. } => {
                            let fk = name.to_ascii_lowercase();
                            let ez = q_or(kwargs.get("expected_z"), default_ez);
                            let pd = q_or(kwargs.get("at_dia"), (stock_dia * 0.5).max(10.0));
                            let tl = q_or(kwargs.get("tol"), q_or(op.fields.get("tol"), 0.5));
                            (fk, ez, pd, tl)
                        }
                        _ => (
                            "front_face".to_string(),
                            default_ez,
                            (stock_dia * 0.5).max(10.0),
                            q_or(op.fields.get("tol"), 0.5),
                        ),
                    });
                    let c_clause = op.fields.get("c").map(|cv| match cv {
                        EvalVal::Call { name, kwargs, .. } => {
                            let fk = name.to_ascii_lowercase();
                            let az = q_or(kwargs.get("at_z"), -20.0);
                            let ad = q_or(kwargs.get("at_dia"), stock_dia);
                            let ec = q_or(kwargs.get("expected_c"), 0.0);
                            let tl = q_or(kwargs.get("tol"), q_or(op.fields.get("tol"), 1.0));
                            (fk, az, ad, ec, tl)
                        }
                        _ => (
                            "flat".to_string(),
                            -20.0,
                            stock_dia,
                            0.0,
                            q_or(op.fields.get("tol"), 1.0),
                        ),
                    });
                    let safe_z_here = if active_spindle == "sub" {
                        rear_face_z - 30.0
                    } else {
                        si_z
                    };

                    if active_tool.is_some() {
                        moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                        moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });
                    }

                    if resolved_pickup == PickupMode::Probe && !probe_tool.is_empty() {
                        let probe_spec = TouchProbeSpec::from_program(prog, &probe_tool);
                        if !tools_used.contains(&probe_tool) {
                            tools_used.push(probe_tool.clone());
                        }
                        let desired_mode = if c_clause.is_some() { "mill" } else { "turn" };
                        if active_mode != Some(desired_mode) {
                            moves.push(Move {
                                kind: if desired_mode == "mill" { "mode_mill".into() } else { "mode_turn".into() },
                                meta: json!({ "spindle": active_spindle, "mt_mode": desired_mode }),
                                ..base.clone()
                            });
                            active_mode = Some(desired_mode);
                            active_tool = None;
                        }
                        if active_tool.as_deref() != Some(probe_tool.as_str()) {
                            moves.push(Move {
                                kind: "tool_change".into(),
                                tool_name: Some(probe_tool.clone()),
                                meta: build_mt_tc_meta(&probe_tool, desired_mode, active_spindle, &active_sub_work_offset),
                                ..base.clone()
                            });
                            active_tool = Some(probe_tool.clone());
                        }
                        if let Some((ref fk, ez, pd, z_tol)) = z_clause {
                            let mut z_meta = json!({
                                "locate_datum": true,
                                "feature": fk,
                                "expected_z_mm": ez,
                                "dia_mm": pd,
                                "tol_mm": z_tol,
                                "work_offset": loc_wo,
                                "wo_num": wo_num,
                                "spindle": active_spindle,
                                "mt_mode": desired_mode,
                            });
                            probe_spec.inject_meta(&mut z_meta);
                            moves.push(Move {
                                kind: "probe_datum_z".into(),
                                dia: Some(pd),
                                x: Some(pd * 0.5),
                                y: Some(0.0),
                                z: Some(ez),
                                feed: probe_spec.measure_feed_mm_min,
                                tool_name: Some(probe_tool.clone()),
                                meta: z_meta,
                                ..base.clone()
                            });
                        }
                        if let Some((ref fk, az, ad, ec, c_tol)) = c_clause {
                            let mut c_meta = json!({
                                "locate_datum": true,
                                "feature": fk,
                                "at_z_mm": az,
                                "at_dia_mm": ad,
                                "expected_c_deg": ec,
                                "tol_deg": c_tol,
                                "work_offset": loc_wo,
                                "wo_num": wo_num,
                                "spindle": active_spindle,
                                "mt_mode": desired_mode,
                            });
                            probe_spec.inject_meta(&mut c_meta);
                            moves.push(Move {
                                kind: "probe_datum_c".into(),
                                dia: Some(ad),
                                x: Some(ad * 0.5),
                                y: Some(0.0),
                                z: Some(az),
                                c: Some(ec),
                                feed: probe_spec.measure_feed_mm_min,
                                tool_name: Some(probe_tool.clone()),
                                meta: c_meta,
                                ..base.clone()
                            });
                        }
                    } else {
                        let mut parts: Vec<String> = Vec::new();
                        if let Some((ref fk, ez, _, _)) = z_clause {
                            parts.push(format!("Z0 {fk} EXPECTED Z={ez:.2}MM"));
                        }
                        if let Some((ref fk, az, _, ec, _)) = c_clause {
                            parts.push(format!("C0 CLOCK {fk} AT Z={az:.2}MM C={ec:.1}DEG"));
                        }
                        let target_desc = parts.join(" + ");
                        let reason = if !manual_note.trim().is_empty() {
                            format!(
                                "MANUAL LOCATE {loc_wo}: {} | {target_desc}",
                                manual_note.trim()
                            )
                        } else {
                            format!(
                                "MANUAL LOCATE {manual_method} -> {loc_wo}: {target_desc}"
                            )
                        };
                        moves.push(Move {
                            kind: "pause".into(),
                            meta: json!({
                                "reason": reason,
                                "locate_datum": true,
                                "work_offset": loc_wo,
                                "manual_method": manual_method,
                                "spindle": active_spindle,
                                "mt_mode": active_mode.unwrap_or("turn"),
                            }),
                            ..base.clone()
                        });
                    }
                    cur_global = [si_dia * 0.5, 0.0, safe_z_here];
                    continue;
                }

                if op.kind == "check_tool" {
                    emit_wp_cancel(
                        &mut moves,
                        &mut active_wp,
                        cur_global,
                        step.index,
                        &step.title,
                        op.span.line,
                        &setup.title,
                    );
                    let chk_tool = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("").to_string();
                    let mode = op.fields.get("mode").and_then(EvalVal::as_str).unwrap_or("breakage");
                    let tol = q_or(op.fields.get("tol"), 0.1);
                    let manual_note = op.fields.get("manual_note").and_then(EvalVal::as_str).unwrap_or("");
                    if !chk_tool.is_empty() && !tools_used.contains(&chk_tool) {
                        tools_used.push(chk_tool.clone());
                    }
                    let safe_z_here = if active_spindle == "sub" {
                        rear_face_z - 30.0
                    } else {
                        si_z
                    };
                    if active_tool.is_some() {
                        moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                        moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });
                    }
                    if resolve_setup_has_probe(prog, setup, pickup_mode) {
                        let cur_mode_str = active_mode.unwrap_or("turn");
                        if !chk_tool.is_empty() && active_tool.as_deref() != Some(chk_tool.as_str()) {
                            moves.push(Move {
                                kind: "tool_change".into(),
                                tool_name: Some(chk_tool.clone()),
                                meta: build_mt_tc_meta(&chk_tool, cur_mode_str, active_spindle, &active_sub_work_offset),
                                ..base.clone()
                            });
                            active_tool = Some(chk_tool.clone());
                        }
                        moves.push(Move {
                            kind: "check_tool".into(),
                            tool_name: Some(chk_tool.clone()),
                            meta: json!({
                                "tool_name": chk_tool,
                                "mode": mode,
                                "tol_mm": tol,
                                "probe": true,
                                "spindle": active_spindle,
                                "mt_mode": cur_mode_str,
                            }),
                            ..base.clone()
                        });
                    } else {
                        let reason = if !manual_note.trim().is_empty() {
                            manual_note.trim().to_string()
                        } else {
                            format!(
                                "OPERATOR CHECK: INSPECT TOOL '{}' FOR {}",
                                chk_tool.to_ascii_uppercase(),
                                mode.to_ascii_uppercase()
                            )
                        };
                        moves.push(Move {
                            kind: "optional_stop".into(),
                            tool_name: Some(chk_tool.clone()),
                            meta: json!({
                                "tool_name": chk_tool,
                                "mode": mode,
                                "tol_mm": tol,
                                "reason": reason,
                                "spindle": active_spindle,
                                "mt_mode": active_mode.unwrap_or("turn"),
                            }),
                            ..base.clone()
                        });
                    }
                    cur_global = [si_dia * 0.5, 0.0, safe_z_here];
                    continue;
                }

                // 1. Automated Sub-Spindle Transfer (Op 1 -> Op 2)
                if op.kind == "part_transfer" {
                    emit_wp_cancel(
                        &mut moves,
                        &mut active_wp,
                        cur_global,
                        step.index,
                        &step.title,
                        op.span.line,
                        &setup.title,
                    );
                    if active_mode != Some("turn") {
                        if active_tool.is_some() {
                            moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                            moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });
                        }
                        moves.push(Move {
                            kind: "mode_turn".into(),
                            meta: json!({ "spindle": "main", "mt_mode": "turn" }),
                            ..base.clone()
                        });
                        active_mode = Some("turn");
                    }

                    let po_tool = op.fields.get("part_off_tool").and_then(EvalVal::as_str).unwrap_or("cutoff").to_string();
                    if !tools_used.contains(&po_tool) {
                        tools_used.push(po_tool.clone());
                    }
                    let sub_grip_len = q_or(op.fields.get("sub_grip_len"), 20.0);
                    let sync_rpm = q_or(op.fields.get("sync_rpm"), 800.0);
                    let at_z = q_or(op.fields.get("at_z"), -80.0);
                    let po_speed = op.fields.get("speed").and_then(EvalVal::as_qty);
                    let (po_feed, po_fmode) = feed_args(op);
                    let po_cool = op.fields.get("coolant").and_then(EvalVal::as_str).unwrap_or("flood");
                    let empty_tool = HashMap::new();
                    let po_tf = prog.tools.get(&po_tool).unwrap_or(&empty_tool);
                    let po_width = po_tf
                        .get("width")
                        .and_then(EvalVal::as_qty)
                        .map(|q| q.value)
                        .unwrap_or(3.0);
                    let po_ref_edge = resolve_ref_edge(po_tf);
                    let po_edge_shift = po_ref_edge.blade_z_shift_mm(po_width);
                    let prog_at_z = at_z + po_edge_shift;
                    let sub_wo = op
                        .fields
                        .get("sub_work_offset")
                        .and_then(EvalVal::as_str)
                        .filter(|s| !s.is_empty())
                        .unwrap_or("G55")
                        .to_string();
                    let (c_phase_sync_on, c_phase_policy) = transfer_sync_by_pos
                        .get(&(step_pos, op_pos))
                        .copied()
                        .unwrap_or((false, "AUTO OFF - CONCENTRIC OP2"));
                    let c_phase_sync_explicit = op.fields.contains_key("c_phase_sync")
                        || op.fields.contains_key("seat_mode")
                        || op.fields.contains_key("sub_work_offset")
                        || uses_phase2_ref;
                    let seat_mode = parse_seat_mode(op.fields.get("seat_mode"))
                        .ok()
                        .flatten()
                        .unwrap_or(PartTransferSeatMode::GripLen);

                    if active_tool.as_deref() != Some(po_tool.as_str()) {
                        if active_tool.is_some() {
                            moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                        }
                        moves.push(Move {
                            kind: "rapid".into(),
                            dia: Some(si_dia),
                            x: Some(si_dia * 0.5),
                            y: Some(0.0),
                            z: Some(si_z),
                            b: Some(90.0),
                            c: Some(0.0),
                            tx: Some(1.0),
                            ty: Some(0.0),
                            tz: Some(0.0),
                            meta: json!({ "mt_turn": true, "mt_mode": "turn", "spindle": "main" }),
                            ..base.clone()
                        });
                        moves.push(Move {
                            kind: "tool_change".into(),
                            tool_name: Some(po_tool.clone()),
                            meta: build_mt_tc_meta(&po_tool, "turn", "main", &sub_wo),
                            ..base.clone()
                        });
                    }

                    // Emit synchronized transfer + part-off sequence as atomic `part_transfer` move
                    let speed_m_min = po_speed
                        .filter(|s| s.dimension == Dimension::SurfaceSpeed)
                        .map(|s| s.value)
                        .unwrap_or(110.0);
                    let speed_rpm = po_speed
                        .filter(|s| s.dimension == Dimension::SpindleSpeed)
                        .map(|s| s.value);

                    moves.push(Move {
                        kind: "part_transfer".into(),
                        tool_name: Some(po_tool.clone()),
                        dia: Some(stock_dia + 2.0 * clr_r),
                        x: Some((stock_dia + 2.0 * clr_r) * 0.5),
                        y: Some(0.0),
                        z: Some(prog_at_z),
                        b: Some(90.0),
                        c: Some(0.0),
                        tx: Some(1.0),
                        ty: Some(0.0),
                        tz: Some(0.0),
                        spindle_rpm: Some(speed_rpm.unwrap_or(sync_rpm)),
                        surface_speed_m_min: Some(speed_m_min),
                        max_rpm: Some(max_rpm),
                        feed: Some(po_feed),
                        feed_mode: Some(po_fmode),
                        coolant: Some(po_cool.to_string()),
                        meta: json!({
                            "sub_grip_len": sub_grip_len,
                            "sub_grip_len_mm": sub_grip_len,
                            "sync_rpm": sync_rpm,
                            "at_z": prog_at_z,
                            "at_z_mm": prog_at_z,
                            "physical_at_z_mm": at_z,
                            "ref_edge": po_ref_edge.as_str(),
                            "blade_z_shift_mm": po_edge_shift,
                            "part_off_tool": po_tool,
                            "part_off_width_mm": po_width,
                            "stock_dia_mm": stock_dia,
                            "start_dia_mm": stock_dia + 2.0 * clr_r,
                            "clearance_rad_mm": clr_r,
                            "sub_work_offset": sub_wo,
                            "c_phase_sync": c_phase_sync_on,
                            "c_phase_sync_policy": c_phase_policy,
                            "c_phase_sync_explicit": c_phase_sync_explicit,
                            "seat_mode": seat_mode.header_label().to_ascii_lowercase(),
                            "spindle": "sub",
                            "mt_mode": "turn",
                        }),
                        ..base.clone()
                    });

                    active_spindle = "sub";
                    active_sub_work_offset = sub_wo;
                    rear_face_z = at_z;
                    turned_id_profile = None;
                    drilled_bore_dia = 0.0;
                    active_tool = None; // Next Op 2 tool starts cleanly on sub-spindle offset
                    cur_global = [si_dia * 0.5, 0.0, at_z - 30.0];
                    continue;
                }

                // 2. Unified Turning Operations (Main Spindle Op 1 OR Sub-Spindle Op 2)
                if is_turning_op(op) {
                    emit_wp_cancel(
                        &mut moves,
                        &mut active_wp,
                        cur_global,
                        step.index,
                        &step.title,
                        op.span.line,
                        &setup.title,
                    );
                    if active_mode != Some("turn") {
                        if active_tool.is_some() {
                            moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                            moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });
                        }
                        moves.push(Move {
                            kind: "mode_turn".into(),
                            meta: json!({ "spindle": active_spindle, "mt_mode": "turn" }),
                            ..base.clone()
                        });
                        active_mode = Some("turn");
                        active_tool = None;
                    }

                    let tool_name = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("").to_string();
                    if !tool_name.is_empty() && !tools_used.contains(&tool_name) {
                        tools_used.push(tool_name.clone());
                    }

                    let tool_type = prog
                        .tools
                        .get(&tool_name)
                        .and_then(|t| t.get("type"))
                        .and_then(EvalVal::as_str)
                        .unwrap_or("");
                    let is_id_groove_op = op.kind == "groove"
                        && (op.fields.get("side").and_then(EvalVal::as_str) == Some("id")
                            || tool_type == "id_groove");
                    let is_face_groove_op = op.kind == "groove"
                        && (op.fields.get("side").and_then(EvalVal::as_str) == Some("face")
                            || tool_type == "face_groove");
                    let is_axial_turn_op = is_id_groove_op
                        || is_face_groove_op
                        || matches!(
                            op.kind.as_str(),
                            "bore_rough" | "bore_finish" | "center_drill" | "drill" | "ream" | "tap"
                        );
                    let empty_tool_map = HashMap::new();
                    let cur_tool_fields = prog.tools.get(&tool_name).unwrap_or(&empty_tool_map);
                    let has_sub_spindle_flip =
                        (active_spindle == "sub" || op.kind == "back_face")
                            && tool_sub_spindle_offset(cur_tool_fields).is_some();
                    let turn_b = if active_spindle == "sub" || has_sub_spindle_flip {
                        if is_axial_turn_op || has_sub_spindle_flip {
                            180.0
                        } else {
                            90.0
                        }
                    } else if is_axial_turn_op {
                        0.0
                    } else {
                        90.0
                    };
                    let (ttx, tty, ttz) = if active_spindle == "sub" || has_sub_spindle_flip {
                        if is_axial_turn_op || has_sub_spindle_flip {
                            (0.0, 0.0, -1.0)
                        } else {
                            (1.0, 0.0, 0.0)
                        }
                    } else if is_axial_turn_op {
                        (0.0, 0.0, 1.0)
                    } else {
                        (1.0, 0.0, 0.0)
                    };
                    let safe_z_here = if active_spindle == "sub" {
                        rear_face_z - 30.0
                    } else {
                        si_z
                    };

                    let make_turn_mv = |kind: &str,
                                        dia: Option<f64>,
                                        z: Option<f64>,
                                        r: Option<f64>,
                                        feed_opt: Option<f64>,
                                        fmode_opt: Option<String>,
                                        extra_meta: serde_json::Value|
                     -> Move {
                        let mut mobj = match extra_meta {
                            serde_json::Value::Object(m) => m,
                            _ => serde_json::Map::new(),
                        };
                        mobj.insert("mt_turn".into(), json!(true));
                        mobj.insert("mt_mode".into(), json!("turn"));
                        mobj.insert("spindle".into(), json!(active_spindle));
                        Move {
                            kind: kind.into(),
                            dia,
                            x: dia.map(|d| r4(d * 0.5)),
                            y: Some(0.0),
                            z,
                            r,
                            b: Some(turn_b),
                            c: Some(0.0),
                            tx: Some(ttx),
                            ty: Some(tty),
                            tz: Some(ttz),
                            feed: feed_opt,
                            feed_mode: fmode_opt,
                            tool_name: Some(tool_name.clone()),
                            meta: serde_json::Value::Object(mobj),
                            ..base.clone()
                        }
                    };

                    if !tool_name.is_empty() && active_tool.as_deref() != Some(tool_name.as_str()) {
                        if active_tool.is_some() {
                            moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                        }
                        moves.push(make_turn_mv("rapid", Some(si_dia), Some(safe_z_here), None, None, None, json!({})));
                        let tc_spindle = if op.kind == "back_face" { "sub" } else { active_spindle };
                        moves.push(Move {
                            kind: "tool_change".into(),
                            tool_name: Some(tool_name.clone()),
                            meta: build_mt_tc_meta(&tool_name, "turn", tc_spindle, &active_sub_work_offset),
                            ..base.clone()
                        });
                        active_tool = Some(tool_name.clone());
                    }

                    // Spindle & coolant
                    let mut op_spindle_rpm: Option<f64> = None;
                    if let Some(sp) = op.fields.get("speed").and_then(EvalVal::as_qty) {
                        let sdir = prog
                            .tools
                            .get(&tool_name)
                            .and_then(|t| {
                                t.get("mounting")
                                    .and_then(EvalVal::as_str)
                                    .and_then(|m| ToolMounting::parse(m).ok())
                                    .map(|mounting| {
                                        let hand = parse_tool_hand(t);
                                        required_spindle_dir(
                                            HeadstockSide::Left,
                                            TurretPosition::RearSlant,
                                            hand,
                                            mounting,
                                        )
                                    })
                            })
                            .unwrap_or("cw");
                        if op.kind == "tap" && sp.dimension == Dimension::SurfaceSpeed {
                            let major_dia = op
                                .fields
                                .get("spec")
                                .or_else(|| cur_tool_fields.get("spec"))
                                .and_then(EvalVal::as_str)
                                .and_then(crate::turning_geom::parse_thread_spec)
                                .map(|t| t.major_dia_mm)
                                .unwrap_or_else(|| q_or(cur_tool_fields.get("dia"), 10.0))
                                .max(0.5);
                            let resolved_rpm = ((1000.0 * sp.value) / (std::f64::consts::PI * major_dia))
                                .clamp(1.0, max_rpm)
                                .round();
                            op_spindle_rpm = Some(resolved_rpm);
                            moves.push(Move {
                                kind: "spindle".into(),
                                spindle_rpm: Some(resolved_rpm),
                                spindle_dir: Some(sdir.into()),
                                tool_name: Some(tool_name.clone()),
                                meta: json!({ "spindle": active_spindle, "mt_mode": "turn" }),
                                ..base.clone()
                            });
                        } else if sp.dimension == Dimension::SurfaceSpeed {
                            moves.push(Move {
                                kind: "spindle".into(),
                                surface_speed_m_min: Some(sp.value),
                                max_rpm: Some(max_rpm),
                                spindle_dir: Some(sdir.into()),
                                tool_name: Some(tool_name.clone()),
                                meta: json!({ "spindle": active_spindle, "mt_mode": "turn" }),
                                ..base.clone()
                            });
                        } else if sp.dimension == Dimension::SpindleSpeed {
                            op_spindle_rpm = Some(sp.value);
                            moves.push(Move {
                                kind: "spindle".into(),
                                spindle_rpm: Some(sp.value),
                                spindle_dir: Some(sdir.into()),
                                tool_name: Some(tool_name.clone()),
                                meta: json!({ "spindle": active_spindle, "mt_mode": "turn" }),
                                ..base.clone()
                            });
                        }
                    }
                    if let Some(c) = op.fields.get("coolant").and_then(EvalVal::as_str) {
                        moves.push(Move {
                            kind: "coolant".into(),
                            coolant: Some(c.into()),
                            tool_name: Some(tool_name.clone()),
                            meta: json!({ "spindle": active_spindle, "mt_mode": "turn" }),
                            ..base.clone()
                        });
                    }

                    let (feed, fmode) = feed_args(op);

                    match op.kind.as_str() {
                        "face" | "back_face" => {
                            let is_back = op.kind == "back_face" || active_spindle == "sub";
                            let from_z = q_or(op.fields.get("from_z"), if is_back { rear_face_z } else { 1.0 });
                            let to_z = q_or(op.fields.get("to_z"), if is_back { rear_face_z + 1.0 } else { 0.0 });
                            let doc = q_or(op.fields.get("doc"), 1.0).max(0.1);
                            let start_dia = stock_dia + 2.0 * clr_r;
                            if is_back {
                                // Back-face moves from `-Z` toward `+Z` (e.g. -80mm -> -79mm)
                                let mut z_cur = from_z;
                                while z_cur < to_z - 1e-6 {
                                    let z_next = (z_cur + doc).min(to_z);
                                    moves.push(make_turn_mv("rapid", Some(start_dia), Some(z_next - clr_z), None, None, None, json!({})));
                                    moves.push(make_turn_mv("rapid", Some(start_dia), Some(z_next), None, None, None, json!({})));
                                    moves.push(make_turn_mv("linear", Some(-1.0), Some(z_next), None, Some(feed), Some(fmode.clone()), json!({})));
                                    moves.push(make_turn_mv("rapid", Some(start_dia), Some(z_next - clr_z), None, None, None, json!({})));
                                    z_cur = z_next;
                                }
                                rear_face_z = to_z;
                            } else {
                                let mut z_cur = from_z;
                                while z_cur > to_z + 1e-6 {
                                    let z_next = (z_cur - doc).max(to_z);
                                    moves.push(make_turn_mv("rapid", Some(start_dia), Some(z_next + clr_z), None, None, None, json!({})));
                                    moves.push(make_turn_mv("rapid", Some(start_dia), Some(z_next), None, None, None, json!({})));
                                    moves.push(make_turn_mv("linear", Some(-1.0), Some(z_next), None, Some(feed), Some(fmode.clone()), json!({})));
                                    moves.push(make_turn_mv("rapid", Some(start_dia), Some(z_next + clr_z), None, None, None, json!({})));
                                    z_cur = z_next;
                                }
                            }
                        }
                        "turn_rough" => {
                            if let Some(pname) = op.fields.get("profile").and_then(EvalVal::as_str) {
                                if let Some(prof) = prog.profiles.get(pname) {
                                    turned_od_profile = Some(prof);
                                    let doc = q_or(op.fields.get("doc"), 2.0).max(0.1);
                                    let leave_dia = q_or(op.fields.get("leave_dia"), 0.4);
                                    let leave_z = q_or(op.fields.get("leave_z"), 0.1);
                                    if is_simple_monotonic_stepped_od(prof) {
                                        if prof.segments.len() >= 2 {
                                            let min_d = prof.segments[1..]
                                                .iter()
                                                .map(|s| s.dia_mm)
                                                .reduce(f64::min)
                                                .unwrap_or(10.0)
                                                + leave_dia;
                                            let mut cur_d = stock_dia;
                                            let mut passes = 0;
                                            while cur_d > min_d + 1e-6 && passes < 200 {
                                                passes += 1;
                                                let next_d = (cur_d - 2.0 * doc).max(min_d);
                                                let z_stop = profile_z_at_dia(prof, next_d - leave_dia) + leave_z;
                                                moves.push(make_turn_mv("rapid", Some(cur_d + 2.0 * clr_r), Some(clr_z), None, None, None, json!({})));
                                                moves.push(make_turn_mv("rapid", Some(next_d), Some(clr_z), None, None, None, json!({})));
                                                moves.push(make_turn_mv("linear", Some(next_d), Some(z_stop), None, Some(feed), Some(fmode.clone()), json!({})));
                                                moves.push(make_turn_mv("linear", Some(next_d + 2.0 * clr_r), Some(z_stop + clr_r), None, Some(feed), Some(fmode.clone()), json!({})));
                                                moves.push(make_turn_mv("rapid", Some(cur_d + 2.0 * clr_r), Some(clr_z), None, None, None, json!({})));
                                                cur_d = next_d;
                                            }
                                        }
                                    } else {
                                        let sampled = sample_profile_polyline(prof);
                                        if sampled.len() >= 2 {
                                            let min_d = sampled
                                                .iter()
                                                .skip(1)
                                                .map(|&(_, d)| d)
                                                .filter(|&d| d > 1e-3)
                                                .reduce(f64::min)
                                                .unwrap_or(10.0)
                                                + leave_dia;
                                            let safe_od = stock_dia + 2.0 * clr_r;
                                            let z_prof_min = sampled
                                                .iter()
                                                .map(|&(z, _)| z)
                                                .fold(f64::INFINITY, f64::min);
                                            let mut z_back_clear =
                                                profile_finish_min_z(setup, prog, pname, prof)
                                                    .map_or(z_prof_min, |zf| zf.min(z_prof_min));
                                            if let Some(jfz) = jaw_face_z {
                                                z_back_clear = z_back_clear.max(jfz + jaw_margin + 0.15);
                                            }
                                            let mut step_levels: Vec<f64> = Vec::new();
                                            for w in sampled.windows(2) {
                                                if (w[0].0 - w[1].0).abs() > 1e-4
                                                    && (w[0].1 - w[1].1).abs() < 1e-3
                                                    && w[0].1 > 1e-3
                                                {
                                                    let lvl = w[0].1 + leave_dia;
                                                    if lvl > min_d + 0.05 && lvl < stock_dia - 0.05 {
                                                        step_levels.push(lvl);
                                                    }
                                                }
                                            }
                                            step_levels.sort_by(|a, b| {
                                                b.partial_cmp(a).unwrap_or(std::cmp::Ordering::Equal)
                                            });
                                            step_levels.dedup_by(|a, b| (*a - *b).abs() < 0.05);

                                            let tool_fields = prog.tools.get(&tool_name);
                                            let raw_nose_r = tool_fields
                                                .and_then(|t| t.get("nose_rad"))
                                                .and_then(EvalVal::as_qty)
                                                .map(|q| q.value)
                                                .unwrap_or(0.0)
                                                .max(0.0);
                                            let hand = tool_fields.map(parse_tool_hand).unwrap_or(TurningHand::Right);
                                            let ref_pt = tool_fields
                                                .and_then(|t| t.get("reference_point"))
                                                .and_then(EvalVal::as_str)
                                                .unwrap_or("");
                                            let tip_dir = tool_fields
                                                .and_then(|t| t.get("tip_direction"))
                                                .and_then(EvalVal::as_qty)
                                                .map(|q| q.value.round() as i64)
                                                .unwrap_or_else(|| default_tip_direction(hand, false));
                                            let nose_r = if ref_pt == "nose_centre" || tip_dir == 8 {
                                                0.5 * raw_nose_r
                                            } else if tip_dir == 3 {
                                                raw_nose_r
                                            } else {
                                                0.0
                                            };
                                            let (_, mt_turret, mt_default_mounting) =
                                                crate::turning_geom::resolve_lathe_machine_layout(&prog.machine, None);
                                            let tool_env = tool_fields.and_then(|t| {
                                                build_turning_envelope_on(t, false, mt_turret, mt_default_mounting)
                                            });

                                            let mut cur_d = stock_dia;
                                            let mut passes = 0;
                                            let mut at_safe_od = false;
                                            let mut at_front_clr_z = false;

                                            while cur_d > min_d + 1e-6 && passes < 200 {
                                                passes += 1;
                                                let nominal_next = (cur_d - 2.0 * doc).max(min_d);
                                                let next_d = step_levels
                                                    .iter()
                                                    .copied()
                                                    .find(|&lvl| lvl < cur_d - 0.05 && lvl > nominal_next + 0.05)
                                                    .unwrap_or(nominal_next);
                                                let target_d = next_d - leave_dia;
                                                let intervals = od_rough_z_intervals_with_tool(
                                                    &sampled,
                                                    target_d,
                                                    leave_z,
                                                    z_back_clear,
                                                    nose_r,
                                                    tool_env.as_ref(),
                                                );
                                                for (idx_iv, &(z_right, z_left)) in intervals.iter().enumerate() {
                                                    if z_right <= z_left + 0.05 {
                                                        continue;
                                                    }
                                                    let is_front_open =
                                                        idx_iv == 0 && z_right >= sampled[0].0 - leave_z - 0.5;
                                                    if is_front_open {
                                                        if !at_front_clr_z {
                                                            if !at_safe_od {
                                                                moves.push(make_turn_mv("rapid", Some(safe_od), None, None, None, None, json!({})));
                                                            }
                                                            moves.push(make_turn_mv("rapid", Some(safe_od), Some(clr_z), None, None, None, json!({})));
                                                        }
                                                        moves.push(make_turn_mv("rapid", Some(next_d), Some(clr_z), None, None, None, json!({})));
                                                        moves.push(make_turn_mv("linear", Some(next_d), Some(z_left), None, Some(feed), Some(fmode.clone()), json!({})));
                                                        let retract_d = (next_d + 2.0 * clr_r).min(safe_od);
                                                        let retract_z = (z_left + clr_r).min(clr_z);
                                                        moves.push(make_turn_mv("linear", Some(retract_d), Some(retract_z), None, Some(feed), Some(fmode.clone()), json!({})));
                                                        moves.push(make_turn_mv("rapid", Some(retract_d), Some(clr_z), None, None, None, json!({})));
                                                        at_front_clr_z = true;
                                                        at_safe_od = retract_d >= safe_od - 1e-4;
                                                    } else {
                                                        if !at_safe_od {
                                                            moves.push(make_turn_mv("rapid", Some(safe_od), None, None, None, None, json!({})));
                                                        }
                                                        let plunge_feed = (feed * 0.5 * 1000.0).round() / 1000.0;
                                                        moves.push(make_turn_mv("rapid", Some(safe_od), Some(z_right), None, None, None, json!({})));
                                                        moves.push(make_turn_mv("linear", Some(next_d), Some(z_right), None, Some(plunge_feed), Some(fmode.clone()), json!({})));
                                                        moves.push(make_turn_mv("linear", Some(next_d), Some(z_left), None, Some(feed), Some(fmode.clone()), json!({})));
                                                        let pull_z = (z_left + clr_r.min((z_right - z_left) * 0.25)).min(z_right);
                                                        moves.push(make_turn_mv("linear", Some(safe_od), Some(pull_z), None, Some(feed), Some(fmode.clone()), json!({})));
                                                        at_safe_od = true;
                                                        at_front_clr_z = false;
                                                    }
                                                }
                                                cur_d = next_d;
                                            }
                                            if !at_safe_od {
                                                moves.push(make_turn_mv("rapid", Some(safe_od), None, None, None, None, json!({})));
                                            }
                                            if !at_front_clr_z {
                                                moves.push(make_turn_mv("rapid", Some(safe_od), Some(clr_z), None, None, None, json!({})));
                                            }
                                        }
                                    }
                                }
                            }
                        }
                        "turn_finish" => {
                            if let Some(prof) = op.fields.get("profile").and_then(EvalVal::as_str).and_then(|n| prog.profiles.get(n)) {
                                turned_od_profile = Some(prof);
                                let tool_fields = prog.tools.get(&tool_name);
                                let (_, mt_turret, mt_default_mounting) =
                                    crate::turning_geom::resolve_lathe_machine_layout(&prog.machine, None);
                                let raw_hand = tool_fields
                                    .map(|t| crate::turning_geom::resolve_effective_tool_hand(t, mt_turret, mt_default_mounting))
                                    .unwrap_or(TurningHand::Right);
                                let hand = if has_sub_spindle_flip {
                                    mirror_hand_for_sub(raw_hand)
                                } else {
                                    raw_hand
                                };
                                let nose_r = tool_fields
                                    .and_then(|t| t.get("nose_rad"))
                                    .and_then(EvalVal::as_qty)
                                    .map(|q| q.value)
                                    .unwrap_or(0.0);
                                let comp_mode = resolve_lathe_comp_mode(op, cur_tool_fields);
                                if comp_mode == LatheCompMode::Controller {
                                    let base_tip = tool_fields
                                        .and_then(|t| t.get("tip_direction"))
                                        .and_then(EvalVal::as_qty)
                                        .map(|q| q.value.round() as i64)
                                        .unwrap_or_else(|| default_tip_direction(raw_hand, false));
                                    let tip_dir = if has_sub_spindle_flip {
                                        mirror_tip_direction_for_sub(base_tip)
                                    } else {
                                        base_tip
                                    };
                                    let tnrc_clr = clr_r.max(2.5 * nose_r).max(2.0);
                                    let tnrc_z_clr = clr_z.max(2.5 * nose_r).max(2.0);
                                    let path = compensated_od_finish_path(prof, 0.0, hand);
                                    if let Some((start, path_moves)) = path {
                                        let (d0, z0) = (2.0 * start.r, start.z);
                                        let back_to_front = prof.segments.first().zip(prof.segments.last())
                                            .is_some_and(|(a, b)| a.z_mm < b.z_mm - 1e-6);
                                        let tnrc_on = tnrc_code_for_tip(tip_dir, false, back_to_front);
                                        let approach_z = if back_to_front { z0 - tnrc_z_clr } else { z0 + tnrc_z_clr };
                                        moves.push(make_turn_mv("rapid", Some(d0 + 2.0 * tnrc_clr), Some(approach_z), None, None, None, json!({})));
                                        moves.push(make_turn_mv(
                                            "linear",
                                            Some(d0),
                                            Some(z0),
                                            None,
                                            Some(feed),
                                            Some(fmode.clone()),
                                            json!({ "comp_mode": "controller", "tnrc": tnrc_on }),
                                        ));
                                        for pm in &path_moves {
                                            let (kind, r) = match pm.arc {
                                                Some((rad, true)) => ("arc_cw", Some(rad)),
                                                Some((rad, false)) => ("arc_ccw", Some(rad)),
                                                None => ("linear", None),
                                            };
                                            moves.push(make_turn_mv(
                                                kind,
                                                Some(2.0 * pm.to.r),
                                                Some(pm.to.z),
                                                r,
                                                Some(feed),
                                                Some(fmode.clone()),
                                                json!({ "comp_mode": "controller" }),
                                            ));
                                        }
                                        let last = path_moves.last().map(|m| m.to).unwrap_or(start);
                                        moves.push(make_turn_mv(
                                            "linear",
                                            Some(2.0 * last.r + 2.0 * tnrc_clr),
                                            Some(last.z),
                                            None,
                                            Some(feed),
                                            Some(fmode.clone()),
                                            json!({ "comp_mode": "controller", "tnrc": "G40" }),
                                        ));
                                        moves.push(make_turn_mv("rapid", Some(2.0 * last.r + 2.0 * tnrc_clr), Some(last.z + tnrc_z_clr), None, None, None, json!({})));
                                    }
                                } else {
                                    let path = compensated_od_finish_path(prof, nose_r, hand);
                                    if let Some((start, path_moves)) = path {
                                        let (d0, z0) = (2.0 * start.r, start.z);
                                        let back_to_front = prof.segments.first().zip(prof.segments.last())
                                            .is_some_and(|(a, b)| a.z_mm < b.z_mm - 1e-6);
                                        let approach_z = if back_to_front { z0 } else { z0 + clr_z };
                                        moves.push(make_turn_mv("rapid", Some(d0 + 2.0 * clr_r), Some(approach_z), None, None, None, json!({})));
                                        moves.push(make_turn_mv("linear", Some(d0), Some(z0), None, Some(feed), Some(fmode.clone()), json!({})));
                                        for pm in &path_moves {
                                            let (kind, r) = match pm.arc {
                                                Some((rad, true)) => ("arc_cw", Some(rad)),
                                                Some((rad, false)) => ("arc_ccw", Some(rad)),
                                                None => ("linear", None),
                                            };
                                            moves.push(make_turn_mv(kind, Some(2.0 * pm.to.r), Some(pm.to.z), r, Some(feed), Some(fmode.clone()), json!({})));
                                        }
                                        let last = path_moves.last().map(|m| m.to).unwrap_or(start);
                                        moves.push(make_turn_mv("rapid", Some(2.0 * last.r + 2.0 * clr_r), Some(last.z + clr_z), None, None, None, json!({})));
                                    }
                                }
                            }
                        }
                        "bore_rough" => {
                            if let Some(prof) = op.fields.get("profile").and_then(EvalVal::as_str).and_then(|n| prog.profiles.get(n)) {
                                turned_id_profile = Some(prof);
                                let is_udrill = crate::process_health::tool_is_udrill(cur_tool_fields);
                                let udrill_dia = q_or(cur_tool_fields.get("dia"), 0.0);
                                let has_following_finish = setup.steps.iter().any(|st| {
                                    st.ops.iter().any(|o| {
                                        o.kind == "bore_finish"
                                            && o.fields.get("profile").and_then(EvalVal::as_str)
                                                == Some(prof.name.as_str())
                                    })
                                });
                                let doc = q_or(op.fields.get("doc"), 1.0).max(0.1);
                                let default_leave_dia = if is_udrill && !has_following_finish { 0.0 } else { 0.3 };
                                let leave_dia = q_or(op.fields.get("leave_dia"), default_leave_dia).max(0.0);
                                if prof.segments.len() >= 2 {
                                    let prof_min_d = prof.segments.iter().map(|s| s.dia_mm).reduce(f64::min).unwrap_or(12.0);
                                    let max_d = prof.segments.iter().map(|s| s.dia_mm).reduce(f64::max).unwrap_or(18.0) - leave_dia;
                                    let start_d = if drilled_bore_dia > 1e-3 {
                                        prof_min_d.min(drilled_bore_dia)
                                    } else if is_udrill && udrill_dia > 1e-3 {
                                        udrill_dia.min(prof_min_d)
                                    } else {
                                        prof_min_d
                                    };
                                    // The bore from its mouth inward (the front face on the main
                                    // spindle, the rear face on the sub): each pass stops where it
                                    // gets narrower.
                                    let mut path = lathe_path::polyline(&lathe_path::explicit(prof));
                                    let from_rear = active_spindle == "sub";
                                    if path.len() >= 2 && (path[0].z < path[path.len() - 1].z) != from_rear {
                                        path.reverse();
                                    }
                                    let z_entry = if from_rear {
                                        path.first().map(|p| p.z).unwrap_or(rear_face_z) - clr_z
                                    } else {
                                        clr_z
                                    };
                                    let eff_doc = if is_udrill && drilled_bore_dia <= 1e-3 {
                                        doc.max(((max_d - start_d).abs() * 0.5) + 0.05)
                                    } else {
                                        doc
                                    };
                                    let mut pass_dias = lathe_path::bore_pass_diameters(&path, start_d, max_d, eff_doc, leave_dia);
                                    if is_udrill && pass_dias.is_empty() && max_d >= udrill_dia - 1e-6 && max_d > 0.5 {
                                        pass_dias.push(max_d);
                                    }
                                    for next_d in pass_dias {
                                        let Some(z_end) = lathe_path::bore_reach(&path, (next_d + leave_dia) / 2.0) else {
                                            continue;
                                        };
                                        let ret_d = if is_udrill {
                                            (next_d - 0.5).max(udrill_dia)
                                        } else {
                                            (next_d - 2.0 * clr_r).max(0.0)
                                        };
                                        moves.push(make_turn_mv("rapid", Some(next_d), Some(z_entry), None, None, None, json!({})));
                                        moves.push(make_turn_mv("linear", Some(next_d), Some(z_end), None, Some(feed), Some(fmode.clone()), json!({})));
                                        moves.push(make_turn_mv("linear", Some(ret_d), Some(z_end), None, Some(feed), Some(fmode.clone()), json!({})));
                                        moves.push(make_turn_mv("rapid", Some(ret_d), Some(z_entry), None, None, None, json!({})));
                                    }
                                    if max_d > 0.5 {
                                        drilled_bore_dia = drilled_bore_dia.max(max_d);
                                    }
                                }
                            }
                        }
                        "bore_finish" => {
                            if let Some(prof) = op.fields.get("profile").and_then(EvalVal::as_str).and_then(|n| prog.profiles.get(n)) {
                                turned_id_profile = Some(prof);
                                let tool_fields = prog.tools.get(&tool_name);
                                let (_, mt_turret, mt_default_mounting) =
                                    crate::turning_geom::resolve_lathe_machine_layout(&prog.machine, None);
                                let raw_hand = tool_fields
                                    .map(|t| crate::turning_geom::resolve_effective_tool_hand(t, mt_turret, mt_default_mounting))
                                    .unwrap_or(TurningHand::Right);
                                let hand = if has_sub_spindle_flip {
                                    mirror_hand_for_sub(raw_hand)
                                } else {
                                    raw_hand
                                };
                                let nose_r = tool_fields
                                    .and_then(|t| t.get("nose_rad"))
                                    .and_then(EvalVal::as_qty)
                                    .map(|q| q.value)
                                    .unwrap_or(0.0);
                                let comp_mode = resolve_lathe_comp_mode(op, cur_tool_fields);
                                let segs = lathe_path::explicit(prof);
                                if comp_mode == LatheCompMode::Controller {
                                    let base_tip = tool_fields
                                        .and_then(|t| t.get("tip_direction"))
                                        .and_then(EvalVal::as_qty)
                                        .map(|q| q.value.round() as i64)
                                        .unwrap_or_else(|| default_tip_direction(raw_hand, true));
                                    let tip_dir = if has_sub_spindle_flip {
                                        mirror_tip_direction_for_sub(base_tip)
                                    } else {
                                        base_tip
                                    };
                                    let tnrc_clr = clr_r.max(2.5 * nose_r).max(2.0);
                                    let tnrc_z_clr = clr_z.max(2.5 * nose_r).max(2.0);
                                    if let Some(first_seg) = segs.first() {
                                        let back_to_front = active_spindle == "sub";
                                        let tnrc_on = tnrc_code_for_tip(tip_dir, true, back_to_front);
                                        let z_entry = if back_to_front {
                                            first_seg.a.z - tnrc_z_clr
                                        } else {
                                            first_seg.a.z + tnrc_z_clr
                                        };
                                        let safe_bore_d = (2.0 * first_seg.a.r - 2.0 * tnrc_clr).max(0.0);
                                        moves.push(make_turn_mv("rapid", Some(safe_bore_d), Some(z_entry), None, None, None, json!({})));
                                        moves.push(make_turn_mv(
                                            "linear",
                                            Some(2.0 * first_seg.a.r),
                                            Some(first_seg.a.z),
                                            None,
                                            Some(feed),
                                            Some(fmode.clone()),
                                            json!({ "comp_mode": "controller", "tnrc": tnrc_on }),
                                        ));
                                        for seg in &segs {
                                            let (kind, rad) = match seg.arc {
                                                Some((_, r, true)) => ("arc_cw", Some(r)),
                                                Some((_, r, false)) => ("arc_ccw", Some(r)),
                                                None => ("linear", None),
                                            };
                                            moves.push(make_turn_mv(
                                                kind,
                                                Some(2.0 * seg.b.r),
                                                Some(seg.b.z),
                                                rad,
                                                Some(feed),
                                                Some(fmode.clone()),
                                                json!({ "comp_mode": "controller" }),
                                            ));
                                        }
                                        let last_pt = segs.last().unwrap().b;
                                        let ret_d = (2.0 * last_pt.r - 2.0 * tnrc_clr).max(0.0);
                                        moves.push(make_turn_mv(
                                            "linear",
                                            Some(ret_d),
                                            Some(last_pt.z),
                                            None,
                                            Some(feed),
                                            Some(fmode.clone()),
                                            json!({ "comp_mode": "controller", "tnrc": "G40" }),
                                        ));
                                        moves.push(make_turn_mv("rapid", Some(ret_d), Some(z_entry), None, None, None, json!({})));
                                    }
                                } else {
                                let is_udrill_bf = crate::process_health::tool_is_udrill(cur_tool_fields);
                                let udrill_bf_dia = q_or(cur_tool_fields.get("dia"), 0.0);
                                let apply_id_comp = !is_udrill_bf && hand != TurningHand::Right && nose_r > 1e-6;
                                let (tip_dr, tip_dz) = if apply_id_comp {
                                    let td = default_tip_direction(hand, true);
                                    tip_vector(td).map(|(r, z)| (r as f64, z as f64)).unwrap_or((1.0, 0.0))
                                } else {
                                    (0.0, 0.0)
                                };
                                if apply_id_comp && prof.segments.len() >= 2 {
                                    // Apply Tip 1 (left) / Tip 6 (neutral) ID nose compensation along outward air normals
                                    let n = prof.segments.len();
                                    let net_dz = prof.segments[n - 1].z_mm - prof.segments[0].z_mm;
                                    let dir_flip = if net_dz > 1e-6 { -1.0 } else { 1.0 };
                                    let mut seg_n: Vec<(f64, f64)> = Vec::with_capacity(n - 1);
                                    for w in prof.segments.windows(2) {
                                        let dr = (w[1].dia_mm - w[0].dia_mm) * 0.5;
                                        let dz = w[1].z_mm - w[0].z_mm;
                                        let len = dr.hypot(dz);
                                        if len < 1e-6 {
                                            seg_n.push((-1.0, 0.0));
                                        } else {
                                            seg_n.push(((dz / len) * dir_flip, (-dr / len) * dir_flip));
                                        }
                                    }
                                    let comp_pt = |idx: usize, dia: f64, z: f64| -> (f64, f64) {
                                        let (nr, nz) = if idx == 0 {
                                            seg_n[0]
                                        } else if idx >= n - 1 {
                                            *seg_n.last().unwrap()
                                        } else {
                                            let a = seg_n[idx - 1];
                                            let b = seg_n[idx];
                                            let dot = a.0 * b.0 + a.1 * b.1;
                                            if (1.0 + dot).abs() > 1e-4 {
                                                ((a.0 + b.0) / (1.0 + dot), (a.1 + b.1) / (1.0 + dot))
                                            } else {
                                                b
                                            }
                                        };
                                        let r = dia * 0.5 + nose_r * (nr + tip_dr);
                                        let zc = z + nose_r * (nz + tip_dz);
                                        (r * 2.0, zc)
                                    };
                                    let (fd, fz) = comp_pt(0, prof.segments[0].dia_mm, prof.segments[0].z_mm);
                                    let z_entry = if active_spindle == "sub" { fz - clr_z } else { clr_z };
                                    let safe_bore_d = (fd - 2.0 * clr_r).max(0.0);
                                    moves.push(make_turn_mv("rapid", Some(safe_bore_d), Some(z_entry), None, None, None, json!({})));
                                    for (idx, seg) in prof.segments.iter().enumerate() {
                                        let kind = if idx > 0 && seg.kind == "arc" && seg.radius_mm.is_some() {
                                            if seg.direction.as_deref() == Some("ccw") { "arc_ccw" } else { "arc_cw" }
                                        } else {
                                            "linear"
                                        };
                                        let (cd, cz) = comp_pt(idx, seg.dia_mm, seg.z_mm);
                                        moves.push(make_turn_mv(kind, Some(cd), Some(cz), if idx > 0 { seg.radius_mm } else { None }, Some(feed), Some(fmode.clone()), json!({})));
                                    }
                                    let (ld, lz) = comp_pt(n - 1, prof.segments[n - 1].dia_mm, prof.segments[n - 1].z_mm);
                                    let ret_d = (ld - 2.0 * clr_r).max(0.0);
                                    moves.push(make_turn_mv("linear", Some(ret_d), Some(lz), None, Some(feed), Some(fmode.clone()), json!({})));
                                    moves.push(make_turn_mv("rapid", Some(ret_d), Some(z_entry), None, None, None, json!({})));
                                } else if let Some(first_seg) = segs.first() {
                                    let z_entry = if active_spindle == "sub" {
                                        first_seg.a.z - clr_z
                                    } else {
                                        clr_z
                                    };
                                    let safe_bore_d = if is_udrill_bf {
                                        2.0 * first_seg.a.r
                                    } else {
                                        (2.0 * first_seg.a.r - 2.0 * clr_r).max(0.0)
                                    };
                                    moves.push(make_turn_mv("rapid", Some(safe_bore_d), Some(z_entry), None, None, None, json!({})));
                                    moves.push(make_turn_mv("linear", Some(2.0 * first_seg.a.r), Some(first_seg.a.z), None, Some(feed), Some(fmode.clone()), json!({})));
                                    for seg in &segs {
                                        let (kind, rad) = match seg.arc {
                                            Some((_, r, true)) => ("arc_cw", Some(r)),
                                            Some((_, r, false)) => ("arc_ccw", Some(r)),
                                            None => ("linear", None),
                                        };
                                        moves.push(make_turn_mv(kind, Some(2.0 * seg.b.r), Some(seg.b.z), rad, Some(feed), Some(fmode.clone()), json!({})));
                                    }
                                    let last_pt = segs.last().unwrap().b;
                                    let ret_d = if is_udrill_bf {
                                        (2.0 * last_pt.r - 0.5).max(udrill_bf_dia)
                                    } else {
                                        (2.0 * last_pt.r - 2.0 * clr_r).max(0.0)
                                    };
                                    moves.push(make_turn_mv("linear", Some(ret_d), Some(last_pt.z), None, Some(feed), Some(fmode.clone()), json!({})));
                                    moves.push(make_turn_mv("rapid", Some(ret_d), Some(z_entry), None, None, None, json!({})));
                                } else if let Some(first) = prof.segments.first() {
                                    let z_entry = if active_spindle == "sub" {
                                        first.z_mm - clr_z
                                    } else {
                                        clr_z
                                    };
                                    let safe_bore_d = (first.dia_mm - 2.0 * clr_r).max(0.0);
                                    moves.push(make_turn_mv("rapid", Some(safe_bore_d), Some(z_entry), None, None, None, json!({})));
                                    for seg in &prof.segments {
                                        moves.push(make_turn_mv("linear", Some(seg.dia_mm), Some(seg.z_mm), None, Some(feed), Some(fmode.clone()), json!({})));
                                    }
                                    let last = prof.segments.last().unwrap();
                                    let ret_d = (last.dia_mm - 2.0 * clr_r).max(0.0);
                                    moves.push(make_turn_mv("linear", Some(ret_d), Some(last.z_mm), None, Some(feed), Some(fmode.clone()), json!({})));
                                    moves.push(make_turn_mv("rapid", Some(ret_d), Some(z_entry), None, None, None, json!({})));
                                }
                                }
                            }
                        }
                        "groove" => {
                            let Some(z_start_raw) = op.fields.get("z_start").and_then(EvalVal::as_qty).map(|q| q.value) else {
                                cur_global = [si_dia * 0.5, 0.0, safe_z_here];
                                continue;
                            };
                            let Some(to_dia) = op.fields.get("to_dia").and_then(EvalVal::as_qty).map(|q| q.value) else {
                                cur_global = [si_dia * 0.5, 0.0, safe_z_here];
                                continue;
                            };
                            let z_start = z_start_raw + op.transform.dz;
                            let width = q_or(op.fields.get("width"), 3.0);
                            let tw = cur_tool_fields.get("width").and_then(EvalVal::as_qty).map(|q| q.value).unwrap_or(3.0);
                            let ref_edge = resolve_ref_edge(cur_tool_fields);
                            let blade_z_shift = ref_edge.blade_z_shift_mm(tw);
                            let peck = q_or(op.fields.get("peck"), 2.0).max(0.2);
                            let edge_chamfer = q_or(op.fields.get("edge_chamfer"), 0.0).max(0.0);
                            let mut stations = vec![z_start + blade_z_shift];
                            if width > tw + 0.05 {
                                let step_w = (tw * 0.75).max(0.5);
                                let mut cur_z = z_start - step_w;
                                let end_z = z_start - (width - tw);
                                while cur_z > end_z + 1e-6 {
                                    stations.push(cur_z + blade_z_shift);
                                    cur_z -= step_w;
                                }
                                stations.push(end_z + blade_z_shift);
                            }
                            if is_face_groove_op {
                                let z_face = q_or(op.fields.get("z_face"), 0.0) + op.transform.dz;
                                let z_end = q_or(op.fields.get("z_end"), z_start);
                                let z_entry = z_face + clr_z;
                                let mut dia_stations = vec![to_dia];
                                if width > tw + 0.05 {
                                    let step_w = (tw * 0.75).max(0.5);
                                    let end_d = (to_dia - 2.0 * (width - tw)).max(2.0 * tw);
                                    let mut cur_d = to_dia - 2.0 * step_w;
                                    while cur_d > end_d + 1e-6 {
                                        dia_stations.push(cur_d);
                                        cur_d -= 2.0 * step_w;
                                    }
                                    dia_stations.push(end_d);
                                }
                                let face_meta = || json!({ "tool_width_mm": tw, "groove_side": "face" });
                                for d_pos in dia_stations {
                                    moves.push(make_turn_mv("rapid", Some(d_pos), Some(z_entry), None, None, None, face_meta()));
                                    let mut cur_z_p = z_face;
                                    while cur_z_p > z_end + 1e-6 {
                                        let next_z_p = (cur_z_p - peck).max(z_end);
                                        moves.push(make_turn_mv("linear", Some(d_pos), Some(next_z_p), None, Some(feed), Some(fmode.clone()), face_meta()));
                                        if next_z_p > z_end + 1e-6 {
                                            moves.push(make_turn_mv("rapid", Some(d_pos), Some((next_z_p + 1.0).min(z_entry)), None, None, None, face_meta()));
                                        }
                                        cur_z_p = next_z_p;
                                    }
                                    moves.push(make_turn_mv("rapid", Some(d_pos), Some(z_entry), None, None, None, face_meta()));
                                }
                            } else if is_id_groove_op {
                                let from_rear = active_spindle == "sub";
                                let z_entry = if from_rear { rear_face_z - clr_z } else { clr_z };
                                let z_lo_st = stations.iter().copied().fold(z_start, f64::min);
                                let z_hi_st = stations.iter().copied().fold(z_start, f64::max);
                                let mut throat_id = if let Some(prof) = turned_id_profile {
                                    let sampled = sample_profile_polyline(prof);
                                    let mut min_d = f64::INFINITY;
                                    for &(z, d) in &sampled {
                                        let in_throat = if from_rear {
                                            z >= rear_face_z - 0.1 && z <= z_hi_st + 0.1
                                        } else {
                                            z >= z_lo_st - 0.1 && z <= 0.1
                                        };
                                        if in_throat && d > 1e-3 {
                                            min_d = min_d.min(d);
                                        }
                                    }
                                    if min_d.is_finite() { min_d } else { drilled_bore_dia }
                                } else {
                                    drilled_bore_dia
                                };
                                if throat_id <= 1e-3 {
                                    throat_id = (to_dia - 4.0).max(2.0);
                                }
                                let clr_gap = (2.0 * clr_r).min((throat_id - 1.0).max(0.4));
                                let safe_id_dia = (throat_id - clr_gap).max(0.5);
                                let local_id = throat_id.min(to_dia);
                                let id_meta = || {
                                    if cur_tool_fields.contains_key("ref_edge") {
                                        json!({ "tool_width_mm": tw, "groove_side": "id", "ref_edge": ref_edge.as_str(), "blade_z_shift_mm": blade_z_shift })
                                    } else {
                                        json!({ "tool_width_mm": tw, "groove_side": "id" })
                                    }
                                };

                                moves.push(make_turn_mv("rapid", Some(safe_id_dia), Some(z_entry), None, None, None, id_meta()));
                                for z_pos in stations {
                                    moves.push(make_turn_mv("rapid", Some(safe_id_dia), Some(z_pos), None, None, None, id_meta()));
                                    let mut cur_d = local_id;
                                    if to_dia > cur_d + 1e-6 {
                                        while cur_d < to_dia - 1e-6 {
                                            let next_d = (cur_d + 2.0 * peck).min(to_dia);
                                            moves.push(make_turn_mv("linear", Some(next_d), Some(z_pos), None, Some(feed), Some(fmode.clone()), id_meta()));
                                            if next_d < to_dia - 1e-6 {
                                                let chip_retract = (next_d - 2.0).max(safe_id_dia);
                                                moves.push(make_turn_mv("rapid", Some(chip_retract), Some(z_pos), None, None, None, id_meta()));
                                            }
                                            cur_d = next_d;
                                        }
                                    } else {
                                        moves.push(make_turn_mv("linear", Some(to_dia), Some(z_pos), None, Some(feed), Some(fmode.clone()), id_meta()));
                                    }
                                    moves.push(make_turn_mv("rapid", Some(safe_id_dia), Some(z_pos), None, None, None, id_meta()));
                                }
                                if edge_chamfer > 1e-4 {
                                    let ec = edge_chamfer.min(((to_dia - local_id) * 0.5).max(0.0));
                                    if ec > 1e-4 {
                                        let z_st_prog = z_start + blade_z_shift;
                                        let z_ch = if from_rear { z_st_prog - ec } else { z_st_prog + ec };
                                        moves.push(make_turn_mv("rapid", Some(safe_id_dia), Some(z_ch), None, None, None, id_meta()));
                                        moves.push(make_turn_mv("linear", Some(local_id), Some(z_ch), None, Some(feed), Some(fmode.clone()), id_meta()));
                                        moves.push(make_turn_mv("linear", Some(local_id + 2.0 * ec), Some(z_st_prog), None, Some(feed), Some(fmode.clone()), id_meta()));
                                        moves.push(make_turn_mv("rapid", Some(safe_id_dia), Some(z_st_prog), None, None, None, id_meta()));
                                    }
                                }
                                moves.push(make_turn_mv("rapid", Some(safe_id_dia), Some(z_entry), None, None, None, id_meta()));
                            } else {
                                let local_od = od_dia_at_z(turned_od_profile, Some(z_start), stock_dia);
                                let start_dia = local_od + 2.0 * clr_r;
                                let safe_od_dia = (stock_dia + 2.0 * clr_r).max(start_dia);
                                let od_meta = || {
                                    if cur_tool_fields.contains_key("ref_edge") {
                                        json!({ "tool_width_mm": tw, "ref_edge": ref_edge.as_str(), "blade_z_shift_mm": blade_z_shift })
                                    } else {
                                        json!({ "tool_width_mm": tw })
                                    }
                                };
                                for z_pos in stations {
                                    moves.push(make_turn_mv("rapid", Some(safe_od_dia), None, None, None, None, od_meta()));
                                    moves.push(make_turn_mv("rapid", None, Some(z_pos), None, None, None, od_meta()));
                                    moves.push(make_turn_mv("rapid", Some(start_dia), Some(z_pos), None, None, None, od_meta()));
                                    let mut cur_d = local_od;
                                    while cur_d > to_dia + 1e-6 {
                                        let next_d = (cur_d - 2.0 * peck).max(to_dia);
                                        moves.push(make_turn_mv("linear", Some(next_d), Some(z_pos), None, Some(feed), Some(fmode.clone()), od_meta()));
                                        moves.push(make_turn_mv("rapid", Some((next_d + 2.0).min(start_dia)), Some(z_pos), None, None, None, od_meta()));
                                        cur_d = next_d;
                                    }
                                    moves.push(make_turn_mv("rapid", Some(start_dia), Some(z_pos), None, None, None, od_meta()));
                                }
                                if edge_chamfer > 1e-4 {
                                    let ec = edge_chamfer.min(((local_od - to_dia) * 0.5).max(0.0));
                                    if ec > 1e-4 {
                                        let z_st_prog = z_start + blade_z_shift;
                                        let z_ch = z_st_prog + ec;
                                        moves.push(make_turn_mv("rapid", Some(safe_od_dia), None, None, None, None, od_meta()));
                                        moves.push(make_turn_mv("rapid", Some(safe_od_dia), Some(z_ch), None, None, None, od_meta()));
                                        moves.push(make_turn_mv("rapid", Some(start_dia), Some(z_ch), None, None, None, od_meta()));
                                        moves.push(make_turn_mv("linear", Some(local_od), Some(z_ch), None, Some(feed), Some(fmode.clone()), od_meta()));
                                        moves.push(make_turn_mv("linear", Some(local_od - 2.0 * ec), Some(z_st_prog), None, Some(feed), Some(fmode.clone()), od_meta()));
                                        moves.push(make_turn_mv("rapid", Some(start_dia), Some(z_st_prog), None, None, None, od_meta()));
                                    }
                                }
                            }
                        }
                        "thread" => {
                            let Some(tspec) = crate::turning_geom::resolve_lathe_thread_spec(&op.fields) else {
                                cur_global = [si_dia * 0.5, 0.0, safe_z_here];
                                continue;
                            };
                            let spec = op
                                .fields
                                .get("spec")
                                .and_then(EvalVal::as_str)
                                .unwrap_or(tspec.label.as_str());
                            let major = tspec.major_dia_mm;
                            let pitch = tspec.pitch_mm;
                            let Some(z_end) = op.fields.get("z_end").and_then(EvalVal::as_qty).map(|q| q.value) else {
                                cur_global = [si_dia * 0.5, 0.0, safe_z_here];
                                continue;
                            };
                            let side = op.fields.get("side").and_then(EvalVal::as_str).unwrap_or("od");
                            let is_id = side == "id";
                            let tdepth = tspec.thread_depth_mm(is_id);
                            let minor = (major - 2.0 * tdepth).max(0.1);
                            let z_start = q_or(op.fields.get("z_start"), 0.0);
                            let cut_dir = if z_end < z_start { -1.0 } else { 1.0 };
                            let first_pass = q_or(op.fields.get("first_pass"), 0.25).max(0.05);
                            let min_pass = q_or(op.fields.get("min_pass"), 0.05).max(0.02);
                            let spring = q_or(op.fields.get("spring_passes"), 2.0) as usize;
                            let infeed_opt = op.fields.get("infeed").and_then(EvalVal::as_str);
                            let infeed_mode = infeed_opt.unwrap_or("radial");
                            let infeed_angle = op
                                .fields
                                .get("infeed_angle")
                                .or_else(|| op.fields.get("angle"))
                                .or_else(|| op.fields.get("flank_angle"))
                                .and_then(EvalVal::as_qty)
                                .map(|q| q.value.round() as i64)
                                .unwrap_or_else(|| match infeed_opt {
                                    Some("radial") => 0,
                                    _ => tspec.default_infeed_angle_deg(),
                                });
                            let mut depths: Vec<f64> = Vec::new();
                            let max_cut_passes = ((tdepth / min_pass).ceil() as usize + 2).clamp(40, 1000);
                            let mut n = 1usize;
                            loop {
                                let mut d = (first_pass * (n as f64).sqrt()).min(tdepth);
                                if let Some(&prev) = depths.last() {
                                    if d - prev < min_pass {
                                        d = (prev + min_pass).min(tdepth);
                                    }
                                }
                                depths.push((d * 1000.0).round() / 1000.0);
                                if d >= tdepth - 1e-6 || n >= max_cut_passes {
                                    break;
                                }
                                n += 1;
                            }
                            for _ in 0..spring {
                                depths.push((tdepth * 1000.0).round() / 1000.0);
                            }
                            let run_in = q_or(op.fields.get("run_in"), 2.0 * pitch).max(pitch);
                            let lead_z = z_start - cut_dir * run_in;
                            let taper = if op.fields.contains_key("taper") {
                                q_or(op.fields.get("taper"), 0.0)
                            } else {
                                tspec.default_radial_taper_mm((z_end - lead_z).abs(), is_id, cut_dir)
                            };
                            let half_flank_deg = if infeed_angle == 60 {
                                29.5
                            } else if infeed_angle > 2 {
                                (infeed_angle as f64) * 0.5 - 0.5
                            } else {
                                0.0
                            };
                            let pass_z_starts = crate::compiler_lathe::thread_pass_z_starts_ext(
                                lead_z,
                                &depths,
                                infeed_mode,
                                spring,
                                half_flank_deg,
                                cut_dir,
                            );
                            let (start_dia, final_dia) = if is_id {
                                ((minor - 2.0 * clr_r).max(1.0), major)
                            } else {
                                (major + 2.0 * clr_r, minor)
                            };
                            moves.push(make_turn_mv("rapid", Some(start_dia), Some(lead_z), None, None, None, json!({})));
                            moves.push(make_turn_mv(
                                "cycle_thread",
                                Some(final_dia),
                                Some(z_end),
                                None,
                                Some(pitch),
                                Some("mm_rev".into()),
                                json!({
                                    "spec": spec,
                                    "form": tspec.form.as_str(),
                                    "hand": tspec.hand.as_str(),
                                    "flank_angle_deg": tspec.flank_angle_deg,
                                    "side": side,
                                    "major_dia_mm": major,
                                    "minor_dia_mm": minor,
                                    "final_dia_mm": final_dia,
                                    "thread_depth_mm": (tdepth * 1000.0).round() / 1000.0,
                                    "pitch_mm": pitch,
                                    "z_start_mm": lead_z,
                                    "z_end_mm": z_end,
                                    "length_mm": (z_end - lead_z).abs(),
                                    "passes": depths.len(),
                                    "pass_depths_mm": depths,
                                    "pass_z_starts_mm": pass_z_starts,
                                    "infeed": infeed_mode,
                                    "infeed_angle_deg": infeed_angle,
                                    "taper_mm": taper,
                                }),
                            ));
                            moves.push(make_turn_mv("rapid", Some(start_dia), Some(lead_z.max(z_end) + clr_z), None, None, None, json!({})));
                        }
                        "center_drill" | "drill" | "ream" | "tap" => {
                            let hole_z_top = q_or(
                                op.fields.get("z_start").or_else(|| op.fields.get("z_top")),
                                0.0,
                            );
                            let depth_opt = op
                                .fields
                                .get("depth")
                                .and_then(EvalVal::as_qty)
                                .map(|q| q.value)
                                .or_else(|| {
                                    op.fields
                                        .get("z_bottom")
                                        .and_then(EvalVal::as_qty)
                                        .map(|q| (hole_z_top - q.value).abs())
                                });
                            let Some(depth) = depth_opt else {
                                cur_global = [si_dia * 0.5, 0.0, safe_z_here];
                                continue;
                            };
                            let tdia_opt = cur_tool_fields
                                .get("dia")
                                .and_then(EvalVal::as_qty)
                                .map(|q| q.value);
                            if matches!(op.kind.as_str(), "drill" | "ream") {
                                if let Some(tdia) = tdia_opt {
                                    drilled_bore_dia = drilled_bore_dia.max(tdia);
                                }
                            }
                            let explicit_dref = if op.kind == "drill" {
                                resolve_explicit_depth_ref(op, cur_tool_fields)
                            } else {
                                None
                            };
                            let drill_angle = if crate::process_health::is_udrill_type(tool_type) {
                                180.0
                            } else {
                                q_or(cur_tool_fields.get("angle"), 118.0)
                            };
                            let tip_h = if op.kind == "drill"
                                && tool_type == "twist_drill"
                                && tdia_opt.unwrap_or(0.0) > 1e-6
                            {
                                drill_point_cone_height_mm(tdia_opt.unwrap_or(0.0), drill_angle)
                            } else {
                                0.0
                            };
                            let prog_depth = if explicit_dref == Some(LatheDepthRef::FullDia)
                                && tool_type == "twist_drill"
                            {
                                ((depth + tip_h) * 1000.0).round() / 1000.0
                            } else {
                                depth
                            };
                            let raw_peck = q_or(op.fields.get("peck"), 0.0);
                            // When peck >= programmed depth, the hole completes in a single continuous pass
                            // with zero pecking retracts — emit a clean continuous plunge instead of G74.
                            let peck = if raw_peck > 1e-6 && raw_peck < prog_depth - 1e-6 {
                                raw_peck
                            } else {
                                0.0
                            };
                            let (z_start_val, z_entry, z_target) = if active_spindle == "sub" {
                                let zs = q_or(op.fields.get("z_start"), rear_face_z);
                                (zs, zs - clr_z, zs + prog_depth)
                            } else {
                                let zs = q_or(op.fields.get("z_start"), 0.0);
                                (zs, zs + clr_z, zs - prog_depth)
                            };
                            let mut dmeta = json!({
                                "depth_mm": prog_depth,
                                "peck_mm": peck,
                                "retract_z_mm": z_entry,
                                "z_start_mm": z_start_val,
                                "z_bottom_mm": z_target
                            });
                            let (ckind, cycle_feed, cycle_fmode) = if op.kind == "tap" {
                                let spec = op
                                    .fields
                                    .get("spec")
                                    .or_else(|| cur_tool_fields.get("spec"))
                                    .and_then(EvalVal::as_str)
                                    .unwrap_or("");
                                let pitch = crate::turning_geom::parse_thread_spec(spec)
                                    .map(|t| t.pitch_mm)
                                    .unwrap_or_else(|| {
                                        if fmode == "mm_rev" {
                                            feed
                                        } else if let Some(rpm) = op_spindle_rpm.filter(|&r| r > 1.0) {
                                            (feed / rpm * 1000.0).round() / 1000.0
                                        } else {
                                            1.0
                                        }
                                    });
                                dmeta["pitch_mm"] = json!(pitch);
                                ("cycle_tap", pitch, "mm_rev".to_string())
                            } else if peck > 0.0 {
                                ("cycle_peck", feed, fmode.clone())
                            } else {
                                ("cycle_drill", feed, fmode.clone())
                            };
                            if let Some(dref) = explicit_dref {
                                dmeta["depth_ref"] = json!(dref.as_str());
                                dmeta["full_dia_depth_mm"] = json!(depth);
                                dmeta["tip_cone_mm"] = json!((tip_h * 1000.0).round() / 1000.0);
                            }
                            moves.push(make_turn_mv("rapid", Some(0.0), Some(z_entry), None, None, None, json!({})));
                            let mut tap_or_drill_mv = make_turn_mv(
                                ckind,
                                Some(0.0),
                                Some(z_target),
                                None,
                                Some(cycle_feed),
                                Some(cycle_fmode),
                                dmeta,
                            );
                            if op.kind == "tap" {
                                tap_or_drill_mv.spindle_rpm = op_spindle_rpm;
                            }
                            moves.push(tap_or_drill_mv);
                            moves.push(make_turn_mv("rapid", Some(0.0), Some(z_entry), None, None, None, json!({})));
                        }
                        "knurl" => {
                            let z_start = q_or(op.fields.get("z_start"), 0.0);
                            let z_end = q_or(op.fields.get("z_end"), z_start - 10.0);
                            let side = op.fields.get("side").and_then(EvalVal::as_str).unwrap_or("od");
                            let pattern = op
                                .fields
                                .get("pattern")
                                .or_else(|| cur_tool_fields.get("pattern"))
                                .and_then(EvalVal::as_str)
                                .unwrap_or("diamond");
                            let mode = op
                                .fields
                                .get("mode")
                                .or_else(|| cur_tool_fields.get("mode"))
                                .and_then(EvalVal::as_str)
                                .unwrap_or("form");
                            let pitch = q_or(
                                op.fields.get("pitch").or_else(|| cur_tool_fields.get("pitch")),
                                0.8,
                            )
                            .max(0.2);
                            let wheel_w = q_or(cur_tool_fields.get("width"), 8.0).max(1.0);
                            let default_depth = if mode == "cut" { 0.50 * pitch } else { 0.45 * pitch };
                            let depth = q_or(op.fields.get("depth"), default_depth).clamp(0.05, 3.0);
                            let knurl_feed = if op.fields.contains_key("feed") { feed } else { 0.15 };
                            let knurl_fmode = if op.fields.contains_key("feed") { fmode.clone() } else { "mm_rev".to_string() };
                            let mid_z = 0.5 * (z_start + z_end);
                            let blank_dia = op
                                .fields
                                .get("dia")
                                .and_then(EvalVal::as_qty)
                                .map(|q| q.value)
                                .unwrap_or_else(|| od_dia_at_z(turned_od_profile, Some(mid_z), stock_dia))
                                .max(2.0);
                            let start_dia = (blank_dia + 2.0 * clr_r).max(stock_dia + 2.0 * clr_r);
                            let target_dia = (blank_dia - 2.0 * depth).max(1.0);
                            let axial_span = (z_end - z_start).abs();
                            let kz_meta = json!({
                                "knurl_zone": {
                                    "pattern": pattern,
                                    "mode": mode,
                                    "side": side,
                                    "z_start_mm": z_start,
                                    "z_end_mm": z_end,
                                    "dia_mm": blank_dia,
                                    "pitch_mm": pitch,
                                    "depth_mm": depth,
                                }
                            });
                            moves.push(make_turn_mv("rapid", Some(start_dia), Some(z_start), None, None, None, json!({})));
                            moves.push(make_turn_mv(
                                "linear",
                                Some(target_dia),
                                Some(z_start),
                                None,
                                Some((knurl_feed * 0.5).max(0.03)),
                                Some(knurl_fmode.clone()),
                                if axial_span <= wheel_w + 0.1 { kz_meta.clone() } else { json!({}) },
                            ));
                            if axial_span > wheel_w + 0.1 {
                                moves.push(make_turn_mv(
                                    "linear",
                                    Some(target_dia),
                                    Some(z_end),
                                    None,
                                    Some(knurl_feed),
                                    Some(knurl_fmode.clone()),
                                    kz_meta,
                                ));
                            }
                            moves.push(make_turn_mv("rapid", Some(start_dia), Some(z_end), None, None, None, json!({})));
                        }
                        "corner_break" => {
                            let Some(corner_dia) = op
                                .fields
                                .get("at_dia")
                                .or_else(|| op.fields.get("dia"))
                                .and_then(EvalVal::as_qty)
                                .map(|q| q.value)
                            else {
                                cur_global = [si_dia * 0.5, 0.0, safe_z_here];
                                continue;
                            };
                            let Some(at_z_raw) = op.fields.get("at_z").and_then(EvalVal::as_qty).map(|q| q.value) else {
                                cur_global = [si_dia * 0.5, 0.0, safe_z_here];
                                continue;
                            };
                            let Some(size) = op.fields.get("size").and_then(EvalVal::as_qty).map(|q| q.value) else {
                                cur_global = [si_dia * 0.5, 0.0, safe_z_here];
                                continue;
                            };
                            if size > 1e-4 {
                                let at_z = at_z_raw + op.transform.dz;
                                let side = op.fields.get("side").and_then(EvalVal::as_str).unwrap_or("od");
                                let kind = op.fields.get("kind").and_then(EvalVal::as_str).unwrap_or("chamfer");
                                let is_radius = matches!(kind, "radius" | "fillet");
                                if side == "id" {
                                    let d_start = corner_dia + 2.0 * size;
                                    let z_end = at_z - size;
                                    let safe_id = (corner_dia - 2.0 * clr_r).max(0.5);
                                    let z_app = at_z + clr_z;
                                    moves.push(make_turn_mv("rapid", Some(safe_id), Some(z_app), None, None, None, json!({})));
                                    if at_z >= -0.05 {
                                        moves.push(make_turn_mv("rapid", Some(d_start), Some(z_app), None, None, None, json!({})));
                                    } else {
                                        moves.push(make_turn_mv("linear", Some(d_start), Some(z_app), None, Some(feed), Some(fmode.clone()), json!({})));
                                    }
                                    moves.push(make_turn_mv("linear", Some(d_start), Some(at_z), None, Some(feed), Some(fmode.clone()), json!({})));
                                    if is_radius {
                                        moves.push(make_turn_mv("arc_cw", Some(corner_dia), Some(z_end), Some(size), Some(feed), Some(fmode.clone()), json!({})));
                                    } else {
                                        moves.push(make_turn_mv("linear", Some(corner_dia), Some(z_end), None, Some(feed), Some(fmode.clone()), json!({})));
                                    }
                                    moves.push(make_turn_mv("linear", Some(safe_id), Some(z_end), None, Some(feed), Some(fmode.clone()), json!({})));
                                    moves.push(make_turn_mv("rapid", Some(safe_id), Some(z_app), None, None, None, json!({})));
                                } else {
                                    let d_start = (corner_dia - 2.0 * size).max(0.0);
                                    let z_end = at_z - size;
                                    let safe_od = stock_dia.max(corner_dia) + 2.0 * clr_r;
                                    let z_app = at_z + clr_z;
                                    moves.push(make_turn_mv("rapid", Some(safe_od), None, None, None, None, json!({})));
                                    moves.push(make_turn_mv("rapid", Some(safe_od), Some(z_app), None, None, None, json!({})));
                                    if at_z >= -0.05 {
                                        moves.push(make_turn_mv("rapid", Some(d_start), Some(z_app), None, None, None, json!({})));
                                    } else {
                                        moves.push(make_turn_mv("linear", Some(d_start), Some(z_app), None, Some(feed), Some(fmode.clone()), json!({})));
                                    }
                                    moves.push(make_turn_mv("linear", Some(d_start), Some(at_z), None, Some(feed), Some(fmode.clone()), json!({})));
                                    if is_radius {
                                        moves.push(make_turn_mv("arc_ccw", Some(corner_dia), Some(z_end), Some(size), Some(feed), Some(fmode.clone()), json!({})));
                                    } else {
                                        moves.push(make_turn_mv("linear", Some(corner_dia), Some(z_end), None, Some(feed), Some(fmode.clone()), json!({})));
                                    }
                                    moves.push(make_turn_mv("linear", Some(safe_od), Some(z_end), None, Some(feed), Some(fmode.clone()), json!({})));
                                    moves.push(make_turn_mv("rapid", Some(safe_od), Some(z_app), None, None, None, json!({})));
                                }
                            }
                        }
                        "part_off" => {
                            let Some(at_z) = op.fields.get("at_z").and_then(EvalVal::as_qty).map(|q| q.value) else {
                                cur_global = [si_dia * 0.5, 0.0, safe_z_here];
                                continue;
                            };
                            let to_dia = q_or(op.fields.get("to_dia"), 0.0);
                            let slow_below = q_or(op.fields.get("slow_feed_below"), 12.0);
                            let back_chamfer = q_or(op.fields.get("back_chamfer"), 0.0).max(0.0);
                            let blade_w = q_or(cur_tool_fields.get("width"), 3.0);
                            let ref_edge = resolve_ref_edge(cur_tool_fields);
                            let blade_z_shift = ref_edge.blade_z_shift_mm(blade_w);
                            let prog_at_z = at_z + blade_z_shift;
                            let po_meta = || {
                                if cur_tool_fields.contains_key("ref_edge") {
                                    json!({ "ref_edge": ref_edge.as_str(), "blade_z_shift_mm": blade_z_shift, "physical_at_z_mm": at_z })
                                } else {
                                    json!({})
                                }
                            };
                            let local_od = od_dia_at_z(turned_od_profile, Some(at_z), stock_dia);
                            let start_dia = stock_dia.max(local_od) + 2.0 * clr_r;
                            moves.push(make_turn_mv("rapid", Some(start_dia), Some(prog_at_z), None, None, None, po_meta()));
                            let bc = back_chamfer.min(((local_od - to_dia) * 0.5 - 0.1).max(0.0));
                            if bc > 1e-4 {
                                let pre_d = (local_od - 2.0 * bc - 1.0).max(to_dia);
                                moves.push(make_turn_mv("linear", Some(pre_d), Some(prog_at_z), None, Some(feed), Some(fmode.clone()), po_meta()));
                                moves.push(make_turn_mv("rapid", Some(start_dia), Some(prog_at_z), None, None, None, po_meta()));
                                moves.push(make_turn_mv("rapid", Some(start_dia), Some(prog_at_z + bc), None, None, None, po_meta()));
                                moves.push(make_turn_mv("linear", Some(local_od), Some(prog_at_z + bc), None, Some(feed), Some(fmode.clone()), po_meta()));
                                moves.push(make_turn_mv("linear", Some(local_od - 2.0 * bc), Some(prog_at_z), None, Some(feed), Some(fmode.clone()), po_meta()));
                                if slow_below > to_dia && slow_below < local_od - 2.0 * bc - 1e-4 {
                                    moves.push(make_turn_mv("linear", Some(slow_below), Some(prog_at_z), None, Some(feed), Some(fmode.clone()), po_meta()));
                                    moves.push(make_turn_mv("linear", Some(to_dia), Some(prog_at_z), None, Some((feed * 500.0).round() / 1000.0), Some(fmode.clone()), po_meta()));
                                } else {
                                    moves.push(make_turn_mv("linear", Some(to_dia), Some(prog_at_z), None, Some(feed), Some(fmode.clone()), po_meta()));
                                }
                            } else if slow_below > to_dia {
                                moves.push(make_turn_mv("linear", Some(slow_below), Some(prog_at_z), None, Some(feed), Some(fmode.clone()), po_meta()));
                                moves.push(make_turn_mv("linear", Some(to_dia), Some(prog_at_z), None, Some((feed * 500.0).round() / 1000.0), Some(fmode.clone()), po_meta()));
                            } else {
                                moves.push(make_turn_mv("linear", Some(to_dia), Some(prog_at_z), None, Some(feed), Some(fmode.clone()), po_meta()));
                            }
                            moves.push(make_turn_mv("rapid", Some(start_dia), Some(prog_at_z), None, None, None, po_meta()));
                        }
                        _ => {}
                    }
                    cur_global = [si_dia * 0.5, 0.0, safe_z_here];
                    continue;
                }

                // 3. B/C-Axis Milling Operations (inside `work_plane` or axial B=0°/180°)
                let tool_name = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("").to_string();
                if tool_name.is_empty() {
                    continue;
                }
                if !tools_used.contains(&tool_name) {
                    tools_used.push(tool_name.clone());
                }
                // `speed` may be rpm or surface speed (m/min); live tools need the rpm.
                let rpm = op_spindle_rpm(prog, op, &tool_name);
                let cool = op.fields.get("coolant").and_then(EvalVal::as_str).unwrap_or("flood");

                let op_wp = op.work_plane.clone().unwrap_or(WorkPlaneSpec {
                    name: if active_spindle == "sub" { "Sub_Axial_B180".into() } else { "Front_Axial_B0".into() },
                    tilt_a_deg: 0.0,
                    tilt_b_deg: if active_spindle == "sub" { 180.0 } else { 0.0 },
                    rotate_c_deg: 0.0,
                    origin_mm: [0.0, 0.0, if active_spindle == "sub" { rear_face_z } else { 0.0 }],
                    span: op.span,
                });
                let op_wp_opt = Some(op_wp.clone());

                if active_mode != Some("mill") {
                    if active_tool.is_some() {
                        moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                        moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });
                    }
                    moves.push(Move {
                        kind: "mode_mill".into(),
                        meta: json!({ "spindle": active_spindle, "mt_mode": "mill" }),
                        ..base.clone()
                    });
                    active_mode = Some("mill");
                    active_tool = None;
                }

                let wp_changed = !wp_same(&active_wp, &op_wp_opt);
                let need_tc = active_tool.as_deref() != Some(tool_name.as_str());
                if wp_changed || need_tc {
                    emit_wp_cancel(
                        &mut moves,
                        &mut active_wp,
                        cur_global,
                        step.index,
                        &step.title,
                        op.span.line,
                        &setup.title,
                    );
                }

                if need_tc {
                    moves.push(Move {
                        kind: "tool_change".into(),
                        tool_name: Some(tool_name.clone()),
                        meta: build_mt_tc_meta(&tool_name, "mill", active_spindle, &active_sub_work_offset),
                        ..base.clone()
                    });
                    active_tool = Some(tool_name.clone());
                }

                moves.push(Move {
                    kind: "spindle".into(),
                    spindle_rpm: Some(rpm),
                    spindle_dir: Some("cw".into()),
                    tool_name: Some(tool_name.clone()),
                    meta: json!({ "mt_mode": "mill", "spindle": active_spindle }),
                    ..base.clone()
                });
                moves.push(Move {
                    kind: "coolant".into(),
                    coolant: Some(cool.to_string()),
                    tool_name: Some(tool_name.clone()),
                    meta: json!({ "mt_mode": "mill", "spindle": active_spindle }),
                    ..base.clone()
                });

                let (origin, b_deg, c_deg) = (op_wp.origin_mm, op_wp.tilt_b_deg, op_wp.rotate_c_deg);
                let (u, v, w) = integrex_work_plane_basis(b_deg, c_deg);

                if !wp_same(&active_wp, &op_wp_opt) {
                    active_wp_idx += 1;
                    moves.push(Move {
                        kind: "work_plane_on".into(),
                        x: Some(origin[0]),
                        y: Some(origin[1]),
                        z: Some(origin[2]),
                        a: Some(0.0),
                        b: Some(r4(b_deg)),
                        c: Some(r4(c_deg)),
                        tx: Some(r4(w[0])),
                        ty: Some(r4(w[1])),
                        tz: Some(r4(w[2])),
                        work_plane: Some(op_wp.name.clone()),
                        tool_name: Some(tool_name.clone()),
                        meta: json!({
                            "index": active_wp_idx,
                            "name": op_wp.name,
                            "tilt_a_deg": 0.0,
                            "tilt_b_deg": r4(b_deg),
                            "rotate_c_deg": r4(c_deg),
                            "origin": [r4(origin[0]), r4(origin[1]), r4(origin[2])],
                            "axis": [r4(w[0]), r4(w[1]), r4(w[2])],
                            "plane_u": [r4(u[0]), r4(u[1]), r4(u[2])],
                            "plane_v": [r4(v[0]), r4(v[1]), r4(v[2])],
                            "plane_w": [r4(w[0]), r4(w[1]), r4(w[2])],
                            "mt_mode": "mill",
                            "spindle": active_spindle,
                            "sub_work_offset": active_sub_work_offset,
                        }),
                        setup_title: setup.title.clone(),
                        step_index: step.index,
                        step_title: step.title.clone(),
                        op_kind: "work_plane".into(),
                        source_line: op_wp.span.line,
                        ..Default::default()
                    });
                    active_wp = op_wp_opt;
                }

                // Lower single milling op in local work-plane coordinates via compiler_mill3
                let local_moves = lower_single_mill_op_local(prog, setup, step, op, stock_dia);
                let (mut lx, mut ly, mut lz) = (0.0, 0.0, retract_z);
                for mut lm in local_moves {
                    if matches!(lm.kind.as_str(), "tool_change" | "spindle" | "coolant") {
                        continue;
                    }
                    let nlx = lm.x.unwrap_or(lx);
                    let nly = lm.y.unwrap_or(ly);
                    let nlz = lm.z.unwrap_or(lz);
                    let g = transform_pt(origin, u, v, w, nlx, nly, nlz);

                    let mut meta_obj = match lm.meta {
                        serde_json::Value::Object(m) => m,
                        _ => serde_json::Map::new(),
                    };
                    meta_obj.insert("local_x".into(), json!(r4(nlx)));
                    meta_obj.insert("local_y".into(), json!(r4(nly)));
                    meta_obj.insert("local_z".into(), json!(r4(nlz)));
                    if let Some(ii) = lm.i { meta_obj.insert("local_i".into(), json!(r4(ii))); }
                    if let Some(jj) = lm.j { meta_obj.insert("local_j".into(), json!(r4(jj))); }
                    if let Some(rr) = lm.r { meta_obj.insert("local_r".into(), json!(r4(rr))); }
                    meta_obj.insert("plane_u".into(), json!([r4(u[0]), r4(u[1]), r4(u[2])]));
                    meta_obj.insert("plane_v".into(), json!([r4(v[0]), r4(v[1]), r4(v[2])]));
                    meta_obj.insert("plane_w".into(), json!([r4(w[0]), r4(w[1]), r4(w[2])]));
                    meta_obj.insert("work_plane".into(), json!(op_wp.name));
                    meta_obj.insert("mt_mode".into(), json!("mill"));
                    meta_obj.insert("spindle".into(), json!(active_spindle));

                    if let Some(cad_ev) = meta_obj.get("cad_event").cloned() {
                        meta_obj.insert(
                            "cad5_event".into(),
                            json!({
                                "origin": [r4(origin[0]), r4(origin[1]), r4(origin[2])],
                                "tilt_a_deg": 0.0,
                                "tilt_b_deg": r4(b_deg),
                                "rotate_c_deg": r4(c_deg),
                                "plane_u": [r4(u[0]), r4(u[1]), r4(u[2])],
                                "plane_v": [r4(v[0]), r4(v[1]), r4(v[2])],
                                "plane_w": [r4(w[0]), r4(w[1]), r4(w[2])],
                                "event": cad_ev,
                            }),
                        );
                    }

                    if matches!(lm.kind.as_str(), "arc_cw" | "arc_ccw") {
                        let cx_l = lx + lm.i.unwrap_or(0.0);
                        let cy_l = ly + lm.j.unwrap_or(0.0);
                        let gc = transform_pt(origin, u, v, w, cx_l, cy_l, nlz);
                        meta_obj.insert("arc_center".into(), json!(gc));
                    }

                    let mut post_lz = nlz;
                    if matches!(lm.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap") {
                        let r_pl = meta_obj
                            .get("r_plane_mm")
                            .and_then(|val| val.as_f64())
                            .unwrap_or(clr_z);
                        let entry = transform_pt(origin, u, v, w, nlx, nly, r_pl);
                        meta_obj.insert("entry_xyz".into(), json!(entry));
                        meta_obj.insert("r_plane_pt".into(), json!(entry));
                        post_lz = r_pl;
                    }

                    lm.x = Some(g[0]);
                    lm.y = Some(g[1]);
                    lm.z = Some(g[2]);
                    lm.a = Some(0.0);
                    lm.b = Some(r4(b_deg));
                    lm.c = Some(r4(c_deg));
                    lm.tx = Some(r4(w[0]));
                    lm.ty = Some(r4(w[1]));
                    lm.tz = Some(r4(w[2]));
                    lm.work_plane = Some(op_wp.name.clone());
                    lm.tool_name = Some(tool_name.clone());
                    lm.meta = serde_json::Value::Object(meta_obj);
                    lm.step_index = step.index;
                    lm.step_title = step.title.clone();
                    lm.setup_title = setup.title.clone();

                    moves.push(lm);
                    lx = nlx;
                    ly = nly;
                    lz = post_lz;
                    cur_global = transform_pt(origin, u, v, w, lx, ly, lz);
                }
            }
        }

        // Clean setup end: cancel any active work_plane, stop coolant & spindle
        let last_step_idx = setup.steps.last().map(|s| s.index).unwrap_or(1);
        let last_step_title = setup.steps.last().map(|s| s.title.as_str()).unwrap_or("End");
        emit_wp_cancel(
            &mut moves,
            &mut active_wp,
            cur_global,
            last_step_idx,
            last_step_title,
            setup.span.line,
            &setup.title,
        );
        let end_base = Move {
            setup_title: setup.title.clone(),
            step_index: last_step_idx,
            step_title: last_step_title.to_string(),
            op_kind: "setup_end".into(),
            source_line: setup.span.line,
            ..Default::default()
        };
        moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..end_base.clone() });
        moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..end_base });

        setups.push(SetupMotion {
            index: setup.index,
            title: setup.title.clone(),
            orientation: setup.orientation.clone(),
            work_offset,
            work_offsets: Vec::new(),
            station_order: None,
            g52_shift: None,
            datum_comments,
            soft_jaw: None,
            flipped: false,
            setup_pause: None,
            engagement_opt: None,
            moves,
        });
    }

    MotionPlan {
        program_name: prog.name.clone(),
        flavor: prog.flavor.clone(),
        material: prog.material.clone(),
        tools_used,
        tools_declared: prog.tools_declared.clone(),
        tool_declared_slots: prog.tool_declared_slots.clone(),
        setups,
    }
}

fn lower_single_mill_op_local(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    step: &ExpandedStep,
    op: &ExpandedOp,
    stock_dia: f64,
) -> Vec<Move> {
    let mut sub_stock = prog.stock.clone();
    if sub_stock.get("size").is_none() {
        let len = q_or(sub_stock.get("stick_out").or_else(|| sub_stock.get("length")), 100.0);
        sub_stock.insert(
            "size".into(),
            EvalVal::Tuple(vec![
                EvalVal::Qty(crate::units::Quantity::mm(len)),
                EvalVal::Qty(crate::units::Quantity::mm(stock_dia)),
                EvalVal::Qty(crate::units::Quantity::mm(stock_dia)),
            ]),
        );
    }

    let sub_prog = ExpandedProgram {
        spec_version: prog.spec_version.clone(),
        name: prog.name.clone(),
        flavor: "mill_3axis".into(),
        units: prog.units.clone(),
        material: prog.material.clone(),
        hardness_hb: prog.hardness_hb,
        author: prog.author.clone(),
        tool_order: Some("strict".into()),
        params: prog.params.clone(),
        machine: HashMap::new(),
        stock: sub_stock,
        tools: prog.tools.clone(),
        tools_declared: prog.tools_declared.clone(),
        tool_declared_slots: prog.tool_declared_slots.clone(),
        profiles: HashMap::new(),
        contours: prog.contours.clone(),
        points: prog.points.clone(),
        setups: vec![ExpandedSetup {
            index: setup.index,
            title: setup.title.clone(),
            orientation: "+Z".into(),
            workholding: HashMap::new(),
            datum: setup.datum.clone(),
            safety: setup.safety.clone(),
            steps: vec![ExpandedStep {
                index: step.index,
                title: step.title.clone(),
                order: Some("strict".into()),
                already_done: step.already_done,
                ops: vec![op.clone()],
                span: step.span,
            }],
            span: setup.span,
        }],
    };
    let sub_plan = compile_mill3_with_pickup_mode(&sub_prog, PickupMode::Manual);
    sub_plan
        .setups
        .into_iter()
        .next()
        .map(|s| s.moves)
        .unwrap_or_default()
}
