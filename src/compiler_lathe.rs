//! Lathe flavor compiler: lowers validated ClearNC lathe setups into neutral MotionPlan.
//! Supports:
//! - Non-monotonic & undercut OD/ID profiles (multi-interval scanline roughing + exact arc sampling)
//! - Tool-nose radius `G40` imaginary-tip compensation (exact `lathe_path` corner rolling + ISO tip quadrants 1..8)
//! - `G76` multi-pass threading (two-line Syntec/Fanuc & one-line Fanuc) alongside `G92` for both OD & ID
//! - Multi-setup Op 1 / Op 2 chuck flip & dynamic `tailstock` engage/retract
//! - `dwell` and `raw_toolpath` blocks

use std::collections::HashMap;

use serde_json::json;

use crate::compiler_mill3::{
    resolve_op_datum_pickup, resolve_setup_has_probe, PickupMode, TouchProbeSpec,
};
use crate::expander::{EvalVal, EvaluatedProfile, EvaluatedProfileSeg, ExpandedOp, ExpandedProgram, ExpandedSetup};
use crate::lathe_opt;
use crate::lathe_path;
use crate::machines::MachineProfile;
use crate::motion::{MotionPlan, Move, SetupMotion};
use crate::turning_geom::{
    required_spindle_dir, resolve_effective_tool_hand, resolve_lathe_machine_layout,
    resolve_tool_mounting, resolve_turning_stock, TailstockMode, ToolMounting, TurningHand,
    TurningToolEnvelope, TurretPosition,
};
use crate::units::Dimension;
use crate::validator::{
    drill_point_cone_height_mm, lathe_front_face_z, od_dia_at_z,
    lathe_setup_face_allowance, parse_lathe_setup_pause, parse_lathe_z_shift,
    program_uses_lathe_referencing, resolve_explicit_depth_ref,
    resolve_lathe_comp_mode, resolve_lathe_workpiece_mode, resolve_lathe_z_zero, resolve_ref_edge,
    LatheCompMode, LatheDepthRef, LatheWorkpieceMode, LatheZShiftMode,
};

/// ISO/Fanuc lathe imaginary tool-tip quadrant vector `(dr, dz)` in `(radius, Z)` coordinates.
pub fn tip_vector(direction: i64) -> Option<(i64, i64)> {
    match direction {
        1 => Some((1, 1)),
        2 => Some((1, -1)),
        3 => Some((-1, -1)),
        4 => Some((-1, 1)),
        5 => Some((0, 1)),
        6 => Some((1, 0)),
        7 => Some((0, -1)),
        8 => Some((-1, 0)),
        _ => None,
    }
}

#[derive(Debug, Clone, Copy)]
struct NoseComp {
    nose_rad: f64,
    tip_dir: i64,
    dr: f64,
    dz: f64,
    shift_from_centre: bool,
}

impl NoseComp {
    fn from_tool_on(
        tool: &HashMap<String, EvalVal>,
        side: &str,
        turret: TurretPosition,
        default_mounting: ToolMounting,
    ) -> Option<Self> {
        let nose_rad = q_or(tool.get("nose_rad"), 0.0);
        if nose_rad <= 1e-6 {
            return None;
        }
        let hand = resolve_effective_tool_hand(tool, turret, default_mounting);
        let explicit_comp = tool
            .get("nose_comp")
            .and_then(EvalVal::as_bool)
            .unwrap_or(false);
        let ref_pt = tool
            .get("reference_point")
            .and_then(EvalVal::as_str)
            .unwrap_or("");
        let has_tip_dir = tool.get("tip_direction").and_then(EvalVal::as_qty).is_some();
        // Preserve legacy golden output for right-cutting tools without explicit nose_comp/reference_point/tip_direction,
        // while automatically enabling ID nose compensation for explicit left/neutral effective hands.
        let auto_non_right_id = side == "id" && hand != TurningHand::Right;
        if !explicit_comp && ref_pt != "nose_centre" && !has_tip_dir && !auto_non_right_id {
            return None;
        }
        let tip_dir = tool
            .get("tip_direction")
            .and_then(EvalVal::as_qty)
            .map(|q| q.value.round() as i64)
            .unwrap_or_else(|| default_tip_direction(hand, side == "id"));
        let (dr, dz) = tip_vector(tip_dir)?;
        Some(Self {
            nose_rad,
            tip_dir,
            dr: dr as f64,
            dz: dz as f64,
            shift_from_centre: ref_pt == "nose_centre",
        })
    }

    fn compensate_point(&self, dia: f64, z: f64, normal_rz: Option<(f64, f64)>) -> (f64, f64) {
        let r = dia / 2.0;
        if self.shift_from_centre {
            let nr = r + self.nose_rad * self.dr;
            let nz = z + self.nose_rad * self.dz;
            return (nr * 2.0, nz);
        }
        if let Some((nx, nz)) = normal_rz {
            let r_comp = r + self.nose_rad * (nx + self.dr);
            let z_comp = z + self.nose_rad * (nz + self.dz);
            return (r_comp * 2.0, z_comp);
        }
        (dia, z)
    }
}

pub(crate) fn default_tip_direction(hand: TurningHand, is_id: bool) -> i64 {
    match (is_id, hand) {
        (false, TurningHand::Right) => 3,
        (false, TurningHand::Left) => 4,
        (false, TurningHand::Neutral) => 8,
        (true, TurningHand::Right) => 2,
        (true, TurningHand::Left) => 1,
        (true, TurningHand::Neutral) => 6,
    }
}

pub(crate) fn parse_tool_hand(tool: &HashMap<String, EvalVal>) -> TurningHand {
    tool.get("hand")
        .and_then(EvalVal::as_str)
        .and_then(|h| TurningHand::parse(h).ok())
        .unwrap_or(TurningHand::Right)
}

pub(crate) fn build_turning_envelope_on(
    tool: &HashMap<String, EvalVal>,
    is_id: bool,
    turret: TurretPosition,
    default_mounting: ToolMounting,
) -> Option<TurningToolEnvelope> {
    let insert_code = tool.get("insert").and_then(EvalVal::as_str);
    let eff_hand = resolve_effective_tool_hand(tool, turret, default_mounting);
    let approach_deg = tool
        .get("approach")
        .and_then(EvalVal::as_qty)
        .map(|q| q.value);
    let nose_r = q_or(tool.get("nose_rad"), 0.0).max(0.0);
    TurningToolEnvelope::from_tool_params(
        insert_code,
        Some(eff_hand.as_str()),
        approach_deg,
        nose_r,
        is_id,
    )
    .ok()
}

/// The profile with its corner `chamfer` / `fillet` modifiers turned into explicit line and arc
/// segments, for the finishing paths that walk `segments` vertex by vertex. Without this those
/// paths cut the sharp corner the modifier was meant to remove.
fn with_explicit_corners(prof: &EvaluatedProfile) -> EvaluatedProfile {
    let has_blend = prof.segments.iter().any(|s| {
        s.chamfer_mm.is_some_and(|c| c > 1e-9) || s.fillet_mm.is_some_and(|f| f > 1e-9)
    });
    let segs = lathe_path::explicit(prof);
    let Some(first) = segs.first().filter(|_| has_blend) else {
        return prof.clone();
    };
    let mut out = Vec::with_capacity(segs.len() + 1);
    out.push(EvaluatedProfileSeg {
        dia_mm: first.a.r * 2.0,
        z_mm: first.a.z,
        chamfer_mm: None,
        fillet_mm: None,
        ..prof.segments[0].clone()
    });
    for s in &segs {
        out.push(EvaluatedProfileSeg {
            kind: if s.arc.is_some() { "arc" } else { "line" }.into(),
            dia_mm: s.b.r * 2.0,
            z_mm: s.b.z,
            radius_mm: s.arc.map(|(_, r, _)| r),
            chamfer_mm: None,
            fillet_mm: None,
            direction: s.arc.map(|(_, _, cw)| if cw { "cw" } else { "ccw" }.to_string()),
        });
    }
    EvaluatedProfile { segments: out, ..prof.clone() }
}

/// Compute exact corner-rolled nose-radius compensated OD finish path for `right` (Tip 3),
/// `left` (Tip 4: mirrored Z offset), and `neutral` (Tip 8: radial-only, zero Z-shift from nose center).
///
/// For standard front-to-back `hand: right` profiles, delegates directly to `lathe_path::nose_compensated`
/// with zero floating-point drift (preserving all legacy golden controller regression hashes byte-for-byte).
pub(crate) fn compensated_od_finish_path(
    prof: &EvaluatedProfile,
    nose_r: f64,
    hand: TurningHand,
) -> Option<(lathe_path::P, Vec<lathe_path::Move2>)> {
    let segs = lathe_path::explicit(prof);
    if segs.is_empty() {
        return None;
    }
    let reversed = segs.first().unwrap().a.z < segs.last().unwrap().b.z - 1e-6;
    if hand == TurningHand::Right && !reversed {
        return lathe_path::nose_compensated(&segs, nose_r)
            .or_else(|| lathe_path::nose_compensated(&segs, 0.0));
    }

    let work_segs: Vec<lathe_path::Seg> = if reversed {
        segs.iter()
            .rev()
            .map(|s| lathe_path::Seg {
                a: s.b,
                b: s.a,
                arc: s.arc.map(|(c, rad, cw)| (c, rad, !cw)),
            })
            .collect()
    } else {
        segs
    };

    let (mut start, mut path_moves, used_nose_r) =
        if let Some((s, m)) = lathe_path::nose_compensated(&work_segs, nose_r) {
            (s, m, nose_r)
        } else if let Some((s, m)) = lathe_path::nose_compensated(&work_segs, 0.0) {
            (s, m, 0.0)
        } else {
            return None;
        };

    // `lathe_path::nose_compensated` shifts nose center C by (-R, -R) for Tip 3 (right-hand OD).
    // Convert Tip 3 -> Tip 4 (left-hand: +2R in Z) or Tip 8 (neutral: +R in Z, radial-only).
    let z_shift = if used_nose_r > 1e-9 {
        match hand {
            TurningHand::Right => 0.0,
            TurningHand::Left => 2.0 * used_nose_r,
            TurningHand::Neutral => used_nose_r,
        }
    } else {
        0.0
    };
    if z_shift.abs() > 1e-9 {
        start.z += z_shift;
        for pm in &mut path_moves {
            pm.to.z += z_shift;
        }
    }

    if reversed && !path_moves.is_empty() {
        let mut pts = Vec::with_capacity(path_moves.len() + 1);
        pts.push(start);
        for pm in &path_moves {
            pts.push(pm.to);
        }
        let rev_start = *pts.last().unwrap();
        let mut rev_moves = Vec::with_capacity(path_moves.len());
        for i in (0..path_moves.len()).rev() {
            rev_moves.push(lathe_path::Move2 {
                to: pts[i],
                arc: path_moves[i].arc.map(|(rad, cw)| (rad, !cw)),
            });
        }
        Some((rev_start, rev_moves))
    } else {
        Some((start, path_moves))
    }
}

pub(crate) fn tnrc_code_for_tip(tip_dir: i64, is_id: bool, reversed: bool) -> &'static str {
    match (is_id, tip_dir) {
        (false, 3) => "G42",
        (false, 4) => "G41",
        (true, 2) => "G41",
        (true, 1) => "G42",
        (false, _) => {
            if reversed {
                "G41"
            } else {
                "G42"
            }
        }
        (true, _) => {
            if reversed {
                "G42"
            } else {
                "G41"
            }
        }
    }
}

pub fn compile_lathe(prog: &ExpandedProgram) -> MotionPlan {
    compile_lathe_with_options(prog, None, PickupMode::Manual)
}

pub fn compile_lathe_with_machine(
    prog: &ExpandedProgram,
    machine: Option<&MachineProfile>,
) -> MotionPlan {
    compile_lathe_with_options(prog, machine, PickupMode::Manual)
}

pub fn compile_lathe_with_options(
    prog: &ExpandedProgram,
    machine: Option<&MachineProfile>,
    pickup_mode: PickupMode,
) -> MotionPlan {
    let stock_spec = resolve_turning_stock(&prog.stock, 40.0);
    let stock_dia = stock_spec.envelope_dia_mm;
    let (headstock, turret, default_mounting) =
        resolve_lathe_machine_layout(&prog.machine, machine);
    let machine_tailstock_override = prog
        .machine
        .get("tailstock")
        .or_else(|| prog.machine.get("tailstock_mode"))
        .and_then(EvalVal::as_str)
        .and_then(|s| TailstockMode::parse(s).ok());
    let uses_phase1_ref = program_uses_lathe_referencing(prog);
    let mut tools_used = Vec::new();
    let mut setups = Vec::new();
    // setup_index -> (work_offset, cumulative_g52_z_mm, Option<(part_off_at_z, blade_width, setup_front_z)>)
    let mut prev_setup_info: HashMap<usize, (String, f64, Option<(f64, f64, f64)>)> = HashMap::new();
    // setup_index -> (bore dia, full-diameter bore depth from that setup's front face)
    let mut setup_bores: HashMap<usize, (f64, f64)> = HashMap::new();
    // setup_index -> conservative machined OD/ID envelope for stock-aware Op 2 clipping
    let mut prev_stock_states: HashMap<usize, crate::op2_stock_clip::LatheSetupStockState> =
        HashMap::new();
    // A tube or pre-bored bar: `id`, `pre_bore`, and `bore` all name the existing through bore.
    let stock_bore = q_or(
        prog.stock
            .get("id")
            .or_else(|| prog.stock.get("pre_bore"))
            .or_else(|| prog.stock.get("bore")),
        0.0,
    )
    .max(0.0);

    for setup in &prog.setups {
        let z_zero_mode = resolve_lathe_z_zero(setup);
        let is_back_datum = z_zero_mode.is_back_datum();
        let front_z = lathe_front_face_z(prog, setup);
        let (si_dia, si_z) = match setup.safety.get("safe_index") {
            Some(EvalVal::Tuple(t)) if t.len() == 2 => (
                t[0].as_qty().map(|q| q.value).unwrap_or(stock_dia + 80.0),
                t[1].as_qty().map(|q| q.value).unwrap_or(front_z + 50.0),
            ),
            _ => (stock_dia + 80.0, front_z + 50.0),
        };
        let clr_r = q_or(setup.safety.get("clearance_rad"), 2.0);
        let clr_z = q_or(setup.safety.get("clearance_z"), 2.0);
        let front_clr_z = front_z + clr_z;
        let max_rpm = q_or(setup.safety.get("max_spindle"), 2500.0);
        let jaw_face_z = setup
            .workholding
            .get("jaw_face_z")
            .and_then(EvalVal::as_qty)
            .map(|q| q.value)
            .or(if is_back_datum { Some(0.0) } else { None });
        let jaw_margin = q_or(setup.safety.get("jaw_margin"), 2.0);
        let flipped = crate::validator::lathe_setup_flipped(setup);

        // Resolve work_offset & automatic remaining_stock G52/TRANS work shift
        let wp_mode = resolve_lathe_workpiece_mode(setup);
        let from_setup_idx = setup
            .workholding
            .get("from_setup")
            .and_then(EvalVal::as_qty)
            .map(|q| q.value.round() as usize)
            .or_else(|| if setup.index > 1 { Some(setup.index - 1) } else { None });
        let explicit_wo = setup
            .datum
            .get("work_offset")
            .and_then(EvalVal::as_str)
            .map(str::to_string);
        let z_shift_opt = parse_lathe_z_shift(setup).ok().flatten();
        let z_shift_mode = z_shift_opt.unwrap_or(LatheZShiftMode::Auto);
        let setup_face_alw = lathe_setup_face_allowance(setup);
        let setup_pause = parse_lathe_setup_pause(setup)
            .ok()
            .flatten()
            .map(|p| p.as_str().to_string());
        let prev_info = from_setup_idx.and_then(|idx| prev_setup_info.get(&idx));
        let work_offset = if let Some(wo) = explicit_wo.clone() {
            wo
        } else if setup.index > 1
            && wp_mode == LatheWorkpieceMode::RemainingStock
            && z_shift_mode != LatheZShiftMode::Manual
        {
            prev_info
                .map(|(pwo, _, _)| pwo.clone())
                .unwrap_or_else(|| format!("G{}", 53 + setup.index))
        } else {
            format!("G{}", 53 + setup.index)
        };
        let g52_shift: Option<[f64; 3]> = if setup.index > 1
            && wp_mode == LatheWorkpieceMode::RemainingStock
            && z_shift_mode != LatheZShiftMode::Manual
        {
            if let Some((prev_wo, prev_cum_z, Some((po_z, bw, prev_front_z)))) = prev_info {
                let same_wo = work_offset == *prev_wo || z_shift_opt == Some(LatheZShiftMode::Auto);
                if same_wo {
                    // Accumulate prior setup's cumulative shift when sharing the same base work offset,
                    // plus previous part length, parting blade kerf, and this setup's face clean-up allowance.
                    let base_z = if work_offset == *prev_wo { *prev_cum_z } else { 0.0 };
                    let part_off_len = (prev_front_z - po_z).abs();
                    let shift_z = ((base_z - (part_off_len + bw + setup_face_alw)) * 1000.0).round() / 1000.0;
                    Some([0.0, 0.0, shift_z])
                } else {
                    None
                }
            } else {
                None
            }
        } else {
            None
        };

        // Pre-scan setup ops for per-tool referencing metadata (controller TNRC, depth_ref)
        // so the Referencing Summary Comment Block reflects op-level overrides accurately.
        let mut tool_ctrl_tnrc: HashMap<String, (&'static str, i64)> = HashMap::new();
        let mut tool_depth_ref_used: HashMap<String, LatheDepthRef> = HashMap::new();
        if uses_phase1_ref {
            for st in &setup.steps {
                for op in &st.ops {
                    let tn = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("");
                    if tn.is_empty() {
                        continue;
                    }
                    let Some(tf) = prog.tools.get(tn) else {
                        continue;
                    };
                    if matches!(op.kind.as_str(), "turn_finish" | "bore_finish")
                        && resolve_lathe_comp_mode(op, tf) == LatheCompMode::Controller
                    {
                        let is_id = op.kind == "bore_finish";
                        let hand = resolve_effective_tool_hand(tf, turret, default_mounting);
                        let tip_dir = tf
                            .get("tip_direction")
                            .and_then(EvalVal::as_qty)
                            .map(|q| q.value.round() as i64)
                            .unwrap_or_else(|| default_tip_direction(hand, is_id));
                        let reversed = op
                            .fields
                            .get("profile")
                            .and_then(EvalVal::as_str)
                            .and_then(|pn| prog.profiles.get(pn))
                            .and_then(|pr| pr.segments.first().zip(pr.segments.last()))
                            .is_some_and(|(a, b)| a.z_mm < b.z_mm - 1e-6);
                        tool_ctrl_tnrc
                            .insert(tn.to_string(), (tnrc_code_for_tip(tip_dir, is_id, reversed), tip_dir));
                    }
                    if op.kind == "drill" {
                        if let Some(dref) = resolve_explicit_depth_ref(op, tf) {
                            tool_depth_ref_used.insert(tn.to_string(), dref);
                        }
                    }
                }
            }
        }

        let bore_finish_profiles: std::collections::HashSet<String> = setup
            .steps
            .iter()
            .flat_map(|st| st.ops.iter())
            .filter(|op| op.kind == "bore_finish")
            .filter_map(|op| op.fields.get("profile").and_then(EvalVal::as_str))
            .map(str::to_string)
            .collect();

        let mut moves = Vec::new();
        let mut active_tool: Option<String> = None;
        let mut turned_od_profile: Option<&EvaluatedProfile> = None;
        let mut turned_id_profile: Option<&EvaluatedProfile> = None;
        let prev_setup_ref = from_setup_idx
            .and_then(|k| prog.setups.iter().find(|s| s.index == k));
        let op2_stock_clip = crate::op2_stock_clip::clip_lathe_op2_stock(
            &prev_stock_states,
            prog,
            prev_setup_ref,
            setup,
            from_setup_idx,
            wp_mode,
            flipped,
            is_back_datum,
            front_z,
            stock_dia,
            stock_bore,
            setup_face_alw,
        );
        // The bore this setup starts with: the stock's own, or one drilled in `from_setup` that
        // reaches this setup's front face (all of it re-chucked the same way round; flipped, only
        // if it went right through; on the remaining bar, only the part past the part-off).
        let carried_bore = from_setup_idx
            .and_then(|k| {
                let &(dia, depth) = setup_bores.get(&k)?;
                let part_off = prev_setup_info.get(&k).and_then(|(_, _, po)| *po);
                match wp_mode {
                    LatheWorkpieceMode::Stock => None,
                    LatheWorkpieceMode::Parted => {
                        let part_len = part_off.map(|(at_z, _, fz)| (fz - at_z).abs());
                        if !flipped {
                            Some((dia, depth))
                        } else {
                            part_len.filter(|&l| depth >= l - 0.01).map(|l| (dia, l))
                        }
                    }
                    LatheWorkpieceMode::RemainingStock => {
                        let (at_z, blade_w, fz) = part_off?;
                        let rest = depth - ((fz - at_z).abs() + blade_w);
                        (rest > 0.01).then_some((dia, rest))
                    }
                }
            })
            .or_else(|| {
                op2_stock_clip
                    .as_ref()
                    .filter(|c| c.carried_bore_dia > 1e-3)
                    .map(|c| (c.carried_bore_dia, c.carried_bore_depth))
            });
        let mut op2_drilled_bore_dia: f64 = 0.0;
        let mut drilled_bore_dia: f64 = stock_bore.max(carried_bore.map_or(0.0, |b| b.0));
        let mut drilled_bore_depth: f64 = if stock_bore > 0.0 {
            f64::INFINITY
        } else {
            carried_bore.map_or(0.0, |b| b.1)
        };
        // Strictly finite drilled/reamed bore state (separate from infinite tubular `stock_bore`
        // and from `bore_rough` profiles, which `LatheSetupStockState` already records per-Z).
        let mut actual_drill_dia: f64 = carried_bore
            .filter(|b| b.1.is_finite() && b.1 > 1e-3)
            .map_or(0.0, |b| b.0);
        let mut actual_drill_depth: f64 = carried_bore
            .filter(|b| b.1.is_finite() && b.1 > 1e-3)
            .map_or(0.0, |b| b.1);
        let mut setup_part_off: Option<(f64, f64, f64)> = None;

        let build_tool_change_meta = |tname: &str, tf: &HashMap<String, EvalVal>, is_id_op: bool| {
            let nose_comp_info = NoseComp::from_tool_on(
                tf,
                if is_id_op { "id" } else { "od" },
                turret,
                default_mounting,
            );
            let mut meta = json!({
                "nose_comp": nose_comp_info.is_some(),
                "tip_direction": nose_comp_info.map(|c| c.tip_dir),
            });
            if uses_phase1_ref {
                let tt = tf.get("type").and_then(EvalVal::as_str).unwrap_or("");
                meta["tool_type"] = json!(tt);
                if matches!(tt, "od_turn" | "id_bore") {
                    let is_id = tt == "id_bore";
                    let hand = resolve_effective_tool_hand(tf, turret, default_mounting);
                    let eff_tip = tf
                        .get("tip_direction")
                        .and_then(EvalVal::as_qty)
                        .map(|q| q.value.round() as i64)
                        .unwrap_or_else(|| default_tip_direction(hand, is_id));
                    let nr = q_or(tf.get("nose_rad"), 0.0).max(0.0);
                    meta["eff_tip_direction"] = json!(eff_tip);
                    meta["nose_rad_mm"] = json!(nr);
                    if let Some(&(tnrc, td)) = tool_ctrl_tnrc.get(tname) {
                        meta["comp_mode"] = json!("controller");
                        meta["tnrc"] = json!(tnrc);
                        meta["eff_tip_direction"] = json!(td);
                    } else if crate::validator::parse_lathe_comp_mode(tf.get("comp_mode")).ok().flatten() == Some(LatheCompMode::Controller) {
                        meta["comp_mode"] = json!("controller");
                        meta["tnrc"] = json!(tnrc_code_for_tip(eff_tip, is_id, false));
                    } else {
                        meta["comp_mode"] = json!("cam");
                    }
                } else if matches!(tt, "part_off" | "od_groove" | "id_groove" | "face_groove") {
                    let re = resolve_ref_edge(tf);
                    let bw = q_or(tf.get("width"), 3.0);
                    meta["ref_edge"] = json!(re.as_str());
                    meta["ref_edge_label"] = json!(re.header_label());
                    meta["blade_width_mm"] = json!(bw);
                } else if matches!(tt, "twist_drill" | "center_drill" | "spot_drill" | "u_drill" | "indexable_drill") {
                    if let Some(&dref) = tool_depth_ref_used.get(tname) {
                        meta["depth_ref"] = json!(dref.as_str());
                    } else if let Ok(Some(dref)) = crate::validator::parse_depth_ref(tf.get("depth_ref")) {
                        meta["depth_ref"] = json!(dref.as_str());
                    }
                }
                if let Some(so) = tf.get("second_offset").and_then(EvalVal::as_qty) {
                    meta["second_offset"] = json!(so.value.round() as usize);
                }
            }
            meta
        };

        for step in &setup.steps {
            for op in &step.ops {
                let base = Move {
                    setup_title: setup.title.clone(),
                    step_index: step.index,
                    step_title: step.title.clone(),
                    op_kind: op.kind.clone(),
                    source_line: op.span.line,
                    transform_label: op.transform.label.clone(),
                    ..Default::default()
                };

                if op.kind == "tailstock" {
                    let action = op
                        .fields
                        .get("action")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("retract");
                    let center_z = op
                        .fields
                        .get("center_z")
                        .and_then(EvalVal::as_qty)
                        .map(|q| q.value);
                    let mode = op
                        .fields
                        .get("mode")
                        .and_then(EvalVal::as_str);
                    // Always stop coolant, index to safe_index, and stop spindle before quill motion
                    // (mandatory for Okuma Alarm-A 1749, Haas NGC, and DMG MORI servo interlocks).
                    moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                    moves.push(Move { kind: "rapid".into(), dia: Some(si_dia), z: Some(si_z), ..base.clone() });
                    moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });
                    let mut meta = json!({
                        "action": action,
                        "center_z_mm": center_z,
                    });
                    if let Some(m) = mode {
                        meta["mode"] = json!(m);
                    } else if let Some(tm) = machine_tailstock_override {
                        if tm == TailstockMode::ManualOperator {
                            meta["mode"] = json!("manual");
                        } else if tm.is_programmable() {
                            meta["mode"] = json!("auto");
                        }
                    }
                    moves.push(Move {
                        kind: "tailstock".into(),
                        meta,
                        ..base
                    });
                    continue;
                }

                if op.kind == "dwell" {
                    let secs = q_or(op.fields.get("seconds"), 0.5).max(0.0);
                    moves.push(Move {
                        kind: "dwell".into(),
                        meta: json!({ "seconds": secs }),
                        ..base
                    });
                    continue;
                }

                if op.kind == "bar_stop" {
                    let stop_tool = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("").to_string();
                    let empty_tool = HashMap::new();
                    let tf = prog.tools.get(&stop_tool).unwrap_or(&empty_tool);
                    if !stop_tool.is_empty() && !tools_used.contains(&stop_tool) {
                        tools_used.push(stop_tool.clone());
                    }
                    let stop_z = q_or(op.fields.get("z"), front_z);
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
                    moves.push(Move { kind: "rapid".into(), dia: Some(si_dia), z: Some(si_z), ..base.clone() });
                    moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });
                    if !stop_tool.is_empty() && active_tool.as_deref() != Some(stop_tool.as_str()) {
                        moves.push(Move {
                            kind: "tool_change".into(),
                            tool_name: Some(stop_tool.clone()),
                            meta: build_tool_change_meta(&stop_tool, tf, false),
                            ..base.clone()
                        });
                        active_tool = Some(stop_tool.clone());
                    }
                    moves.push(Move {
                        kind: "rapid".into(),
                        dia: Some(stop_dia),
                        z: Some(clr_stop_z),
                        meta: json!({ "bar_stop": true }),
                        ..base.clone()
                    });
                    moves.push(Move {
                        kind: "linear".into(),
                        dia: Some(stop_dia),
                        z: Some(stop_z),
                        feed: Some(stop_feed),
                        feed_mode: Some("mm_min".into()),
                        meta: json!({ "bar_stop": true }),
                        ..base.clone()
                    });
                    moves.push(Move {
                        kind: "pause".into(),
                        meta: json!({
                            "reason": note,
                            "bar_stop": true,
                            "z_mm": stop_z,
                            "dia_mm": stop_dia,
                        }),
                        ..base.clone()
                    });
                    moves.push(Move {
                        kind: "rapid".into(),
                        dia: Some(stop_dia),
                        z: Some(clr_stop_z),
                        meta: json!({ "bar_stop": true }),
                        ..base.clone()
                    });
                    moves.push(Move {
                        kind: "rapid".into(),
                        dia: Some(si_dia),
                        z: Some(si_z),
                        meta: json!({ "bar_stop": true }),
                        ..base.clone()
                    });
                    continue;
                }

                if op.kind == "locate_datum" {
                    let loc_wo = op
                        .fields
                        .get("work_offset")
                        .and_then(EvalVal::as_str)
                        .filter(|s| !s.is_empty())
                        .unwrap_or(&work_offset)
                        .to_string();
                    let wo_num: u64 = loc_wo
                        .trim()
                        .trim_start_matches(['G', 'g'])
                        .parse()
                        .unwrap_or(53 + setup.index as u64);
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
                    let (feature_kind, expected_z, probe_dia, z_tol) = match op.fields.get("z") {
                        Some(EvalVal::Call { name, kwargs, .. }) => {
                            let fk = name.to_ascii_lowercase();
                            let ez = q_or(kwargs.get("expected_z"), front_z);
                            let pd = q_or(
                                kwargs.get("at_dia"),
                                (stock_dia * 0.5).max(10.0),
                            );
                            let tl = q_or(kwargs.get("tol"), q_or(op.fields.get("tol"), 0.5));
                            (fk, ez, pd, tl)
                        }
                        _ => (
                            "front_face".to_string(),
                            front_z,
                            (stock_dia * 0.5).max(10.0),
                            q_or(op.fields.get("tol"), 0.5),
                        ),
                    };

                    moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                    moves.push(Move { kind: "rapid".into(), dia: Some(si_dia), z: Some(si_z), ..base.clone() });
                    moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });

                    if resolved_pickup == PickupMode::Probe && !probe_tool.is_empty() {
                        let empty_tool = HashMap::new();
                        let tf = prog.tools.get(&probe_tool).unwrap_or(&empty_tool);
                        let probe_spec = TouchProbeSpec::from_tool(&probe_tool, tf);
                        if !tools_used.contains(&probe_tool) {
                            tools_used.push(probe_tool.clone());
                        }
                        if active_tool.as_deref() != Some(probe_tool.as_str()) {
                            moves.push(Move {
                                kind: "tool_change".into(),
                                tool_name: Some(probe_tool.clone()),
                                meta: build_tool_change_meta(&probe_tool, tf, false),
                                ..base.clone()
                            });
                            active_tool = Some(probe_tool.clone());
                        }
                        let safe_od = stock_dia.max(probe_dia) + 2.0 * clr_r.max(5.0);
                        let app_z = expected_z + clr_z.max(5.0);
                        if feature_kind == "shoulder" || app_z < front_z - 1e-6 {
                            moves.push(Move {
                                kind: "rapid".into(),
                                dia: Some(safe_od),
                                z: None,
                                meta: json!({ "locate_datum": true }),
                                ..base.clone()
                            });
                            moves.push(Move {
                                kind: "rapid".into(),
                                dia: Some(safe_od),
                                z: Some(app_z),
                                meta: json!({ "locate_datum": true }),
                                ..base.clone()
                            });
                        }
                        moves.push(Move {
                            kind: "rapid".into(),
                            dia: Some(probe_dia),
                            z: Some(app_z),
                            meta: json!({ "locate_datum": true }),
                            ..base.clone()
                        });
                        let mut probe_meta = json!({
                            "locate_datum": true,
                            "feature": feature_kind,
                            "expected_z_mm": expected_z,
                            "dia_mm": probe_dia,
                            "tol_mm": z_tol,
                            "work_offset": loc_wo,
                            "wo_num": wo_num,
                        });
                        probe_spec.inject_meta(&mut probe_meta);
                        moves.push(Move {
                            kind: "probe_datum_z".into(),
                            dia: Some(probe_dia),
                            z: Some(expected_z),
                            feed: probe_spec.measure_feed_mm_min,
                            tool_name: Some(probe_tool.clone()),
                            meta: probe_meta,
                            ..base.clone()
                        });
                        moves.push(Move {
                            kind: "rapid".into(),
                            dia: Some(safe_od),
                            z: Some(app_z),
                            meta: json!({ "locate_datum": true }),
                            ..base.clone()
                        });
                        moves.push(Move {
                            kind: "rapid".into(),
                            dia: Some(si_dia),
                            z: Some(si_z),
                            meta: json!({ "locate_datum": true }),
                            ..base.clone()
                        });
                    } else {
                        let reason = if !manual_note.trim().is_empty() {
                            format!(
                                "MANUAL Z0 LOCATE: {} SET {} Z0 EXPECTED Z={:.2}MM",
                                manual_note.trim(),
                                loc_wo,
                                expected_z
                            )
                        } else {
                            format!(
                                "MANUAL Z0 LOCATE ({} ON {}): SET {} Z0 EXPECTED Z={:.2}MM",
                                manual_method, feature_kind, loc_wo, expected_z
                            )
                        };
                        moves.push(Move {
                            kind: "pause".into(),
                            meta: json!({
                                "reason": reason,
                                "locate_datum": true,
                                "work_offset": loc_wo,
                                "feature": feature_kind,
                                "expected_z_mm": expected_z,
                                "tol_mm": z_tol,
                                "manual_method": manual_method,
                            }),
                            ..base.clone()
                        });
                    }
                    continue;
                }

                if op.kind == "check_tool" {
                    let chk_tool = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("").to_string();
                    let mode = op.fields.get("mode").and_then(EvalVal::as_str).unwrap_or("breakage");
                    let tol = q_or(op.fields.get("tol"), 0.1);
                    let manual_note = op.fields.get("manual_note").and_then(EvalVal::as_str).unwrap_or("");
                    let empty_tool = HashMap::new();
                    let tf = prog.tools.get(&chk_tool).unwrap_or(&empty_tool);
                    if !chk_tool.is_empty() && !tools_used.contains(&chk_tool) {
                        tools_used.push(chk_tool.clone());
                    }
                    moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                    moves.push(Move { kind: "rapid".into(), dia: Some(si_dia), z: Some(si_z), ..base.clone() });
                    moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });
                    if resolve_setup_has_probe(prog, setup, pickup_mode) {
                        if !chk_tool.is_empty() && active_tool.as_deref() != Some(chk_tool.as_str()) {
                            moves.push(Move {
                                kind: "tool_change".into(),
                                tool_name: Some(chk_tool.clone()),
                                meta: build_tool_change_meta(&chk_tool, tf, false),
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
                                "probe": false,
                                "reason": reason,
                            }),
                            ..base.clone()
                        });
                    }
                    continue;
                }

                let tool_name = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("").to_string();
                let empty_tool = HashMap::new();
                let tool = prog.tools.get(&tool_name).unwrap_or(&empty_tool);
                if !tool_name.is_empty() && !tools_used.contains(&tool_name) {
                    tools_used.push(tool_name.clone());
                }

                if !tool_name.is_empty() && active_tool.as_deref() != Some(tool_name.as_str()) {
                    if active_tool.is_some() {
                        moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                        moves.push(Move { kind: "rapid".into(), dia: Some(si_dia), z: Some(si_z), ..base.clone() });
                    }
                    moves.push(Move { kind: "rapid".into(), dia: Some(si_dia), z: Some(si_z), ..base.clone() });
                    let is_id_tool = matches!(op.kind.as_str(), "bore_rough" | "bore_finish");
                    moves.push(Move {
                        kind: "tool_change".into(),
                        tool_name: Some(tool_name.clone()),
                        meta: build_tool_change_meta(&tool_name, tool, is_id_tool),
                        ..base.clone()
                    });
                    active_tool = Some(tool_name.clone());
                }

                // Spindle & coolant
                let mut op_spindle_rpm: Option<f64> = None;
                if let Some(sp) = op.fields.get("speed").and_then(EvalVal::as_qty) {
                    let is_centerline_op = matches!(
                        op.kind.as_str(),
                        "center_drill" | "drill" | "ream" | "tap"
                    );
                    let explicit_mounting = tool
                        .get("mounting")
                        .and_then(EvalVal::as_str)
                        .and_then(|m| ToolMounting::parse(m).ok());
                    let mut sdir = if is_centerline_op && explicit_mounting.is_none() {
                        "cw"
                    } else {
                        let hand = parse_tool_hand(tool);
                        let mounting = resolve_tool_mounting(tool, default_mounting);
                        required_spindle_dir(headstock, turret, hand, mounting)
                    };
                    if op.kind == "thread" && explicit_mounting.is_none() {
                        if let Some(tspec) = crate::turning_geom::resolve_lathe_thread_spec(&op.fields) {
                            let zs = q_or(op.fields.get("z_start"), 0.0);
                            let ze = q_or(op.fields.get("z_end"), -10.0);
                            // Cutting front-to-back (-Z) for a left-hand helix requires reversed spindle rotation.
                            // (If cutting back-to-front (+Z, ze > zs), normal spindle rotation already produces LH.)
                            if tspec.hand == crate::turning_geom::ThreadHand::Left && ze < zs {
                                sdir = if sdir == "cw" { "ccw" } else { "cw" };
                            }
                        }
                    }
                    if op.kind == "tap" && sp.dimension == Dimension::SurfaceSpeed {
                        let major_dia = op
                            .fields
                            .get("spec")
                            .or_else(|| tool.get("spec"))
                            .and_then(EvalVal::as_str)
                            .and_then(crate::turning_geom::parse_thread_spec)
                            .map(|t| t.major_dia_mm)
                            .unwrap_or_else(|| q_or(tool.get("dia"), 10.0))
                            .max(0.5);
                        let resolved_rpm = ((1000.0 * sp.value) / (std::f64::consts::PI * major_dia))
                            .clamp(1.0, max_rpm)
                            .round();
                        op_spindle_rpm = Some(resolved_rpm);
                        moves.push(Move {
                            kind: "spindle".into(),
                            spindle_rpm: Some(resolved_rpm),
                            spindle_dir: Some(sdir.into()),
                            ..base.clone()
                        });
                    } else if sp.dimension == Dimension::SurfaceSpeed {
                        moves.push(Move {
                            kind: "spindle".into(),
                            surface_speed_m_min: Some(sp.value),
                            max_rpm: Some(max_rpm),
                            spindle_dir: Some(sdir.into()),
                            ..base.clone()
                        });
                    } else if sp.dimension == Dimension::SpindleSpeed {
                        op_spindle_rpm = Some(sp.value);
                        moves.push(Move {
                            kind: "spindle".into(),
                            spindle_rpm: Some(sp.value),
                            spindle_dir: Some(sdir.into()),
                            ..base.clone()
                        });
                    }
                }
                if let Some(c) = op.fields.get("coolant").and_then(EvalVal::as_str) {
                    moves.push(Move { kind: "coolant".into(), coolant: Some(c.into()), ..base.clone() });
                }

                let (feed, fmode) = feed_args(op);

                match op.kind.as_str() {
                    "face" => {
                        let from_z = q_or(op.fields.get("from_z"), 1.0);
                        let to_z = q_or(op.fields.get("to_z"), 0.0);
                        let doc = q_or(op.fields.get("doc"), 1.0).max(0.1);
                        let start_dia = stock_dia + 2.0 * clr_r;
                        let mut z_cur = from_z;
                        while z_cur > to_z + 1e-6 {
                            let z_next = (z_cur - doc).max(to_z);
                            moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(z_next + clr_z), ..base.clone() });
                            moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(z_next), ..base.clone() });
                            moves.push(Move { kind: "linear".into(), dia: Some(-1.0), z: Some(z_next), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                            moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(z_next + clr_z), ..base.clone() });
                            z_cur = z_next;
                        }
                    }
                    "turn_rough" => {
                        if let Some(pname) = op.fields.get("profile").and_then(EvalVal::as_str) {
                            if let Some(prof) = prog.profiles.get(pname) {
                                turned_od_profile = Some(prof);
                                let doc = q_or(op.fields.get("doc"), 2.0).max(0.1);
                                let leave_dia = q_or(op.fields.get("leave_dia"), 0.4).max(0.0);
                                let leave_z = q_or(op.fields.get("leave_z"), 0.1).max(0.0);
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
                                    let mut z_back_clear = profile_finish_min_z(setup, prog, pname, prof)
                                        .map_or(z_prof_min, |zf| zf.min(z_prof_min));
                                    if let Some(jfz) = jaw_face_z {
                                        z_back_clear = z_back_clear.max(jfz + jaw_margin + 0.15);
                                    }

                                    // Collect intermediate horizontal step/flange diameters (+ leave_dia) so
                                    // coarse DOC steps never skip a flange or recessed valley plateau.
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

                                    let raw_nose_r = q_or(tool.get("nose_rad"), 0.0).max(0.0);
                                    let hand = resolve_effective_tool_hand(tool, turret, default_mounting);
                                    let ref_pt = tool
                                        .get("reference_point")
                                        .and_then(EvalVal::as_str)
                                        .unwrap_or("");
                                    let tip_dir = tool
                                        .get("tip_direction")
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
                                    let tool_env = build_turning_envelope_on(tool, false, turret, default_mounting);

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
                                        for (idx_iv, &(z_right_raw, z_left_raw)) in intervals.iter().enumerate() {
                                            if z_right_raw <= z_left_raw + 0.05 {
                                                continue;
                                            }
                                            let is_front_open = idx_iv == 0
                                                && z_right_raw >= front_z - leave_z - 0.5
                                                && z_right_raw >= sampled[0].0 - leave_z - 0.5;
                                            let (z_right, z_left) = if let Some(ref clip) = op2_stock_clip {
                                                match clip.clip_od_rough_interval(
                                                    next_d,
                                                    z_right_raw,
                                                    z_left_raw,
                                                    is_front_open,
                                                ) {
                                                    Some(clipped) => clipped,
                                                    None => continue,
                                                }
                                            } else {
                                                (z_right_raw, z_left_raw)
                                            };
                                            if is_front_open {
                                                // Axis-separated safe return to front clearance plane:
                                                // never rapid diagonally across uncut flanges!
                                                if !at_front_clr_z {
                                                    if !at_safe_od {
                                                        moves.push(Move {
                                                            kind: "rapid".into(),
                                                            dia: Some(safe_od),
                                                            z: None,
                                                            ..base.clone()
                                                        });
                                                    }
                                                    moves.push(Move {
                                                        kind: "rapid".into(),
                                                        dia: Some(safe_od),
                                                        z: Some(front_clr_z),
                                                        ..base.clone()
                                                    });
                                                }
                                                moves.push(Move {
                                                    kind: "rapid".into(),
                                                    dia: Some(next_d),
                                                    z: Some(front_clr_z),
                                                    ..base.clone()
                                                });
                                                moves.push(Move {
                                                    kind: "linear".into(),
                                                    dia: Some(next_d),
                                                    z: Some(z_left),
                                                    feed: Some(feed),
                                                    feed_mode: Some(fmode.clone()),
                                                    ..base.clone()
                                                });
                                                let retract_d = (next_d + 2.0 * clr_r).min(safe_od);
                                                let retract_z = (z_left + clr_r).min(front_clr_z);
                                                moves.push(Move {
                                                    kind: "linear".into(),
                                                    dia: Some(retract_d),
                                                    z: Some(retract_z),
                                                    feed: Some(feed),
                                                    feed_mode: Some(fmode.clone()),
                                                    ..base.clone()
                                                });
                                                moves.push(Move {
                                                    kind: "rapid".into(),
                                                    dia: Some(retract_d),
                                                    z: Some(front_clr_z),
                                                    ..base.clone()
                                                });
                                                at_front_clr_z = true;
                                                at_safe_od = retract_d >= safe_od - 1e-4;
                                            } else {
                                                // Non-monotonic / behind-flange valley interval:
                                                // 1) retract radially to safe_od FIRST (never diagonal!)
                                                // 2) rapid axially along safe_od to z_right
                                                // 3) plunge radially at reduced feed, turn to z_left, pull out to safe_od
                                                if !at_safe_od {
                                                    moves.push(Move {
                                                        kind: "rapid".into(),
                                                        dia: Some(safe_od),
                                                        z: None,
                                                        ..base.clone()
                                                    });
                                                }
                                                let plunge_feed = (feed * 0.5 * 1000.0).round() / 1000.0;
                                                moves.push(Move {
                                                    kind: "rapid".into(),
                                                    dia: Some(safe_od),
                                                    z: Some(z_right),
                                                    ..base.clone()
                                                });
                                                moves.push(Move {
                                                    kind: "linear".into(),
                                                    dia: Some(next_d),
                                                    z: Some(z_right),
                                                    feed: Some(plunge_feed),
                                                    feed_mode: Some(fmode.clone()),
                                                    ..base.clone()
                                                });
                                                moves.push(Move {
                                                    kind: "linear".into(),
                                                    dia: Some(next_d),
                                                    z: Some(z_left),
                                                    feed: Some(feed),
                                                    feed_mode: Some(fmode.clone()),
                                                    ..base.clone()
                                                });
                                                let pull_z =
                                                    (z_left + clr_r.min((z_right - z_left) * 0.25))
                                                        .min(z_right);
                                                moves.push(Move {
                                                    kind: "linear".into(),
                                                    dia: Some(safe_od),
                                                    z: Some(pull_z),
                                                    feed: Some(feed),
                                                    feed_mode: Some(fmode.clone()),
                                                    ..base.clone()
                                                });
                                                at_safe_od = true;
                                                at_front_clr_z = false;
                                            }
                                        }
                                        cur_d = next_d;
                                    }
                                    let run_cleanup = match op.fields.get("cleanup_pass").and_then(EvalVal::as_bool) {
                                        Some(v) => v,
                                        None => lathe_opt::profile_has_taper_chamfer_or_fillet(prof),
                                    };
                                    if run_cleanup {
                                        let cleanup_params = lathe_opt::OdCleanupParams {
                                            prof,
                                            leave_dia,
                                            leave_z,
                                            stock_dia,
                                            front_z,
                                            front_clr_z,
                                            clr_r,
                                            jaw_face_z,
                                            jaw_margin,
                                            raw_nose_r,
                                            tip_dir,
                                            is_nose_centre: ref_pt == "nose_centre",
                                            tool_env: tool_env.as_ref(),
                                            headstock,
                                            feed,
                                            feed_mode: &fmode,
                                        };
                                        lathe_opt::emit_od_rough_cleanup_pass(
                                            &cleanup_params,
                                            &base,
                                            &mut at_safe_od,
                                            &mut at_front_clr_z,
                                            &mut moves,
                                        );
                                    }
                                    if !at_safe_od {
                                        moves.push(Move {
                                            kind: "rapid".into(),
                                            dia: Some(safe_od),
                                            z: None,
                                            ..base.clone()
                                        });
                                    }
                                }
                            }
                        }
                    }
                    "turn_finish" => {
                        if let Some(prof) = op.fields.get("profile").and_then(EvalVal::as_str).and_then(|n| prog.profiles.get(n)) {
                            turned_od_profile = Some(prof);
                            let expanded = with_explicit_corners(prof);
                            let prof = &expanded;
                            let tool_fields = prog.tools.get(&tool_name);
                            let hand = tool_fields
                                .map(|t| resolve_effective_tool_hand(t, turret, default_mounting))
                                .unwrap_or(TurningHand::Right);
                            let comp_mode = resolve_lathe_comp_mode(op, tool);
                            let std_tip = default_tip_direction(hand, false);
                            if comp_mode == LatheCompMode::Controller {
                                // Opt-in controller TNRC (G41/G42): emit exact nominal part-print contour
                                // with guaranteed >= max(clearance_rad, 2.5 * nose_rad, 2.0mm) linear lead-in/out.
                                let nose_r = tool_fields
                                    .and_then(|t| t.get("nose_rad"))
                                    .and_then(EvalVal::as_qty)
                                    .map(|q| q.value)
                                    .unwrap_or(0.0)
                                    .max(0.0);
                                let tip_dir = tool_fields
                                    .and_then(|t| t.get("tip_direction"))
                                    .and_then(EvalVal::as_qty)
                                    .map(|q| q.value.round() as i64)
                                    .unwrap_or(std_tip);
                                let tnrc_clr = clr_r.max(2.5 * nose_r).max(2.0);
                                let tnrc_z_clr = clr_z.max(2.5 * nose_r).max(2.0);
                                let path = compensated_od_finish_path(prof, 0.0, hand);
                                if let Some((start, path_moves)) = path {
                                    let (d0, z0) = (2.0 * start.r, start.z);
                                    let back_to_front = prof.segments.first().zip(prof.segments.last())
                                        .is_some_and(|(a, b)| a.z_mm < b.z_mm - 1e-6);
                                    let tnrc_on = tnrc_code_for_tip(tip_dir, false, back_to_front);
                                    let safe_od = stock_dia.max(d0) + 2.0 * tnrc_clr;
                                    let lead_d = (d0 + 2.0 * tnrc_clr).min(safe_od);
                                    let mid_shaft_start = z0 < front_z - 1e-3;
                                    let approach_z = if back_to_front || mid_shaft_start { z0 } else { z0 + tnrc_z_clr };
                                    moves.push(Move { kind: "rapid".into(), dia: Some(safe_od), z: None, ..base.clone() });
                                    moves.push(Move { kind: "rapid".into(), dia: Some(safe_od), z: Some(approach_z), ..base.clone() });
                                    moves.push(Move { kind: "rapid".into(), dia: Some(lead_d), z: Some(approach_z), ..base.clone() });
                                    moves.push(Move {
                                        kind: "linear".into(),
                                        dia: Some(d0),
                                        z: Some(z0),
                                        feed: Some(feed),
                                        feed_mode: Some(fmode.clone()),
                                        meta: json!({ "comp_mode": "controller", "tnrc": tnrc_on }),
                                        ..base.clone()
                                    });
                                    for pm in &path_moves {
                                        let (kind, r) = match pm.arc {
                                            Some((rad, true)) => ("arc_cw", Some(rad)),
                                            Some((rad, false)) => ("arc_ccw", Some(rad)),
                                            None => ("linear", None),
                                        };
                                        moves.push(Move {
                                            kind: kind.into(),
                                            dia: Some(2.0 * pm.to.r),
                                            z: Some(pm.to.z),
                                            r,
                                            feed: Some(feed),
                                            feed_mode: Some(fmode.clone()),
                                            meta: json!({ "comp_mode": "controller" }),
                                            ..base.clone()
                                        });
                                    }
                                    let last = path_moves.last().map(|m| m.to).unwrap_or(start);
                                    let retract_od = safe_od.max(2.0 * last.r + 2.0 * tnrc_clr);
                                    moves.push(Move {
                                        kind: "linear".into(),
                                        dia: Some(retract_od),
                                        z: Some(last.z),
                                        feed: Some(feed),
                                        feed_mode: Some(fmode.clone()),
                                        meta: json!({ "comp_mode": "controller", "tnrc": "G40" }),
                                        ..base.clone()
                                    });
                                    moves.push(Move { kind: "rapid".into(), dia: Some(retract_od), z: Some(last.z + tnrc_z_clr), ..base.clone() });
                                }
                            } else {
                            let comp = NoseComp::from_tool_on(tool, "od", turret, default_mounting);
                            let use_custom_comp = comp.is_some_and(|c| c.shift_from_centre || c.tip_dir != std_tip);
                            if use_custom_comp {
                                let seg_normals = compute_profile_normals(prof, true);
                                if let Some(first) = prof.segments.first() {
                                    let (fd, fz) = apply_comp(comp, first.dia_mm, first.z_mm, seg_normals.first().copied());
                                    let safe_od = stock_dia.max(first.dia_mm) + 2.0 * clr_r;
                                    let approach_z = if fz < front_z - 1e-3 { fz } else { fz + clr_z };
                                    moves.push(Move { kind: "rapid".into(), dia: Some(safe_od), z: None, ..base.clone() });
                                    moves.push(Move { kind: "rapid".into(), dia: Some(safe_od), z: Some(approach_z), ..base.clone() });
                                    moves.push(Move { kind: "rapid".into(), dia: Some((fd + 2.0 * clr_r).min(safe_od)), z: Some(approach_z), ..base.clone() });
                                    moves.push(Move { kind: "linear".into(), dia: Some(fd), z: Some(fz), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                    for (idx, seg) in prof.segments[1..].iter().enumerate() {
                                        let kind = if seg.kind == "arc" && seg.radius_mm.is_some() {
                                            if seg.direction.as_deref() == Some("ccw") { "arc_ccw" } else { "arc_cw" }
                                        } else {
                                            "linear"
                                        };
                                        let (cd, cz) = apply_comp(comp, seg.dia_mm, seg.z_mm, seg_normals.get(idx + 1).copied());
                                        let adj_r = seg.radius_mm.map(|r| {
                                            if let Some(c) = comp {
                                                if !c.shift_from_centre {
                                                    if seg.direction.as_deref() == Some("ccw") {
                                                        (r - c.nose_rad).max(0.05)
                                                    } else {
                                                        r + c.nose_rad
                                                    }
                                                } else {
                                                    r
                                                }
                                            } else {
                                                r
                                            }
                                        });
                                        moves.push(Move {
                                            kind: kind.into(),
                                            dia: Some(cd),
                                            z: Some(cz),
                                            r: adj_r,
                                            feed: Some(feed),
                                            feed_mode: Some(fmode.clone()),
                                            ..base.clone()
                                        });
                                    }
                                    let last = prof.segments.last().unwrap();
                                    let (ld, lz) = apply_comp(comp, last.dia_mm, last.z_mm, seg_normals.last().copied());
                                    let retract_od = safe_od.max(ld + 2.0 * clr_r);
                                    moves.push(Move { kind: "linear".into(), dia: Some(retract_od), z: Some(lz), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                    moves.push(Move { kind: "rapid".into(), dia: Some(retract_od), z: Some(lz + clr_z), ..base.clone() });
                                }
                            } else {
                                // Exact corner-rolled nose compensation for right (Tip 3), left (Tip 4),
                                // and neutral (Tip 8) hands with explicit corner chamfers and fillets.
                                let nose_r = tool_fields
                                    .and_then(|t| t.get("nose_rad"))
                                    .and_then(EvalVal::as_qty)
                                    .map(|q| q.value)
                                    .unwrap_or(0.0);
                                let path = compensated_od_finish_path(prof, nose_r, hand);
                                if let Some((start, path_moves)) = path {
                                    let (d0, z0) = (2.0 * start.r, start.z);
                                    let safe_od = stock_dia.max(d0) + 2.0 * clr_r;
                                    let back_to_front = prof.segments.first().zip(prof.segments.last())
                                        .is_some_and(|(a, b)| a.z_mm < b.z_mm - 1e-6);
                                    let mid_shaft_start = z0 < front_z - 1e-3;
                                    let approach_z = if back_to_front || mid_shaft_start { z0 } else { z0 + clr_z };
                                    // Safe axis-separated approach: radial clear to safe_od, axial to entry Z, radial to start
                                    moves.push(Move { kind: "rapid".into(), dia: Some(safe_od), z: None, ..base.clone() });
                                    moves.push(Move { kind: "rapid".into(), dia: Some(safe_od), z: Some(approach_z), ..base.clone() });
                                    moves.push(Move { kind: "rapid".into(), dia: Some((d0 + 2.0 * clr_r).min(safe_od)), z: Some(approach_z), ..base.clone() });
                                    moves.push(Move { kind: "linear".into(), dia: Some(d0), z: Some(z0), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                    for pm in &path_moves {
                                        let (kind, r) = match pm.arc {
                                            Some((rad, true)) => ("arc_cw", Some(rad)),
                                            Some((rad, false)) => ("arc_ccw", Some(rad)),
                                            None => ("linear", None),
                                        };
                                        moves.push(Move {
                                            kind: kind.into(),
                                            dia: Some(2.0 * pm.to.r),
                                            z: Some(pm.to.z),
                                            r,
                                            feed: Some(feed),
                                            feed_mode: Some(fmode.clone()),
                                            ..base.clone()
                                        });
                                    }
                                    let last = path_moves.last().map(|m| m.to).unwrap_or(start);
                                    let retract_od = safe_od.max(2.0 * last.r + 2.0 * clr_r);
                                    moves.push(Move { kind: "linear".into(), dia: Some(retract_od), z: Some(last.z), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                    moves.push(Move { kind: "rapid".into(), dia: Some(retract_od), z: Some(last.z + clr_z), ..base.clone() });
                                }
                            }
                            }
                        }
                    }
                    "bore_rough" => {
                        if let Some(prof) = op.fields.get("profile").and_then(EvalVal::as_str).and_then(|n| prog.profiles.get(n)) {
                            turned_id_profile = Some(prof);
                            let is_udrill = crate::process_health::tool_is_udrill(tool);
                            let udrill_dia = q_or(tool.get("dia"), 0.0);
                            let has_following_finish = bore_finish_profiles.contains(&prof.name);
                            let doc = q_or(op.fields.get("doc"), 1.0).max(0.1);
                            let default_leave_dia = if is_udrill && !has_following_finish { 0.0 } else { 0.3 };
                            let default_leave_z = if is_udrill && !has_following_finish { 0.0 } else { 0.1 };
                            let leave_dia = q_or(op.fields.get("leave_dia"), default_leave_dia).max(0.0);
                            let leave_z = q_or(op.fields.get("leave_z"), default_leave_z).max(0.0);
                            if prof.segments.len() >= 2 {
                                let prof_min_d = prof.segments.iter().map(|s| s.dia_mm).reduce(f64::min).unwrap_or(10.0);
                                let max_d = prof.segments.iter().map(|s| s.dia_mm).reduce(f64::max).unwrap_or(16.0) - leave_dia;
                                // The bore from its mouth at the front face inward, its chamfers and
                                // fillets cut in: each pass stops where the bore gets narrower.
                                let mut path = lathe_path::polyline(&lathe_path::explicit(prof));
                                if path.len() >= 2 && path[0].z < path[path.len() - 1].z {
                                    path.reverse();
                                }
                                let sampled: Vec<(f64, f64)> = path.iter().map(|p| (p.z, p.r * 2.0)).collect();
                                let z_bore_min = sampled
                                    .iter()
                                    .map(|&(z, _)| z)
                                    .fold(f64::INFINITY, f64::min);
                                let start_d = if let Some(ref clip) = op2_stock_clip {
                                    clip.effective_bore_start_dia(
                                        prof_min_d,
                                        max_d,
                                        op2_drilled_bore_dia,
                                        z_bore_min,
                                        front_z,
                                    )
                                } else if drilled_bore_dia > 1e-3 {
                                    prof_min_d.min(drilled_bore_dia)
                                } else if is_udrill && udrill_dia > 1e-3 {
                                    udrill_dia.min(prof_min_d)
                                } else {
                                    prof_min_d
                                };
                                let eff_doc = if is_udrill && drilled_bore_dia <= 1e-3 {
                                    // Eccentric U-drill plunging from solid: single continuous plunge per bore step
                                    doc.max(((max_d - start_d).abs() * 0.5) + 0.05)
                                } else {
                                    doc
                                };
                                let mut pass_dias = lathe_path::bore_pass_diameters(&path, start_d, max_d, eff_doc, leave_dia);
                                if is_udrill && pass_dias.is_empty() && max_d >= udrill_dia - 1e-6 && max_d > 0.5 {
                                    pass_dias.push(max_d);
                                }
                                for next_d in pass_dias {
                                    if let Some(z_end) = lathe_path::bore_reach(&path, (next_d + leave_dia) / 2.0) {
                                        if !op2_stock_clip
                                            .as_ref()
                                            .is_some_and(|c| c.should_skip_bore_pass(next_d, z_end, front_z))
                                        {
                                            let retract_d = if is_udrill {
                                                // Back off slightly toward centerline without crossing tool body diameter
                                                (next_d - 0.5).max(udrill_dia)
                                            } else {
                                                (next_d - 2.0 * clr_r).max(0.0)
                                            };
                                            moves.push(Move { kind: "rapid".into(), dia: Some(next_d), z: Some(front_clr_z), ..base.clone() });
                                            moves.push(Move { kind: "linear".into(), dia: Some(next_d), z: Some(z_end), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                            moves.push(Move { kind: "linear".into(), dia: Some(retract_d), z: Some(z_end), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                            moves.push(Move { kind: "rapid".into(), dia: Some(retract_d), z: Some(front_clr_z), ..base.clone() });
                                        }
                                    }
                                    // Internal bore undercut pocket(s) behind a narrower front throat
                                    let intervals = id_rough_z_intervals(&sampled, next_d + leave_dia, leave_z);
                                    for &(z_right, z_left) in intervals.iter().skip(1) {
                                        if z_right <= z_left + 0.05 {
                                            continue;
                                        }
                                        let safe_id = if is_udrill {
                                            (start_d - 0.5).max(udrill_dia)
                                        } else {
                                            (start_d - 2.0 * clr_r).max(0.0)
                                        };
                                        let plunge_feed = (feed * 0.5 * 1000.0).round() / 1000.0;
                                        moves.push(Move { kind: "rapid".into(), dia: Some(safe_id), z: Some(front_clr_z), ..base.clone() });
                                        moves.push(Move { kind: "rapid".into(), dia: Some(safe_id), z: Some(z_right), ..base.clone() });
                                        moves.push(Move { kind: "linear".into(), dia: Some(next_d), z: Some(z_right), feed: Some(plunge_feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                        moves.push(Move { kind: "linear".into(), dia: Some(next_d), z: Some(z_left), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                        moves.push(Move { kind: "linear".into(), dia: Some(safe_id), z: Some(z_left), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                        moves.push(Move { kind: "rapid".into(), dia: Some(safe_id), z: Some(front_clr_z), ..base.clone() });
                                    }
                                }
                                if max_d > 0.5 {
                                    drilled_bore_dia = drilled_bore_dia.max(max_d);
                                    op2_drilled_bore_dia = op2_drilled_bore_dia.max(max_d);
                                }
                                let run_cleanup = match op.fields.get("cleanup_pass").and_then(EvalVal::as_bool) {
                                    Some(v) => v,
                                    None => lathe_opt::profile_has_taper_chamfer_or_fillet(prof),
                                };
                                if run_cleanup {
                                    let id_tool_env = build_turning_envelope_on(tool, true, turret, default_mounting);
                                    let tool_max_reach = tool
                                        .get("max_reach")
                                        .and_then(EvalVal::as_qty)
                                        .map(|q| q.value);
                                    let cleanup_params = lathe_opt::IdCleanupParams {
                                        prof,
                                        leave_dia,
                                        leave_z,
                                        front_z,
                                        front_clr_z,
                                        clr_r,
                                        start_d,
                                        drilled_bore_depth,
                                        jaw_face_z,
                                        jaw_margin,
                                        tool_max_reach,
                                        tool_env: id_tool_env.as_ref(),
                                        headstock,
                                        feed,
                                        feed_mode: &fmode,
                                    };
                                    lathe_opt::emit_id_rough_cleanup_pass(&cleanup_params, &base, &mut moves);
                                }
                            }
                        }
                    }
                    "bore_finish" => {
                        if let Some(prof) = op.fields.get("profile").and_then(EvalVal::as_str).and_then(|n| prog.profiles.get(n)) {
                            turned_id_profile = Some(prof);
                            let expanded = with_explicit_corners(prof);
                            let prof = &expanded;
                            let comp_mode = resolve_lathe_comp_mode(op, tool);
                            if comp_mode == LatheCompMode::Controller {
                                if let Some(first) = prof.segments.first() {
                                    let nose_r = q_or(tool.get("nose_rad"), 0.0).max(0.0);
                                    let hand = resolve_effective_tool_hand(tool, turret, default_mounting);
                                    let tip_dir = tool
                                        .get("tip_direction")
                                        .and_then(EvalVal::as_qty)
                                        .map(|q| q.value.round() as i64)
                                        .unwrap_or_else(|| default_tip_direction(hand, true));
                                    let tnrc_on = tnrc_code_for_tip(tip_dir, true, false);
                                    let tnrc_clr = clr_r.max(2.5 * nose_r).max(2.0);
                                    let tnrc_z_clr = clr_z.max(2.5 * nose_r).max(2.0);
                                    let lead_d = (first.dia_mm - 2.0 * tnrc_clr).max(0.5);
                                    let entry_z = (first.z_mm + tnrc_z_clr).max(front_clr_z);
                                    moves.push(Move { kind: "rapid".into(), dia: Some(lead_d), z: Some(entry_z), ..base.clone() });
                                    moves.push(Move {
                                        kind: "linear".into(),
                                        dia: Some(first.dia_mm),
                                        z: Some(first.z_mm),
                                        feed: Some(feed),
                                        feed_mode: Some(fmode.clone()),
                                        meta: json!({ "comp_mode": "controller", "tnrc": tnrc_on }),
                                        ..base.clone()
                                    });
                                    for seg in &prof.segments[1..] {
                                        let kind = if seg.kind == "arc" && seg.radius_mm.is_some() {
                                            if seg.direction.as_deref() == Some("ccw") { "arc_ccw" } else { "arc_cw" }
                                        } else {
                                            "linear"
                                        };
                                        moves.push(Move {
                                            kind: kind.into(),
                                            dia: Some(seg.dia_mm),
                                            z: Some(seg.z_mm),
                                            r: seg.radius_mm,
                                            feed: Some(feed),
                                            feed_mode: Some(fmode.clone()),
                                            meta: json!({ "comp_mode": "controller" }),
                                            ..base.clone()
                                        });
                                    }
                                    let last = prof.segments.last().unwrap();
                                    let safe_id_retract = (last.dia_mm - 2.0 * tnrc_clr).max(0.5);
                                    moves.push(Move {
                                        kind: "linear".into(),
                                        dia: Some(safe_id_retract),
                                        z: Some(last.z_mm),
                                        feed: Some(feed),
                                        feed_mode: Some(fmode.clone()),
                                        meta: json!({ "comp_mode": "controller", "tnrc": "G40" }),
                                        ..base.clone()
                                    });
                                    moves.push(Move { kind: "rapid".into(), dia: Some(safe_id_retract), z: Some(entry_z), ..base.clone() });
                                }
                            } else {
                            let is_udrill = crate::process_health::tool_is_udrill(tool);
                            let udrill_dia = q_or(tool.get("dia"), 0.0);
                            let comp = if is_udrill {
                                None
                            } else {
                                NoseComp::from_tool_on(tool, "id", turret, default_mounting)
                            };
                            let seg_normals = compute_profile_normals(prof, false);
                            if let Some(first) = prof.segments.first() {
                                let (fd, _) = apply_comp(comp, first.dia_mm, first.z_mm, seg_normals.first().copied());
                                let lead_in_d = if is_udrill {
                                    fd
                                } else {
                                    (fd - 2.0 * clr_r).max(0.0)
                                };
                                moves.push(Move { kind: "rapid".into(), dia: Some(lead_in_d), z: Some(front_clr_z), ..base.clone() });
                                for (idx, seg) in prof.segments.iter().enumerate() {
                                    let kind = if idx > 0 && seg.kind == "arc" && seg.radius_mm.is_some() {
                                        if seg.direction.as_deref() == Some("ccw") { "arc_ccw" } else { "arc_cw" }
                                    } else {
                                        "linear"
                                    };
                                    let (cd, cz) = apply_comp(comp, seg.dia_mm, seg.z_mm, seg_normals.get(idx).copied());
                                    moves.push(Move {
                                        kind: kind.into(),
                                        dia: Some(cd),
                                        z: Some(cz),
                                        r: if idx > 0 { seg.radius_mm } else { None },
                                        feed: Some(feed),
                                        feed_mode: Some(fmode.clone()),
                                        ..base.clone()
                                    });
                                }
                                let last = prof.segments.last().unwrap();
                                let (ld, lz) = apply_comp(comp, last.dia_mm, last.z_mm, seg_normals.last().copied());
                                let safe_id_retract = if is_udrill {
                                    (ld - 0.5).max(udrill_dia)
                                } else {
                                    (ld - 2.0 * clr_r).max(0.0)
                                };
                                if comp.is_some() || is_udrill {
                                    moves.push(Move { kind: "linear".into(), dia: Some(safe_id_retract), z: Some(lz), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                }
                                moves.push(Move { kind: "rapid".into(), dia: Some(safe_id_retract), z: Some(front_clr_z), ..base.clone() });
                            }
                            }
                        }
                    }
                    "groove" => {
                        let Some(z_start_raw) = op.fields.get("z_start").and_then(EvalVal::as_qty).map(|q| q.value) else {
                            continue;
                        };
                        let Some(to_dia) = op.fields.get("to_dia").and_then(EvalVal::as_qty).map(|q| q.value) else {
                            continue;
                        };
                        let z_start = z_start_raw + op.transform.dz;
                        let width = q_or(op.fields.get("width"), 3.0);
                        let tool_fields = prog.tools.get(&tool_name);
                        let tw = tool_fields.and_then(|t| t.get("width")).and_then(EvalVal::as_qty).map(|q| q.value).unwrap_or(3.0);
                        let peck = q_or(op.fields.get("peck"), 2.0).max(0.2);
                        let edge_chamfer = q_or(op.fields.get("edge_chamfer"), 0.0).max(0.0);
                        let tool_type = tool_fields.and_then(|t| t.get("type")).and_then(EvalVal::as_str).unwrap_or("");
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
                        let ref_edge = resolve_ref_edge(tool);
                        let blade_z_shift = if is_face { 0.0 } else { ref_edge.blade_z_shift_mm(tw) };
                        let blade_meta = if !is_face && tool.contains_key("ref_edge") {
                            json!({ "ref_edge": ref_edge.as_str(), "blade_z_shift_mm": blade_z_shift })
                        } else {
                            serde_json::Value::Null
                        };
                        let mut stations = vec![z_start];
                        if width > tw + 0.05 {
                            let step_w = (tw * 0.75).max(0.5);
                            let mut cur_z = z_start - step_w;
                            let end_z = z_start - (width - tw);
                            while cur_z > end_z + 1e-6 {
                                stations.push(cur_z);
                                cur_z -= step_w;
                            }
                            stations.push(end_z);
                        }

                        if is_face {
                            // Axial face groove: plunge axially along -Z from front face at radial stations.
                            let z_face = q_or(op.fields.get("z_face"), front_z) + op.transform.dz;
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
                            let recessed_face = z_entry < front_z - 1e-6;
                            let safe_od_dia = (stock_dia + 2.0 * clr_r).max(to_dia + 2.0 * clr_r);
                            if recessed_face {
                                moves.push(Move { kind: "rapid".into(), dia: Some(safe_od_dia), z: None, ..base.clone() });
                                moves.push(Move { kind: "rapid".into(), dia: Some(safe_od_dia), z: Some(z_entry), ..base.clone() });
                            }
                            for d_pos in dia_stations {
                                moves.push(Move { kind: "rapid".into(), dia: Some(d_pos), z: Some(z_entry), ..base.clone() });
                                let mut cur_z_p = z_face;
                                while cur_z_p > z_end + 1e-6 {
                                    let next_z_p = (cur_z_p - peck).max(z_end);
                                    moves.push(Move { kind: "linear".into(), dia: Some(d_pos), z: Some(next_z_p), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                    if next_z_p > z_end + 1e-6 {
                                        moves.push(Move { kind: "rapid".into(), dia: Some(d_pos), z: Some((next_z_p + 1.0).min(z_entry)), ..base.clone() });
                                    }
                                    cur_z_p = next_z_p;
                                }
                                moves.push(Move { kind: "rapid".into(), dia: Some(d_pos), z: Some(z_entry), ..base.clone() });
                            }
                            if recessed_face {
                                moves.push(Move { kind: "rapid".into(), dia: Some(safe_od_dia), z: Some(z_entry), ..base.clone() });
                            }
                        } else if is_id {
                            // Internal (ID) groove: enter axially inside the existing bore at a
                            // safe clearance diameter strictly smaller than the entry throat,
                            // peck radially OUTWARD to `to_dia`, then exit axially back to `front_clr_z`.
                            let min_z_station = stations.iter().copied().fold(z_start, f64::min);
                            let mut throat_id = if let Some(prof) = turned_id_profile {
                                let sampled = sample_profile_polyline(prof);
                                let mut min_d = f64::INFINITY;
                                for &(z, d) in &sampled {
                                    if z >= min_z_station - 0.1 && z <= front_z + 0.1 && d > 1e-3 {
                                        min_d = min_d.min(d);
                                    }
                                }
                                if min_d.is_finite() {
                                    min_d
                                } else {
                                    drilled_bore_dia
                                }
                            } else {
                                drilled_bore_dia
                            };
                            if throat_id <= 1e-3 {
                                throat_id = (to_dia - 4.0).max(2.0);
                            }
                            let clr_gap = (2.0 * clr_r).min((throat_id - 1.0).max(0.4));
                            let safe_id_dia = (throat_id - clr_gap).max(0.5);
                            let local_id = throat_id.min(to_dia);

                            let bore_min_z = turned_id_profile
                                .map(|prof| {
                                    sample_profile_polyline(prof)
                                        .iter()
                                        .map(|&(z, _)| z)
                                        .fold(f64::INFINITY, f64::min)
                                })
                                .filter(|z| z.is_finite())
                                .or_else(|| {
                                    (drilled_bore_depth.is_finite() && drilled_bore_depth > 0.1)
                                        .then_some(front_z - drilled_bore_depth)
                                });

                            let wide_handled = if lathe_opt::is_wide_groove(width, tw) {
                                let wg = lathe_opt::WideGrooveParams {
                                    z_start,
                                    width,
                                    tool_width: tw,
                                    to_dia,
                                    local_surface_dia: local_id,
                                    clearance_dia: safe_id_dia,
                                    safe_dia: safe_id_dia,
                                    front_clr_z,
                                    peck,
                                    edge_chamfer,
                                    blade_z_shift,
                                    feed,
                                    feed_mode: fmode.clone(),
                                    jaw_face_z,
                                    jaw_margin,
                                    bore_min_z,
                                };
                                lathe_opt::emit_wide_id_groove_moves(&wg, &base, &blade_meta, &mut moves)
                            } else {
                                false
                            };

                            if !wide_handled {
                                moves.push(Move { kind: "rapid".into(), dia: Some(safe_id_dia), z: Some(front_clr_z), meta: blade_meta.clone(), ..base.clone() });
                                for z_pos_phys in stations {
                                    let z_pos = z_pos_phys + blade_z_shift;
                                    moves.push(Move { kind: "rapid".into(), dia: Some(safe_id_dia), z: Some(z_pos), meta: blade_meta.clone(), ..base.clone() });
                                    let mut cur_d = local_id;
                                    if to_dia > cur_d + 1e-6 {
                                        while cur_d < to_dia - 1e-6 {
                                            let next_d = (cur_d + 2.0 * peck).min(to_dia);
                                            moves.push(Move { kind: "linear".into(), dia: Some(next_d), z: Some(z_pos), feed: Some(feed), feed_mode: Some(fmode.clone()), meta: blade_meta.clone(), ..base.clone() });
                                            if next_d < to_dia - 1e-6 {
                                                let chip_retract = (next_d - 2.0).max(safe_id_dia);
                                                moves.push(Move { kind: "rapid".into(), dia: Some(chip_retract), z: Some(z_pos), meta: blade_meta.clone(), ..base.clone() });
                                            }
                                            cur_d = next_d;
                                        }
                                    } else {
                                        moves.push(Move { kind: "linear".into(), dia: Some(to_dia), z: Some(z_pos), feed: Some(feed), feed_mode: Some(fmode.clone()), meta: blade_meta.clone(), ..base.clone() });
                                    }
                                    moves.push(Move { kind: "rapid".into(), dia: Some(safe_id_dia), z: Some(z_pos), meta: blade_meta.clone(), ..base.clone() });
                                }
                                if edge_chamfer > 1e-4 {
                                    let ec = edge_chamfer.min(((to_dia - local_id) * 0.5).max(0.0));
                                    if ec > 1e-4 {
                                        let z_ch = z_start + ec + blade_z_shift;
                                        let z_st_prog = z_start + blade_z_shift;
                                        moves.push(Move { kind: "rapid".into(), dia: Some(safe_id_dia), z: Some(z_ch), meta: blade_meta.clone(), ..base.clone() });
                                        moves.push(Move { kind: "linear".into(), dia: Some(local_id), z: Some(z_ch), feed: Some(feed), feed_mode: Some(fmode.clone()), meta: blade_meta.clone(), ..base.clone() });
                                        moves.push(Move { kind: "linear".into(), dia: Some(local_id + 2.0 * ec), z: Some(z_st_prog), feed: Some(feed), feed_mode: Some(fmode.clone()), meta: blade_meta.clone(), ..base.clone() });
                                        moves.push(Move { kind: "rapid".into(), dia: Some(safe_id_dia), z: Some(z_st_prog), meta: blade_meta.clone(), ..base.clone() });
                                    }
                                }
                                moves.push(Move { kind: "rapid".into(), dia: Some(safe_id_dia), z: Some(front_clr_z), meta: blade_meta.clone(), ..base.clone() });
                            }
                        } else {
                            let local_od = od_dia_at_z(turned_od_profile, Some(z_start), stock_dia);
                            let start_dia = local_od + 2.0 * clr_r;
                            let safe_od_dia = (stock_dia + 2.0 * clr_r).max(start_dia);

                            let wide_handled = if lathe_opt::is_wide_groove(width, tw) {
                                let wg = lathe_opt::WideGrooveParams {
                                    z_start,
                                    width,
                                    tool_width: tw,
                                    to_dia,
                                    local_surface_dia: local_od,
                                    clearance_dia: start_dia,
                                    safe_dia: safe_od_dia,
                                    front_clr_z,
                                    peck,
                                    edge_chamfer,
                                    blade_z_shift,
                                    feed,
                                    feed_mode: fmode.clone(),
                                    jaw_face_z,
                                    jaw_margin,
                                    bore_min_z: None,
                                };
                                lathe_opt::emit_wide_od_groove_moves(&wg, &base, &blade_meta, &mut moves)
                            } else {
                                false
                            };

                            if !wide_handled {
                                for z_pos_phys in stations {
                                    let z_pos = z_pos_phys + blade_z_shift;
                                    moves.push(Move { kind: "rapid".into(), dia: Some(safe_od_dia), z: None, meta: blade_meta.clone(), ..base.clone() });
                                    moves.push(Move { kind: "rapid".into(), dia: None, z: Some(z_pos), meta: blade_meta.clone(), ..base.clone() });
                                    moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(z_pos), meta: blade_meta.clone(), ..base.clone() });
                                    let mut cur_d = local_od;
                                    while cur_d > to_dia + 1e-6 {
                                        let next_d = (cur_d - 2.0 * peck).max(to_dia);
                                        moves.push(Move { kind: "linear".into(), dia: Some(next_d), z: Some(z_pos), feed: Some(feed), feed_mode: Some(fmode.clone()), meta: blade_meta.clone(), ..base.clone() });
                                        moves.push(Move { kind: "rapid".into(), dia: Some((next_d + 2.0).min(start_dia)), z: Some(z_pos), meta: blade_meta.clone(), ..base.clone() });
                                        cur_d = next_d;
                                    }
                                    moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(z_pos), meta: blade_meta.clone(), ..base.clone() });
                                }
                                if edge_chamfer > 1e-4 {
                                    let ec = edge_chamfer.min(((local_od - to_dia) * 0.5).max(0.0));
                                    if ec > 1e-4 {
                                        let z_ch = z_start + ec + blade_z_shift;
                                        let z_st_prog = z_start + blade_z_shift;
                                        moves.push(Move { kind: "rapid".into(), dia: Some(safe_od_dia), z: None, meta: blade_meta.clone(), ..base.clone() });
                                        moves.push(Move { kind: "rapid".into(), dia: Some(safe_od_dia), z: Some(z_ch), meta: blade_meta.clone(), ..base.clone() });
                                        moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(z_ch), meta: blade_meta.clone(), ..base.clone() });
                                        moves.push(Move { kind: "linear".into(), dia: Some(local_od), z: Some(z_ch), feed: Some(feed), feed_mode: Some(fmode.clone()), meta: blade_meta.clone(), ..base.clone() });
                                        moves.push(Move { kind: "linear".into(), dia: Some(local_od - 2.0 * ec), z: Some(z_st_prog), feed: Some(feed), feed_mode: Some(fmode.clone()), meta: blade_meta.clone(), ..base.clone() });
                                        moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(z_st_prog), meta: blade_meta.clone(), ..base.clone() });
                                    }
                                }
                            }
                        }
                    }
                    "thread" => {
                        let Some(tspec) = crate::turning_geom::resolve_lathe_thread_spec(&op.fields) else {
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
                        let spring = q_or(op.fields.get("spring_passes"), 2.0).clamp(0.0, 99.0) as usize;
                        let chamfer = q_or(op.fields.get("chamfer"), 10.0).clamp(0.0, 99.0) as i64;
                        let finish_allowance = q_or(op.fields.get("finish_allowance"), 0.05).max(0.0);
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
                                Some("flank_29deg") | Some("flank_60deg") | Some("flank")
                                | Some("modified_flank") | Some("alternating") => {
                                    tspec.default_infeed_angle_deg()
                                }
                                _ => tspec.default_infeed_angle_deg(),
                            });
                        let cycle_str = op
                            .fields
                            .get("cycle")
                            .and_then(EvalVal::as_str)
                            .unwrap_or("g92");
                        let class_str = op
                            .fields
                            .get("class")
                            .and_then(EvalVal::as_str)
                            .unwrap_or(tspec.default_class(is_id));
                        let run_in = q_or(op.fields.get("run_in"), 2.0 * pitch).max(pitch);
                        let default_tip_offset = if is_id {
                            (2.0 * pitch).max(2.0)
                        } else {
                            (1.5 * pitch).max(1.5)
                        };
                        let tip_offset = tool
                            .get("tip_offset")
                            .and_then(EvalVal::as_qty)
                            .map(|q| q.value.max(0.0))
                            .unwrap_or(default_tip_offset);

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
                        let pass_z_starts = thread_pass_z_starts_ext(
                            lead_z,
                            &depths,
                            infeed_mode,
                            spring,
                            half_flank_deg,
                            cut_dir,
                        );
                        let (start_dia, final_dia) = if is_id {
                            let min_safe = (minor * 0.5).min(1.0).max(0.0);
                            let id_start = (minor - 2.0 * clr_r)
                                .max(min_safe)
                                .min((minor - 0.05).max(0.0));
                            (id_start, major)
                        } else {
                            (major + 2.0 * clr_r, minor)
                        };
                        let behind_front_face = lead_z < front_z - 1e-6;
                        let safe_od_dia = (stock_dia + 2.0 * clr_r).max(start_dia);
                        if behind_front_face {
                            if is_id {
                                // Stepped / deep ID thread starting behind front face: align with
                                // bore mouth at front clearance plane before entering axially.
                                moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(front_clr_z), ..base.clone() });
                                moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(lead_z), ..base.clone() });
                            } else {
                                // Stepped / behind-shoulder OD thread starting behind front face:
                                // clear radially above raw stock OD first, move axially to lead_z,
                                // then drop purely radially to start_dia (never diagonal-plunge into stock!).
                                moves.push(Move { kind: "rapid".into(), dia: Some(safe_od_dia), z: None, ..base.clone() });
                                moves.push(Move { kind: "rapid".into(), dia: Some(safe_od_dia), z: Some(lead_z), ..base.clone() });
                                moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(lead_z), ..base.clone() });
                            }
                        } else {
                            moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(lead_z), ..base.clone() });
                        }
                        moves.push(Move {
                            kind: "cycle_thread".into(),
                            dia: Some(final_dia),
                            z: Some(z_end),
                            meta: json!({
                                "spec": spec,
                                "form": tspec.form.as_str(),
                                "hand": tspec.hand.as_str(),
                                "flank_angle_deg": tspec.flank_angle_deg,
                                "class": class_str,
                                "side": side,
                                "cycle": cycle_str,
                                "major_dia_mm": major,
                                "minor_dia_mm": minor,
                                "final_dia_mm": final_dia,
                                "thread_depth_mm": (tdepth * 1000.0).round() / 1000.0,
                                "pitch_mm": pitch,
                                "front_z_mm": front_z,
                                "raw_z_start_mm": z_start,
                                "run_in_mm": run_in,
                                "tip_offset_mm": tip_offset,
                                "z_start_mm": lead_z,
                                "z_end_mm": z_end,
                                "length_mm": (z_end - lead_z).abs(),
                                "passes": depths.len(),
                                "pass_depths_mm": depths,
                                "pass_z_starts_mm": pass_z_starts,
                                "first_pass_mm": first_pass,
                                "min_pass_mm": min_pass,
                                "spring_passes": spring,
                                "chamfer": chamfer,
                                "infeed": infeed_mode,
                                "infeed_angle_deg": infeed_angle,
                                "finish_allowance_mm": finish_allowance,
                                "taper_mm": taper,
                            }),
                            ..base.clone()
                        });
                        if behind_front_face {
                            if is_id {
                                moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(front_clr_z), ..base.clone() });
                            } else {
                                // Retract purely radially above raw stock OD before any +Z move
                                // so a larger front shoulder/flange is never clipped on exit.
                                moves.push(Move { kind: "rapid".into(), dia: Some(safe_od_dia), z: None, ..base.clone() });
                                moves.push(Move { kind: "rapid".into(), dia: Some(safe_od_dia), z: Some(lead_z.max(z_end) + clr_z), ..base.clone() });
                            }
                        } else {
                            moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(lead_z + clr_z), ..base.clone() });
                        }
                    }
                    "center_drill" | "drill" | "ream" | "tap" => {
                        let hole_z_top = q_or(op.fields.get("z_top"), 0.0);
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
                            continue;
                        };
                        let raw_peck = q_or(op.fields.get("peck"), 0.0);
                        let td = prog.tools.get(&tool_name).and_then(|t| t.get("dia")).and_then(EvalVal::as_qty).map(|q| q.value).unwrap_or(0.0);
                        if matches!(op.kind.as_str(), "drill" | "ream") && td > 0.0 {
                            drilled_bore_dia = drilled_bore_dia.max(td);
                            op2_drilled_bore_dia = op2_drilled_bore_dia.max(td);
                            actual_drill_dia = actual_drill_dia.max(td);
                        }
                        let tool_type = tool.get("type").and_then(EvalVal::as_str).unwrap_or("");
                        let explicit_dref = if op.kind == "drill" {
                            resolve_explicit_depth_ref(op, tool)
                        } else {
                            None
                        };
                        let drill_angle = if crate::process_health::is_udrill_type(tool_type) {
                            180.0
                        } else {
                            q_or(tool.get("angle"), 118.0)
                        };
                        let tip_h = if op.kind == "drill" && tool_type == "twist_drill" && td > 1e-6 {
                            drill_point_cone_height_mm(td, drill_angle)
                        } else {
                            0.0
                        };
                        let prog_depth = if explicit_dref == Some(LatheDepthRef::FullDia) && tool_type == "twist_drill" {
                            ((depth + tip_h) * 1000.0).round() / 1000.0
                        } else {
                            depth
                        };
                        // When peck >= programmed depth, the hole completes in a single continuous pass
                        // with zero pecking retracts — emit a clean continuous plunge instead of G74.
                        let peck = if raw_peck > 1e-6 && raw_peck < prog_depth - 1e-6 {
                            raw_peck
                        } else {
                            0.0
                        };
                        if matches!(op.kind.as_str(), "drill" | "ream") && td > 0.0 {
                            let full_depth = (prog_depth - tip_h).max(0.0);
                            drilled_bore_depth = drilled_bore_depth.max(full_depth);
                            actual_drill_depth = actual_drill_depth.max(full_depth);
                        }
                        let z_bottom = if is_back_datum {
                            front_z - prog_depth
                        } else {
                            -prog_depth
                        };
                        let mut dmeta = json!({"depth_mm": prog_depth, "peck_mm": peck, "retract_z_mm": front_clr_z});
                        if let Some(dref) = explicit_dref {
                            dmeta["depth_ref"] = json!(dref.as_str());
                            dmeta["full_dia_depth_mm"] = json!(depth);
                            dmeta["tip_cone_mm"] = json!((tip_h * 1000.0).round() / 1000.0);
                        }
                        if is_back_datum {
                            dmeta["z_start_mm"] = json!(front_z);
                            dmeta["z_bottom_mm"] = json!(z_bottom);
                        }
                        let (ckind, cycle_feed, cycle_fmode) = if op.kind == "tap" {
                            let spec = op
                                .fields
                                .get("spec")
                                .or_else(|| tool.get("spec"))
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
                        moves.push(Move { kind: "rapid".into(), dia: Some(0.0), z: Some(front_clr_z), ..base.clone() });
                        moves.push(Move {
                            kind: ckind.into(),
                            dia: Some(0.0),
                            z: Some(z_bottom),
                            feed: Some(cycle_feed),
                            feed_mode: Some(cycle_fmode),
                            spindle_rpm: if op.kind == "tap" { op_spindle_rpm } else { None },
                            meta: dmeta,
                            ..base.clone()
                        });
                        moves.push(Move { kind: "rapid".into(), dia: Some(0.0), z: Some(front_clr_z), ..base.clone() });
                    }
                    "knurl" => {
                        let z_start = q_or(op.fields.get("z_start"), 0.0);
                        let z_end = q_or(op.fields.get("z_end"), z_start - 10.0);
                        let side = op.fields.get("side").and_then(EvalVal::as_str).unwrap_or("od");
                        let pattern = op
                            .fields
                            .get("pattern")
                            .or_else(|| tool.get("pattern"))
                            .and_then(EvalVal::as_str)
                            .unwrap_or("diamond");
                        let mode = op
                            .fields
                            .get("mode")
                            .or_else(|| tool.get("mode"))
                            .and_then(EvalVal::as_str)
                            .unwrap_or("form");
                        let pitch = q_or(
                            op.fields.get("pitch").or_else(|| tool.get("pitch")),
                            0.8,
                        )
                        .max(0.2);
                        let wheel_w = q_or(tool.get("width"), 8.0).max(1.0);
                        let default_depth = if mode == "cut" { 0.50 * pitch } else { 0.45 * pitch };
                        let depth = q_or(op.fields.get("depth"), default_depth).clamp(0.05, 3.0);
                        let dwell_s = q_or(op.fields.get("dwell"), 0.5).max(0.0);
                        let knurl_feed = if op.fields.contains_key("feed") {
                            feed
                        } else {
                            0.15
                        };
                        let knurl_fmode = if op.fields.contains_key("feed") {
                            fmode.clone()
                        } else {
                            "mm_rev".to_string()
                        };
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

                        // Approach safely radially above stock, then axially to z_start
                        moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: None, ..base.clone() });
                        moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(z_start), ..base.clone() });
                        // Radial infeed to full knurl depth (plunge or start of axial traverse)
                        let plunge_meta = if axial_span <= wheel_w + 0.1 { kz_meta.clone() } else { json!({}) };
                        moves.push(Move {
                            kind: "linear".into(),
                            dia: Some(target_dia),
                            z: Some(z_start),
                            feed: Some((knurl_feed * 0.5).max(0.03)),
                            feed_mode: Some(knurl_fmode.clone()),
                            meta: plunge_meta,
                            ..base.clone()
                        });
                        if dwell_s > 1e-4 {
                            moves.push(Move {
                                kind: "dwell".into(),
                                meta: json!({ "seconds": dwell_s }),
                                ..base.clone()
                            });
                        }
                        if axial_span > wheel_w + 0.1 {
                            moves.push(Move {
                                kind: "linear".into(),
                                dia: Some(target_dia),
                                z: Some(z_end),
                                feed: Some(knurl_feed),
                                feed_mode: Some(knurl_fmode.clone()),
                                meta: kz_meta,
                                ..base.clone()
                            });
                            if dwell_s > 1e-4 {
                                moves.push(Move {
                                    kind: "dwell".into(),
                                    meta: json!({ "seconds": (dwell_s * 0.5).max(0.2) }),
                                    ..base.clone()
                                });
                            }
                        }
                        // Pure radial retract above blank OD
                        moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: None, ..base.clone() });
                    }
                    "corner_break" => {
                        let Some(corner_dia) = op
                            .fields
                            .get("at_dia")
                            .or_else(|| op.fields.get("dia"))
                            .and_then(EvalVal::as_qty)
                            .map(|q| q.value)
                        else {
                            continue;
                        };
                        let Some(at_z_raw) = op.fields.get("at_z").and_then(EvalVal::as_qty).map(|q| q.value) else {
                            continue;
                        };
                        let Some(size) = op.fields.get("size").and_then(EvalVal::as_qty).map(|q| q.value) else {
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
                                let deep_id = z_app < front_z - 1e-6;
                                if deep_id {
                                    moves.push(Move { kind: "rapid".into(), dia: Some(safe_id), z: Some(front_clr_z), ..base.clone() });
                                }
                                moves.push(Move { kind: "rapid".into(), dia: Some(safe_id), z: Some(z_app), ..base.clone() });
                                if at_z >= -0.05 {
                                    moves.push(Move { kind: "rapid".into(), dia: Some(d_start), z: Some(z_app), ..base.clone() });
                                } else {
                                    moves.push(Move { kind: "linear".into(), dia: Some(d_start), z: Some(z_app), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                }
                                moves.push(Move { kind: "linear".into(), dia: Some(d_start), z: Some(at_z), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                if is_radius {
                                    moves.push(Move { kind: "arc_cw".into(), dia: Some(corner_dia), z: Some(z_end), r: Some(size), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                } else {
                                    moves.push(Move { kind: "linear".into(), dia: Some(corner_dia), z: Some(z_end), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                }
                                moves.push(Move { kind: "linear".into(), dia: Some(safe_id), z: Some(z_end), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                moves.push(Move { kind: "rapid".into(), dia: Some(safe_id), z: Some(if deep_id { front_clr_z } else { z_app }), ..base.clone() });
                            } else {
                                let d_start = (corner_dia - 2.0 * size).max(0.0);
                                let z_end = at_z - size;
                                let safe_od = stock_dia.max(corner_dia) + 2.0 * clr_r;
                                let z_app = at_z + clr_z;
                                moves.push(Move { kind: "rapid".into(), dia: Some(safe_od), z: None, ..base.clone() });
                                moves.push(Move { kind: "rapid".into(), dia: Some(safe_od), z: Some(z_app), ..base.clone() });
                                if at_z >= -0.05 {
                                    moves.push(Move { kind: "rapid".into(), dia: Some(d_start), z: Some(z_app), ..base.clone() });
                                } else {
                                    moves.push(Move { kind: "linear".into(), dia: Some(d_start), z: Some(z_app), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                }
                                moves.push(Move { kind: "linear".into(), dia: Some(d_start), z: Some(at_z), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                if is_radius {
                                    moves.push(Move { kind: "arc_ccw".into(), dia: Some(corner_dia), z: Some(z_end), r: Some(size), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                } else {
                                    moves.push(Move { kind: "linear".into(), dia: Some(corner_dia), z: Some(z_end), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                }
                                moves.push(Move { kind: "linear".into(), dia: Some(safe_od), z: Some(z_end), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                moves.push(Move { kind: "rapid".into(), dia: Some(safe_od), z: Some(z_app), ..base.clone() });
                            }
                        }
                    }
                    "part_off" => {
                        let Some(at_z) = op.fields.get("at_z").and_then(EvalVal::as_qty).map(|q| q.value) else {
                            continue;
                        };
                        let to_dia = q_or(op.fields.get("to_dia"), 0.0);
                        let slow_below = q_or(op.fields.get("slow_feed_below"), 12.0);
                        let back_chamfer = q_or(op.fields.get("back_chamfer"), 0.0).max(0.0);
                        let blade_w = q_or(tool.get("width"), 3.0);
                        let ref_edge = resolve_ref_edge(tool);
                        let blade_z_shift = ref_edge.blade_z_shift_mm(blade_w);
                        let prog_at_z = at_z + blade_z_shift;
                        let blade_meta = if tool.contains_key("ref_edge") {
                            json!({ "ref_edge": ref_edge.as_str(), "blade_z_shift_mm": blade_z_shift })
                        } else {
                            serde_json::Value::Null
                        };
                        setup_part_off = Some((at_z, blade_w, front_z));
                        let local_od = od_dia_at_z(turned_od_profile, Some(at_z), stock_dia);
                        let start_dia = stock_dia.max(local_od) + 2.0 * clr_r;
                        moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(prog_at_z), meta: blade_meta.clone(), ..base.clone() });
                        let bc = back_chamfer.min(((local_od - to_dia) * 0.5 - 0.1).max(0.0));
                        if bc > 1e-4 {
                            let pre_d = (local_od - 2.0 * bc - 1.0).max(to_dia);
                            moves.push(Move { kind: "linear".into(), dia: Some(pre_d), z: Some(prog_at_z), feed: Some(feed), feed_mode: Some(fmode.clone()), meta: blade_meta.clone(), ..base.clone() });
                            moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(prog_at_z), meta: blade_meta.clone(), ..base.clone() });
                            moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(prog_at_z + bc), meta: blade_meta.clone(), ..base.clone() });
                            moves.push(Move { kind: "linear".into(), dia: Some(local_od), z: Some(prog_at_z + bc), feed: Some(feed), feed_mode: Some(fmode.clone()), meta: blade_meta.clone(), ..base.clone() });
                            moves.push(Move { kind: "linear".into(), dia: Some(local_od - 2.0 * bc), z: Some(prog_at_z), feed: Some(feed), feed_mode: Some(fmode.clone()), meta: blade_meta.clone(), ..base.clone() });
                            if slow_below > to_dia && slow_below < local_od - 2.0 * bc - 1e-4 {
                                moves.push(Move { kind: "linear".into(), dia: Some(slow_below), z: Some(prog_at_z), feed: Some(feed), feed_mode: Some(fmode.clone()), meta: blade_meta.clone(), ..base.clone() });
                                moves.push(Move { kind: "linear".into(), dia: Some(to_dia), z: Some(prog_at_z), feed: Some((feed * 500.0).round() / 1000.0), feed_mode: Some(fmode.clone()), meta: blade_meta.clone(), ..base.clone() });
                            } else {
                                moves.push(Move { kind: "linear".into(), dia: Some(to_dia), z: Some(prog_at_z), feed: Some(feed), feed_mode: Some(fmode.clone()), meta: blade_meta.clone(), ..base.clone() });
                            }
                        } else if slow_below > to_dia {
                            moves.push(Move { kind: "linear".into(), dia: Some(slow_below), z: Some(prog_at_z), feed: Some(feed), feed_mode: Some(fmode.clone()), meta: blade_meta.clone(), ..base.clone() });
                            moves.push(Move { kind: "linear".into(), dia: Some(to_dia), z: Some(prog_at_z), feed: Some((feed * 500.0).round() / 1000.0), feed_mode: Some(fmode.clone()), meta: blade_meta.clone(), ..base.clone() });
                        } else {
                            moves.push(Move { kind: "linear".into(), dia: Some(to_dia), z: Some(prog_at_z), feed: Some(feed), feed_mode: Some(fmode.clone()), meta: blade_meta.clone(), ..base.clone() });
                        }
                        moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(prog_at_z), meta: blade_meta, ..base.clone() });
                    }
                    "raw_toolpath" => {
                        if let Some(EvalVal::List(raw_items)) = op.fields.get("moves") {
                            for item in raw_items {
                                let EvalVal::Call { name, args, kwargs } = item else {
                                    continue;
                                };
                                match name.as_str() {
                                    "dwell" => {
                                        let secs = kwargs
                                            .get("seconds")
                                            .or_else(|| args.first())
                                            .and_then(EvalVal::as_qty)
                                            .map(|q| q.value)
                                            .unwrap_or(0.5);
                                        moves.push(Move { kind: "dwell".into(), meta: json!({ "seconds": secs }), ..base.clone() });
                                    }
                                    "rapid" | "line" | "linear" | "cut" | "arc_cw" | "arc_ccw" => {
                                        let d = kwargs
                                            .get("dia")
                                            .or_else(|| kwargs.get("x"))
                                            .or_else(|| args.first())
                                            .and_then(EvalVal::as_qty)
                                            .map(|q| q.value);
                                        let z = kwargs
                                            .get("z")
                                            .or_else(|| args.get(1))
                                            .and_then(EvalVal::as_qty)
                                            .map(|q| q.value + op.transform.dz);
                                        let r = kwargs.get("r").and_then(EvalVal::as_qty).map(|q| q.value);
                                        let mf = kwargs.get("feed").and_then(EvalVal::as_qty).map(|q| q.value);
                                        let kind = match name.as_str() {
                                            "rapid" => "rapid",
                                            "arc_cw" => "arc_cw",
                                            "arc_ccw" => "arc_ccw",
                                            _ => "linear",
                                        };
                                        let (fo, fmo) = if kind == "rapid" {
                                            (None, None)
                                        } else {
                                            (Some(mf.unwrap_or(feed)), Some(fmode.clone()))
                                        };
                                        moves.push(Move {
                                            kind: kind.into(),
                                            dia: d,
                                            z,
                                            r,
                                            feed: fo,
                                            feed_mode: fmo,
                                            ..base.clone()
                                        });
                                    }
                                    _ => {}
                                }
                            }
                        }
                    }
                    _ => {}
                }
            }
        }

        if !moves.is_empty() {
            let tail = Move {
                setup_title: setup.title.clone(),
                step_index: setup.steps.last().map(|s| s.index).unwrap_or(0),
                step_title: setup.steps.last().map(|s| s.title.clone()).unwrap_or_default(),
                op_kind: "setup_end".into(),
                source_line: setup.span.line,
                ..Default::default()
            };
            moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..tail.clone() });
            moves.push(Move { kind: "rapid".into(), dia: Some(si_dia), z: Some(si_z), ..tail.clone() });
            moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..tail });
        }

        let mut datum_comments = Vec::new();
        if uses_phase1_ref {
            datum_comments.push(format!("DATUM: {} = {}", work_offset, z_zero_mode.header_label()));
            if let Some([_, _, sz]) = g52_shift {
                datum_comments.push(format!("WORK SHIFT: Z{sz:.3}MM (REMAINING STOCK)"));
            }
        }

        let cur_cum_z = g52_shift.map(|s| s[2]).unwrap_or(0.0);
        prev_setup_info.insert(setup.index, (work_offset.clone(), cur_cum_z, setup_part_off));
        setup_bores.insert(setup.index, (actual_drill_dia, actual_drill_depth));
        let setup_carried_len = setup_part_off
            .map(|(at_z, _, fz)| (fz - at_z).abs())
            .or_else(|| op2_stock_clip.as_ref().and_then(|c| c.carried_part_len));
        prev_stock_states.insert(
            setup.index,
            crate::op2_stock_clip::LatheSetupStockState::from_emitted_moves(
                setup.index,
                stock_dia,
                stock_bore,
                front_z,
                is_back_datum,
                jaw_face_z,
                setup_part_off,
                setup_carried_len,
                actual_drill_dia,
                actual_drill_depth,
                op2_stock_clip.as_ref(),
                &moves,
            ),
        );

        setups.push(SetupMotion {
            index: setup.index,
            title: setup.title.clone(),
            orientation: "Z".into(),
            work_offset,
            work_offsets: Vec::new(),
            station_order: None,
            g52_shift,
            datum_comments,
            soft_jaw: None,
            flipped,
            setup_pause,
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

fn apply_comp(
    comp: Option<NoseComp>,
    dia: f64,
    z: f64,
    normal_rz: Option<(f64, f64)>,
) -> (f64, f64) {
    match comp {
        Some(c) => c.compensate_point(dia, z, normal_rz),
        None => (dia, z),
    }
}

/// Compute approximate outward material normal `(nr, nz)` at each profile vertex
/// (for OD, outward is `+R/+Z`; for ID, outward into air is `-R/+Z`).
fn compute_profile_normals(prof: &EvaluatedProfile, is_od: bool) -> Vec<(f64, f64)> {
    let n = prof.segments.len();
    if n == 0 {
        return Vec::new();
    }
    let net_dz = prof.segments.last().unwrap().z_mm - prof.segments.first().unwrap().z_mm;
    let dir_flip = if net_dz > 1e-6 { -1.0 } else { 1.0 };
    let mut seg_n: Vec<(f64, f64)> = Vec::with_capacity(n.saturating_sub(1));
    for w in prof.segments.windows(2) {
        let dr = (w[1].dia_mm - w[0].dia_mm) / 2.0;
        let dz = w[1].z_mm - w[0].z_mm;
        let len = (dr * dr + dz * dz).sqrt();
        if len < 1e-6 {
            seg_n.push(if is_od { (1.0, 0.0) } else { (-1.0, 0.0) });
        } else {
            let mut nr = (-dz / len) * dir_flip;
            let mut nz = (dr / len) * dir_flip;
            if !is_od {
                nr = -nr;
                nz = -nz;
            }
            seg_n.push((nr, nz));
        }
    }
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        if i == 0 {
            out.push(*seg_n.first().unwrap_or(&(if is_od { (1.0, 0.0) } else { (-1.0, 0.0) })));
        } else if i == n - 1 {
            out.push(*seg_n.last().unwrap_or(&(if is_od { (1.0, 0.0) } else { (-1.0, 0.0) })));
        } else {
            let a = seg_n[i - 1];
            let b = seg_n[i];
            let sx = a.0 + b.0;
            let sz = a.1 + b.1;
            let dot = a.0 * b.0 + a.1 * b.1;
            if (1.0 + dot).abs() > 1e-4 {
                out.push((sx / (1.0 + dot), sz / (1.0 + dot)));
            } else {
                out.push(b);
            }
        }
    }
    out
}

/// Sample a lathe profile (including explicit corner chamfers/fillets and arcs) into `(z_mm, dia_mm)` vertices.
pub(crate) fn sample_profile_polyline(prof: &EvaluatedProfile) -> Vec<(f64, f64)> {
    let poly = lathe_path::polyline(&lathe_path::explicit(prof));
    if poly.len() >= 2 {
        return poly.into_iter().map(|p| (p.z, p.r * 2.0)).collect();
    }
    prof.segments.iter().map(|s| (s.z_mm, s.dia_mm)).collect()
}

/// Compute the minimum Z coordinate reached by any subsequent `turn_finish` pass on `profile_name`
/// in this setup (accounting for tool-nose radius compensation on terminal back chamfers/tapers).
pub(crate) fn profile_finish_min_z(
    setup: &ExpandedSetup,
    prog: &ExpandedProgram,
    profile_name: &str,
    prof: &EvaluatedProfile,
) -> Option<f64> {
    let mut min_z: Option<f64> = None;
    for st in &setup.steps {
        for op in &st.ops {
            if op.kind == "turn_finish"
                && op.fields.get("profile").and_then(EvalVal::as_str) == Some(profile_name)
            {
                let tname = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("");
                let tool_fields = prog.tools.get(tname);
                let (_, turret, default_mounting) = resolve_lathe_machine_layout(&prog.machine, None);
                let hand = tool_fields
                    .map(|t| resolve_effective_tool_hand(t, turret, default_mounting))
                    .unwrap_or(TurningHand::Right);
                let std_tip = default_tip_direction(hand, false);
                let comp = tool_fields.and_then(|t| NoseComp::from_tool_on(t, "od", turret, default_mounting));
                let use_custom_comp = comp.is_some_and(|c| c.shift_from_centre || c.tip_dir != std_tip);
                if use_custom_comp {
                    let seg_normals = compute_profile_normals(prof, true);
                    for (idx, seg) in prof.segments.iter().enumerate() {
                        let (_, cz) = apply_comp(comp, seg.dia_mm, seg.z_mm, seg_normals.get(idx).copied());
                        min_z = Some(min_z.map_or(cz, |cur| cur.min(cz)));
                    }
                } else {
                    let nose_r = tool_fields
                        .and_then(|t| t.get("nose_rad"))
                        .and_then(EvalVal::as_qty)
                        .map(|q| q.value)
                        .unwrap_or(0.0);
                    if let Some((start, path_moves)) = compensated_od_finish_path(prof, nose_r, hand) {
                        min_z = Some(min_z.map_or(start.z, |cur| cur.min(start.z)));
                        for pm in &path_moves {
                            min_z = Some(min_z.map_or(pm.to.z, |cur| cur.min(pm.to.z)));
                        }
                    }
                }
            }
        }
    }
    min_z
}

/// Compute exact cutting Z intervals `(z_right, z_left)` (with `z_right > z_left`) where the OD
/// profile lies at or below `target_dia`, supporting non-monotonic / behind-flange valleys,
/// circular insert-nose trailing-edge clearance (`2 * nose_r`), and terminal back-chamfer clearance.
#[allow(dead_code)]
pub(crate) fn od_rough_z_intervals(
    sampled: &[(f64, f64)],
    target_dia: f64,
    leave_z: f64,
    z_back_clear: f64,
    nose_r: f64,
) -> Vec<(f64, f64)> {
    od_rough_z_intervals_with_tool(sampled, target_dia, leave_z, z_back_clear, nose_r, None)
}

/// Compute exact cutting Z intervals `(z_right, z_left)` respecting physical insert trailing-edge
/// clearance from `TurningToolEnvelope` (`insert` + `approach` + `nose_rad`) on behind-flange
/// valleys, while preserving byte-identical behavior on standard open-front monotonic shafts.
pub(crate) fn od_rough_z_intervals_with_tool(
    sampled: &[(f64, f64)],
    target_dia: f64,
    leave_z: f64,
    z_back_clear: f64,
    nose_r: f64,
    tool_env: Option<&TurningToolEnvelope>,
) -> Vec<(f64, f64)> {
    if sampled.len() < 2 {
        return Vec::new();
    }
    let z_max = sampled.iter().map(|&(z, _)| z).fold(f64::NEG_INFINITY, f64::max);
    let z_min = sampled.iter().map(|&(z, _)| z).fold(f64::INFINITY, f64::min);
    if z_max <= z_min + 1e-6 {
        return Vec::new();
    }

    // Collect exact critical Z coordinates: all vertices plus exact target_dia crossings.
    let mut crit_z: Vec<f64> = Vec::with_capacity(sampled.len() * 2);
    for &(z, _) in sampled {
        crit_z.push(z);
    }
    for w in sampled.windows(2) {
        let (z0, d0) = w[0];
        let (z1, d1) = w[1];
        if (z1 - z0).abs() > 1e-6 && (d1 - d0).abs() > 1e-6 {
            let t = (target_dia - d0) / (d1 - d0);
            if t > 1e-5 && t < 1.0 - 1e-5 {
                crit_z.push(z0 + t * (z1 - z0));
            }
        }
    }
    crit_z.sort_by(|a, b| b.partial_cmp(a).unwrap_or(std::cmp::Ordering::Equal));
    crit_z.dedup_by(|a, b| (*a - *b).abs() < 1e-5);

    // Merge contiguous elementary sub-intervals where OD envelope <= target_dia.
    let mut raw: Vec<(f64, f64)> = Vec::new();
    for w in crit_z.windows(2) {
        let (z_hi, z_lo) = (w[0], w[1]);
        if z_hi <= z_lo + 1e-5 {
            continue;
        }
        let mid_z = 0.5 * (z_hi + z_lo);
        let prof_d = eval_polyline_dia_at_z(sampled, mid_z, true);
        if prof_d <= target_dia + 1e-5 {
            if let Some(last) = raw.last_mut() {
                if (last.1 - z_hi).abs() < 1e-4 {
                    last.1 = z_lo;
                    continue;
                }
            }
            raw.push((z_hi, z_lo));
        }
    }

    // Apply axial finish allowance (`leave_z`) strictly at internal material walls (not at the
    // open front face `z_max`, and extending open terminal rear cuts to `z_back_clear` only when
    // there is no rising vertical shoulder at `z_min`).
    let back_is_open = eval_polyline_dia_at_z(sampled, z_min, true) <= target_dia + 1e-5;
    let mut intervals = Vec::with_capacity(raw.len());
    for (zr_raw, zl_raw) in raw {
        let open_front = (zr_raw - z_max).abs() < 1e-3;
        let open_back = (zl_raw - z_min).abs() < 1e-3 && back_is_open;
        let zr = if open_front {
            zr_raw
        } else {
            let mut z_start = zr_raw - leave_z - 2.0 * nose_r;
            if let Some(env) = tool_env {
                if env.hand != TurningHand::Left {
                    let max_z_protrusion = if env.insert.is_round {
                        let ins_r = (env.edge_len_mm * 0.5).max(env.nose_rad_mm).max(0.5);
                        if env.hand == TurningHand::Neutral {
                            ins_r
                        } else {
                            2.0 * ins_r
                        }
                    } else {
                        let kr_p = env.trailing_clearance_deg.clamp(1.0, 89.0).to_radians();
                        let nose_z = if env.hand == TurningHand::Neutral {
                            env.nose_rad_mm * kr_p.sin()
                        } else {
                            env.nose_rad_mm * (1.0 + kr_p.sin())
                        };
                        (nose_z + env.edge_len_mm * kr_p.cos()).max(2.0 * env.nose_rad_mm)
                    };
                    for &(zk, dk) in sampled {
                        if zk >= zr_raw - 1e-3 && dk > target_dia + 1e-3 {
                            let dr_k = (dk - target_dia) * 0.5;
                            let setback = if env.insert.is_round {
                                env.roughing_trailing_clearance_z(dr_k)
                                    .max(max_z_protrusion)
                                    .min(max_z_protrusion + 0.15)
                            } else {
                                env.roughing_trailing_clearance_z(dr_k)
                                    .min(max_z_protrusion + 0.15)
                            };
                            z_start = z_start.min(zk - leave_z - setback);
                        }
                    }
                }
            }
            z_start
        };
        let zl = if open_back {
            z_back_clear.min(zl_raw)
        } else {
            zl_raw + leave_z
        };
        if zr > zl + 0.05 {
            intervals.push((zr, zl));
        }
    }
    intervals
}

/// Compute all cutting Z intervals `(z_right, z_left)` where the ID bore profile lies at or
/// above `target_dia`, supporting stepped and undercut ID profiles.
fn id_rough_z_intervals(sampled: &[(f64, f64)], target_dia: f64, leave_z: f64) -> Vec<(f64, f64)> {
    if sampled.len() < 2 {
        return Vec::new();
    }
    let z_max = sampled.iter().map(|&(z, _)| z).fold(f64::NEG_INFINITY, f64::max);
    let z_min = sampled.iter().map(|&(z, _)| z).fold(f64::INFINITY, f64::min);
    if z_max <= z_min + 1e-6 {
        return Vec::new();
    }
    let steps = (((z_max - z_min) / 0.25).ceil() as usize).clamp(16, 800);
    let dz = (z_max - z_min) / (steps as f64);
    let mut intervals: Vec<(f64, f64)> = Vec::new();
    let mut cur_start: Option<f64> = None;

    for k in 0..=steps {
        let z = z_max - (k as f64) * dz;
        let prof_d = eval_polyline_dia_at_z(sampled, z, false);
        let can_cut = prof_d >= target_dia - 1e-5;
        match (cur_start, can_cut) {
            (None, true) => cur_start = Some(z),
            (Some(zr), false) => {
                let zl = (z + dz + leave_z).min(zr);
                let zr_adj = if (zr - z_max).abs() < dz * 1.5 { zr } else { (zr - leave_z).max(zl) };
                if zr_adj > zl + 0.05 {
                    intervals.push((zr_adj, zl));
                }
                cur_start = None;
            }
            _ => {}
        }
    }
    if let Some(zr) = cur_start {
        let zl = (z_min + leave_z).min(zr);
        let zr_adj = if (zr - z_max).abs() < dz * 1.5 { zr } else { (zr - leave_z).max(zl) };
        if zr_adj > zl + 0.05 {
            intervals.push((zr_adj, zl));
        }
    }
    intervals
}

fn eval_polyline_dia_at_z(sampled: &[(f64, f64)], z: f64, take_max: bool) -> f64 {
    let mut best: Option<f64> = None;
    for w in sampled.windows(2) {
        let (z0, d0) = w[0];
        let (z1, d1) = w[1];
        let lo = z0.min(z1);
        let hi = z0.max(z1);
        if z >= lo - 1e-6 && z <= hi + 1e-6 {
            let d = if (z1 - z0).abs() > 1e-6 {
                let t = ((z - z0) / (z1 - z0)).clamp(0.0, 1.0);
                d0 + t * (d1 - d0)
            } else if take_max {
                d0.max(d1)
            } else {
                d0.min(d1)
            };
            best = Some(match best {
                None => d,
                Some(b) => if take_max { b.max(d) } else { b.min(d) },
            });
        }
    }
    best.unwrap_or_else(|| sampled.last().map(|&(_, d)| d).unwrap_or(0.0))
}

/// Compute per-pass Z start positions for compound flank (`flank_29deg`/`flank`/`modified_flank`),
/// `alternating`, or `radial` single-point threading infeed strategies (60° default).
#[allow(dead_code)]
pub(crate) fn thread_pass_z_starts(
    lead_z: f64,
    depths: &[f64],
    infeed_mode: &str,
    spring_passes: usize,
) -> Vec<f64> {
    thread_pass_z_starts_ext(lead_z, depths, infeed_mode, spring_passes, 29.5, -1.0)
}

/// General per-pass Z start calculator supporting arbitrary flank half-angle (e.g. 29.5° for 60° ISO/UN,
/// 27° for 55° BSP, 14.5° for 30° Tr, 14° for 29° Acme) and axial cut direction (`-1.0` toward chuck, `+1.0` toward front).
pub(crate) fn thread_pass_z_starts_ext(
    lead_z: f64,
    depths: &[f64],
    infeed_mode: &str,
    spring_passes: usize,
    half_flank_deg: f64,
    cut_dir: f64,
) -> Vec<f64> {
    let n_total = depths.len();
    let n_cut = n_total.saturating_sub(spring_passes);
    let tan_flank = half_flank_deg.max(0.0).to_radians().tan();
    let mut out = Vec::with_capacity(n_total);
    let mut last_cut_z = lead_z;
    for (idx, &dv) in depths.iter().enumerate() {
        let zp = match infeed_mode {
            "radial" => lead_z,
            "alternating" => {
                if idx >= n_cut {
                    lead_z
                } else {
                    let sign = if idx % 2 == 0 { cut_dir } else { -cut_dir };
                    lead_z + sign * dv * tan_flank * 0.5
                }
            }
            _ => {
                if idx >= n_cut {
                    last_cut_z
                } else {
                    let z = lead_z + cut_dir * dv * tan_flank;
                    last_cut_z = z;
                    z
                }
            }
        };
        out.push((zp * 1000.0).round() / 1000.0);
    }
    out
}

fn feed_args(op: &ExpandedOp) -> (f64, String) {
    if let Some(q) = op.fields.get("feed").and_then(EvalVal::as_qty) {
        let mode = if q.dimension == Dimension::FeedPerRev { "mm_rev" } else { "mm_min" };
        return (q.value, mode.into());
    }
    (0.15, "mm_rev".into())
}

fn q_or(v: Option<&EvalVal>, default: f64) -> f64 {
    v.and_then(EvalVal::as_qty).map(|q| q.value).unwrap_or(default)
}
